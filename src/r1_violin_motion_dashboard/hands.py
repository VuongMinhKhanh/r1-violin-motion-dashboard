"""Official dual BrainCo Revo2 hands attached to the simulation-only R1 model.

The operator-facing action space is six normalized independent channels per
side. Five distal joints are always derived from the official URDF mimic rules;
there is no hardware, DDS, SDK, or network command path in this module.
"""
from __future__ import annotations

import math
from pathlib import Path
import threading
from typing import Iterable

import mujoco
import numpy as np

from .errors import MotionCommandError

PACKAGE_ROOT = Path(__file__).resolve().parent
R1_MODEL = PACKAGE_ROOT / "assets" / "model" / "r1_scene.xml"
REVO2_ROOT = PACKAGE_ROOT / "assets" / "revo2"

CANONICAL_CHANNELS = (
    "thumb_aux",
    "thumb_flex",
    "index_flex",
    "middle_flex",
    "ring_flex",
    "pinky_flex",
)
JOINT_STEMS = {
    "thumb_aux": "thumb_metacarpal",
    "thumb_flex": "thumb_proximal",
    "index_flex": "index_proximal",
    "middle_flex": "middle_proximal",
    "ring_flex": "ring_proximal",
    "pinky_flex": "pinky_proximal",
}
RIGHT_BOW_POWER_GRIP = "RIGHT_BOW_POWER_GRIP"
LEFT_VIOLIN_HOLD = "LEFT_VIOLIN_HOLD"

# Draft normalized shapes constrained by the supplied photographs. They are
# visual simulation presets, not inferred motor measurements or grip approval.
PRESETS = {
    "left": {
        "name": LEFT_VIOLIN_HOLD,
        "values": {
            "thumb_aux": 0.58,
            "thumb_flex": 0.48,
            "index_flex": 0.52,
            "middle_flex": 0.63,
            "ring_flex": 0.68,
            "pinky_flex": 0.62,
        },
    },
    "right": {
        "name": RIGHT_BOW_POWER_GRIP,
        "values": {
            "thumb_aux": 0.72,
            "thumb_flex": 0.78,
            "index_flex": 0.88,
            "middle_flex": 0.92,
            "ring_flex": 0.91,
            "pinky_flex": 0.84,
        },
    },
}
MIMICS = {
    "thumb_distal": ("thumb_flex", 1.0),
    "index_distal": ("index_flex", 1.155),
    "middle_distal": ("middle_flex", 1.155),
    "ring_distal": ("ring_flex", 1.155),
    "pinky_distal": ("pinky_flex", 1.155),
}
# At 1.50x this keeps the largest official distal-joint excursion below
# 0.60 rad/s under the quintic peak-velocity factor (1.875). Faster requests
# therefore remain time-stretched rather than violating the simulation cap.
HAND_BASE_DURATION_SEC = 7.7
MIN_SPEED_MULTIPLIER = 0.5
MAX_SPEED_MULTIPLIER = 1.5


def _rewrite_mesh_paths(spec: mujoco.MjSpec) -> None:
    for mesh in spec.meshes:
        relative = str(mesh.file).replace("package://revo2_description/", "")
        mesh.file = str(REVO2_ROOT / relative.replace("meshes/", "meshes/", 1))


def load_r1_with_revo2_hands(model_path: Path | str = R1_MODEL):
    """Compile R1 with official, side-specific Revo2 URDF submodels."""
    spec = mujoco.MjSpec.from_file(str(Path(model_path).resolve()))
    for side in ("left", "right"):
        hand_path = REVO2_ROOT / "urdf" / f"revo2_{side}_hand.urdf"
        hand = mujoco.MjSpec.from_file(str(hand_path))
        _rewrite_mesh_paths(hand)
        mount = spec.body(f"{side}_wrist_roll_link").add_site(
            name=f"{side}_revo2_mount",
            pos=[0.14, 0.0, 0.0],
            quat=[0.7071067811865476, 0.0, 0.7071067811865476, 0.0],
        )
        spec.attach(hand, prefix="", site=mount)
    return spec.compile()


def _phase(u: float) -> float:
    u = min(1.0, max(0.0, u))
    return 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5


class DualHandMotionController:
    """Independent one-shot hand transitions with synchronized minimum jerk."""

    NEUTRAL_HOLD = "NEUTRAL_HOLD"
    MOVING_TO_POSE = "MOVING_TO_POSE"
    POSE_HOLD = "POSE_HOLD"
    MOVING_TO_NEUTRAL = "MOVING_TO_NEUTRAL"
    PAUSED_TO_POSE = "PAUSED_TO_POSE"
    PAUSED_TO_NEUTRAL = "PAUSED_TO_NEUTRAL"

    def __init__(self, model) -> None:
        self.model = model
        self._lock = threading.RLock()
        zero = np.zeros(len(CANONICAL_CHANNELS), dtype=float)
        self._side = {
            side: {
                "state": self.NEUTRAL_HOLD,
                "values": zero.copy(),
                "start": zero.copy(),
                "target": zero.copy(),
                "elapsed": 0.0,
                "duration": 0.0,
            }
            for side in ("left", "right")
        }
        self._speed_multiplier = 1.0
        self._revision = 0
        self._last_command = "initialize"
        self._joint_addresses: dict[str, int] = {}
        self._joint_ranges: dict[str, tuple[float, float]] = {}
        for side in ("left", "right"):
            for stem in (*JOINT_STEMS.values(), *MIMICS):
                name = f"{side}_{stem}_joint"
                jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                if jid < 0:
                    raise ValueError(f"combined model is missing official Revo2 joint: {name}")
                self._joint_addresses[name] = int(model.jnt_qposadr[jid])
                self._joint_ranges[name] = tuple(float(x) for x in model.jnt_range[jid])

    def _sides(self, side: str) -> tuple[str, ...]:
        side = str(side).strip().lower()
        if side == "both":
            return ("left", "right")
        if side not in {"left", "right"}:
            raise MotionCommandError("hand side must be left, right, or both")
        return (side,)

    @staticmethod
    def _held(state: str) -> bool:
        return state in {
            DualHandMotionController.NEUTRAL_HOLD,
            DualHandMotionController.POSE_HOLD,
            DualHandMotionController.PAUSED_TO_POSE,
            DualHandMotionController.PAUSED_TO_NEUTRAL,
        }

    def set_speed_multiplier(self, multiplier: float) -> dict:
        multiplier = float(multiplier)
        if not math.isfinite(multiplier) or not MIN_SPEED_MULTIPLIER <= multiplier <= MAX_SPEED_MULTIPLIER:
            raise MotionCommandError("hand speed must be finite and between 0.50x and 1.50x")
        with self._lock:
            if not all(self._held(str(item["state"])) for item in self._side.values()):
                raise MotionCommandError("hand speed can change only while both hands are held")
            previous = self._speed_multiplier
            for item in self._side.values():
                if str(item["state"]) not in {self.PAUSED_TO_POSE, self.PAUSED_TO_NEUTRAL}:
                    continue
                old_duration = float(item["duration"])
                progress = 0.0 if old_duration <= 0.0 else float(item["elapsed"]) / old_duration
                item["duration"] = old_duration * previous / multiplier
                item["elapsed"] = progress * float(item["duration"])
            self._speed_multiplier = multiplier
            self._revision += 1
            self._last_command = "set_hand_speed"
            return self.status()

    def _begin(self, side: str, target: np.ndarray, moving_state: str) -> None:
        item = self._side[side]
        start = np.asarray(item["values"], dtype=float).copy()
        delta = float(np.max(np.abs(target - start)))
        item["start"] = start
        item["target"] = target.copy()
        item["elapsed"] = 0.0
        item["duration"] = max(0.30, HAND_BASE_DURATION_SEC * delta) / self._speed_multiplier
        item["state"] = moving_state
        if delta <= 1e-12:
            item["values"] = target.copy()
            item["state"] = self.POSE_HOLD if moving_state == self.MOVING_TO_POSE else self.NEUTRAL_HOLD

    def command(self, side: str, action: str) -> dict:
        selected = self._sides(side)
        action = str(action).strip().lower()
        with self._lock:
            if action == "to_pose":
                for current in selected:
                    target = np.array([PRESETS[current]["values"][key] for key in CANONICAL_CHANNELS])
                    self._begin(current, target, self.MOVING_TO_POSE)
            elif action == "to_neutral":
                for current in selected:
                    self._begin(current, np.zeros(len(CANONICAL_CHANNELS)), self.MOVING_TO_NEUTRAL)
            elif action in {"hold", "pause"}:
                for current in selected:
                    item = self._side[current]
                    if item["state"] == self.MOVING_TO_POSE:
                        item["state"] = self.PAUSED_TO_POSE
                    elif item["state"] == self.MOVING_TO_NEUTRAL:
                        item["state"] = self.PAUSED_TO_NEUTRAL
                    elif not self._held(str(item["state"])):
                        raise MotionCommandError("selected hand motion cannot be held")
            elif action == "resume":
                for current in selected:
                    item = self._side[current]
                    if item["state"] == self.PAUSED_TO_POSE:
                        item["state"] = self.MOVING_TO_POSE
                    elif item["state"] == self.PAUSED_TO_NEUTRAL:
                        item["state"] = self.MOVING_TO_NEUTRAL
                    else:
                        raise MotionCommandError("resume requires a held hand transition")
            else:
                raise MotionCommandError(f"unknown hand command: {action}")
            self._revision += 1
            self._last_command = f"{side}:{action}"
            return self.status()

    def tick(self, dt: float) -> dict:
        dt = float(dt)
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError("hand tick must be finite and non-negative")
        with self._lock:
            for item in self._side.values():
                state = str(item["state"])
                if state not in {self.MOVING_TO_POSE, self.MOVING_TO_NEUTRAL}:
                    continue
                duration = float(item["duration"])
                item["elapsed"] = min(duration, float(item["elapsed"]) + dt)
                u = 1.0 if duration <= 0.0 else float(item["elapsed"]) / duration
                item["values"] = np.asarray(item["start"]) + _phase(u) * (
                    np.asarray(item["target"]) - np.asarray(item["start"])
                )
                if u >= 1.0:
                    item["values"] = np.asarray(item["target"]).copy()
                    item["state"] = self.POSE_HOLD if state == self.MOVING_TO_POSE else self.NEUTRAL_HOLD
            return self.status()

    def normalized_values(self) -> dict[str, dict[str, float]]:
        with self._lock:
            return {
                side: {key: float(value) for key, value in zip(CANONICAL_CHANNELS, item["values"])}
                for side, item in self._side.items()
            }

    def apply_to_qpos(self, qpos: np.ndarray) -> None:
        with self._lock:
            values = self.normalized_values()
            for side in ("left", "right"):
                for channel, normalized in values[side].items():
                    name = f"{side}_{JOINT_STEMS[channel]}_joint"
                    low, high = self._joint_ranges[name]
                    qpos[self._joint_addresses[name]] = min(high, max(low, low + normalized * (high - low)))
                for distal, (source, multiplier) in MIMICS.items():
                    source_name = f"{side}_{JOINT_STEMS[source]}_joint"
                    distal_name = f"{side}_{distal}_joint"
                    value = float(qpos[self._joint_addresses[source_name]]) * multiplier
                    low, high = self._joint_ranges[distal_name]
                    qpos[self._joint_addresses[distal_name]] = min(high, max(low, value))

    def status(self) -> dict:
        with self._lock:
            result: dict[str, object] = {
                "schema": "r1.violin.revo2-hands.v1",
                "simulation_only": True,
                "deployable": False,
                "hardware_connected": False,
                "speed_multiplier": self._speed_multiplier,
                "speed_change_policy": "while_both_hands_held",
                "command_revision": self._revision,
                "last_command": self._last_command,
                "channels": list(CANONICAL_CHANNELS),
                "mimic_policy": "official_urdf_derived",
            }
            for side, item in self._side.items():
                state = str(item["state"])
                duration = float(item["duration"])
                elapsed = float(item["elapsed"])
                result[side] = {
                    "state": state,
                    "preset": PRESETS[side]["name"],
                    "normalized": {
                        key: float(value) for key, value in zip(CANONICAL_CHANNELS, item["values"])
                    },
                    "progress": 1.0 if duration <= 0.0 and state == self.POSE_HOLD else (
                        0.0 if duration <= 0.0 else min(1.0, elapsed / duration)
                    ),
                    "held": self._held(state),
                    "moving": state in {self.MOVING_TO_POSE, self.MOVING_TO_NEUTRAL},
                    "paused": state in {self.PAUSED_TO_POSE, self.PAUSED_TO_NEUTRAL},
                    "allowed": {
                        "to_pose": state in {
                            self.NEUTRAL_HOLD,
                            self.PAUSED_TO_POSE,
                            self.PAUSED_TO_NEUTRAL,
                        },
                        "to_neutral": state in {
                            self.POSE_HOLD,
                            self.PAUSED_TO_POSE,
                            self.PAUSED_TO_NEUTRAL,
                        },
                        "hold": state in {self.MOVING_TO_POSE, self.MOVING_TO_NEUTRAL},
                        "resume": state in {self.PAUSED_TO_POSE, self.PAUSED_TO_NEUTRAL},
                    },
                }
            return result
