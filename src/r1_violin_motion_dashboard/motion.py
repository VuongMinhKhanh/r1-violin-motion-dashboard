#!/usr/bin/env python3
"""SIM-ONLY R1 default-standing to reviewed violin/bow-holding transition.

The endpoint is loaded from the existing reviewed v5 pose artifact. The path is a
synthetic deterministic synchronized minimum-jerk joint-space trajectory; it is
not captured human motion. This module has no DDS, SDK network, LowCmd, or robot
hardware imports.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Mapping

import mujoco
import numpy as np


PACKAGE_ROOT = Path(__file__).resolve().parent
DEFAULT_MODEL = PACKAGE_ROOT / "assets" / "model" / "r1_scene.xml"
DEFAULT_POSE = PACKAGE_ROOT / "assets" / "poses" / "violin_pose_v5.json"

MAX_VELOCITY_RAD_S = 0.15
MAX_ACCELERATION_RAD_S2 = 0.25
MAX_JERK_RAD_S3 = 0.50


class TransitionError(RuntimeError):
    pass


class StandingTransition:
    def __init__(
        self,
        *,
        model,
        waypoints: list[np.ndarray],
        pose_schema: str,
        pose_targets_rad: Mapping[str, float],
        commanded_qpos_addresses: Mapping[str, int],
    ) -> None:
        if len(waypoints) < 2:
            raise ValueError("a transition requires at least two waypoints")
        self.model = model
        self.waypoints = tuple(np.asarray(point, dtype=float).copy() for point in waypoints)
        self.start_qpos = self.waypoints[0].copy()
        self.target_qpos = self.waypoints[-1].copy()
        self.pose_schema = pose_schema
        self.pose_targets_rad = dict(pose_targets_rad)
        self.commanded_qpos_addresses = dict(commanded_qpos_addresses)
        self.segment_durations = tuple(
            _duration_for_delta(float(np.max(np.abs(end - start))))
            for start, end in zip(self.waypoints, self.waypoints[1:])
        )
        if any(duration <= 0.0 for duration in self.segment_durations):
            raise ValueError("transition waypoints must be distinct")
        self.duration_sec = float(sum(self.segment_durations))
        self.segment_count = len(self.segment_durations)
        self.simulation_only = True

    @staticmethod
    def _phase(u: float) -> float:
        return 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5

    def sample(self, elapsed_sec: float) -> np.ndarray:
        if not math.isfinite(elapsed_sec):
            raise ValueError("elapsed time must be finite")
        if elapsed_sec <= 0.0:
            return self.start_qpos.copy()
        if elapsed_sec >= self.duration_sec:
            return self.target_qpos.copy()
        remaining = elapsed_sec
        for start, end, duration in zip(
            self.waypoints, self.waypoints[1:], self.segment_durations
        ):
            if remaining <= duration:
                return start + self._phase(remaining / duration) * (end - start)
            remaining -= duration
        return self.target_qpos.copy()

    def validate(self, *, samples_per_segment: int = 301) -> dict[str, object]:
        if samples_per_segment < 2:
            raise ValueError("validation requires at least two samples per segment")
        data = mujoco.MjData(self.model)
        contacts: set[str] = set()
        violations: set[str] = set()
        max_velocity = 0.0
        max_acceleration = 0.0
        max_jerk = 0.0
        elapsed_base = 0.0

        for start, end, duration in zip(
            self.waypoints, self.waypoints[1:], self.segment_durations
        ):
            delta = np.abs(end - start)
            max_delta = float(np.max(delta))
            max_velocity = max(max_velocity, 1.875 * max_delta / duration)
            max_acceleration = max(
                max_acceleration,
                (10.0 / math.sqrt(3.0)) * max_delta / duration**2,
            )
            max_jerk = max(max_jerk, 60.0 * max_delta / duration**3)

            for local_time in np.linspace(0.0, duration, samples_per_segment):
                qpos = self.sample(elapsed_base + float(local_time))
                data.qpos[:] = qpos
                data.qvel[:] = 0.0
                mujoco.mj_forward(self.model, data)
                for joint_id in range(self.model.njnt):
                    if not bool(self.model.jnt_limited[joint_id]):
                        continue
                    if int(self.model.jnt_type[joint_id]) not in (
                        int(mujoco.mjtJoint.mjJNT_HINGE),
                        int(mujoco.mjtJoint.mjJNT_SLIDE),
                    ):
                        continue
                    address = int(self.model.jnt_qposadr[joint_id])
                    low, high = (float(x) for x in self.model.jnt_range[joint_id])
                    if qpos[address] < low - 1e-9 or qpos[address] > high + 1e-9:
                        name = mujoco.mj_id2name(
                            self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_id
                        ) or str(joint_id)
                        violations.add(name)
                for contact_index in range(data.ncon):
                    contact = data.contact[contact_index]
                    body1 = int(self.model.geom_bodyid[int(contact.geom1)])
                    body2 = int(self.model.geom_bodyid[int(contact.geom2)])
                    if body1 == 0 or body2 == 0:
                        continue
                    name1 = mujoco.mj_id2name(
                        self.model, mujoco.mjtObj.mjOBJ_BODY, body1
                    ) or str(body1)
                    name2 = mujoco.mj_id2name(
                        self.model, mujoco.mjtObj.mjOBJ_BODY, body2
                    ) or str(body2)
                    contacts.add(" <-> ".join(sorted((name1, name2))))
            elapsed_base += duration

        return {
            "duration_sec": self.duration_sec,
            "segment_durations_sec": list(self.segment_durations),
            "max_velocity_rad_s": max_velocity,
            "max_acceleration_rad_s2": max_acceleration,
            "max_jerk_rad_s3": max_jerk,
            "self_contacts": sorted(contacts),
            "joint_limit_violations": sorted(violations),
        }


def _duration_for_delta(max_delta_rad: float) -> float:
    if max_delta_rad <= 0.0:
        return 0.0
    return max(
        1.875 * max_delta_rad / MAX_VELOCITY_RAD_S,
        math.sqrt((10.0 / math.sqrt(3.0)) * max_delta_rad / MAX_ACCELERATION_RAD_S2),
        (60.0 * max_delta_rad / MAX_JERK_RAD_S3) ** (1.0 / 3.0),
    )


def _joint_address(model, name: str) -> int:
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if joint_id < 0:
        raise TransitionError(f"model is missing reviewed pose joint: {name}")
    if int(model.jnt_type[joint_id]) != int(mujoco.mjtJoint.mjJNT_HINGE):
        raise TransitionError(f"reviewed pose joint is not a hinge: {name}")
    return int(model.jnt_qposadr[joint_id])


def load_transition(model_path: Path | str = DEFAULT_MODEL, pose_path: Path | str = DEFAULT_POSE) -> StandingTransition:
    model_path = Path(model_path).expanduser().resolve()
    pose_path = Path(pose_path).expanduser().resolve()
    if not model_path.is_file():
        raise TransitionError(f"MuJoCo model does not exist: {model_path}")
    if not pose_path.is_file():
        raise TransitionError(f"reviewed pose does not exist: {pose_path}")

    payload = json.loads(pose_path.read_text(encoding="utf-8"))
    if payload.get("schema") != "r1.violin.static_head_lookat.v5":
        raise TransitionError("pose is not the reviewed v5 violin head-look artifact")
    if payload.get("deployable") is not False or payload.get("simulation_only") is not True:
        raise TransitionError("pose must remain a non-deployable simulation-only artifact")
    targets = payload.get("joint_targets_rad")
    if not isinstance(targets, dict) or not targets:
        raise TransitionError("reviewed pose has no joint target map")

    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    start = data.qpos.copy()
    target = start.copy()
    addresses: dict[str, int] = {}
    clean_targets: dict[str, float] = {}

    for name, raw_value in targets.items():
        value = float(raw_value)
        if not math.isfinite(value):
            raise TransitionError(f"non-finite reviewed target for {name}")
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        address = _joint_address(model, name)
        low, high = (float(x) for x in model.jnt_range[joint_id])
        if value < low - 1e-9 or value > high + 1e-9:
            raise TransitionError(f"reviewed target is outside the model range for {name}")
        addresses[name] = address
        clean_targets[name] = value
        target[address] = value

    # The straight simultaneous head pitch/yaw path intersects the model's
    # waist/head collision geometry even though A and B are contact-free. The
    # verified detour moves all reviewed arm targets and head pitch first while
    # retaining standing head yaw, then moves head yaw at final pitch.
    clearance = target.copy()
    head_yaw_address = addresses.get("head_yaw_joint")
    if head_yaw_address is None:
        raise TransitionError("reviewed pose is missing head_yaw_joint")
    clearance[head_yaw_address] = start[head_yaw_address]
    return StandingTransition(
        model=model,
        waypoints=[start, clearance, target],
        pose_schema=str(payload["schema"]),
        pose_targets_rad=clean_targets,
        commanded_qpos_addresses=addresses,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--pose", type=Path, default=DEFAULT_POSE)
    parser.add_argument("--samples-per-segment", type=int, default=1001)
    args = parser.parse_args(argv)
    transition = load_transition(args.model, args.pose)
    report = transition.validate(samples_per_segment=args.samples_per_segment)
    passed = (
        not report["self_contacts"]
        and not report["joint_limit_violations"]
        and float(report["max_velocity_rad_s"]) <= MAX_VELOCITY_RAD_S + 1e-10
        and float(report["max_acceleration_rad_s2"]) <= MAX_ACCELERATION_RAD_S2 + 1e-10
        and float(report["max_jerk_rad_s3"]) <= MAX_JERK_RAD_S3 + 1e-10
    )
    report.update({
        "status": "PASS" if passed else "FAIL",
        "simulation_only": True,
        "deployable": False,
        "trajectory_kind": "synthetic_deterministic_minimum_jerk",
        "path_kind": "model_verified_two_segment_head_collision_detour",
        "pose_schema": transition.pose_schema,
        "segment_count": transition.segment_count,
        "model": str(Path(args.model).resolve()),
        "pose": str(Path(args.pose).resolve()),
    })
    print(json.dumps(report, sort_keys=True), flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
