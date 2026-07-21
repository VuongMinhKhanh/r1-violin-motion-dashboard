#!/usr/bin/env python3
"""SIM-ONLY R1 default-standing to the exact user-reviewed v7 violin pose.

The endpoint is the exact 26-value native-MuJoCo capture. The path uses bounded
minimum-jerk segments and permits only one explicitly reviewed 3.2 mm model-mesh
interface contact between the head-yaw shell and torso shell. Every other
self-contact remains a startup-blocking error. This module has no hardware
imports.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
from typing import Mapping

import mujoco
import numpy as np


PACKAGE_ROOT = Path(__file__).resolve().parent
DEFAULT_MODEL = PACKAGE_ROOT / "assets" / "model" / "r1_scene.xml"
DEFAULT_POSE = PACKAGE_ROOT / "assets" / "poses" / "violin_pose_v7_manual_tuned.json"
REVIEWED_MODEL_BUNDLE_SHA256 = "338b7ebd63c17a510fa9cdad667c401527c41c32f737b254627e8f2193ce29fb"
REVIEWED_POSE_SHA256 = "5984b4296c026489ed207f67f3471165bf024be0c85d8f53520d83613c7e8a3b"

MAX_VELOCITY_RAD_S = 0.15
MAX_ACCELERATION_RAD_S2 = 0.25
MAX_JERK_RAD_S3 = 0.50
REVIEWED_CONTACT_LIMITS_M = {
    ("head_yaw_collision", "waist_yaw_collision"): 0.0032,
}
REVIEWED_CONTACT_BODY_PAIRS = {
    ("head_yaw_collision", "waist_yaw_collision"): "head_yaw_link <-> waist_yaw_link",
}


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
        reviewed_contact_limits_m: Mapping[tuple[str, str], float] | None = None,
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
        self.reviewed_contact_limits_m = dict(reviewed_contact_limits_m or {})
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
        contact_bodies: dict[tuple[str, str], str] = {}
        max_penetration_by_contact: dict[tuple[str, str], float] = {}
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
                    geom1 = int(contact.geom1)
                    geom2 = int(contact.geom2)
                    body1 = int(self.model.geom_bodyid[geom1])
                    body2 = int(self.model.geom_bodyid[geom2])
                    if body1 == 0 or body2 == 0:
                        continue
                    name1 = mujoco.mj_id2name(
                        self.model, mujoco.mjtObj.mjOBJ_BODY, body1
                    ) or str(body1)
                    name2 = mujoco.mj_id2name(
                        self.model, mujoco.mjtObj.mjOBJ_BODY, body2
                    ) or str(body2)
                    pair = " <-> ".join(sorted((name1, name2)))
                    geom_name1 = str(self.model.geom(geom1).name or f"unnamed_geom_{geom1}")
                    geom_name2 = str(self.model.geom(geom2).name or f"unnamed_geom_{geom2}")
                    geom_pair = (
                        (geom_name1, geom_name2)
                        if geom_name1 <= geom_name2
                        else (geom_name2, geom_name1)
                    )
                    contacts.add(pair)
                    contact_bodies[geom_pair] = pair
                    max_penetration_by_contact[geom_pair] = max(
                        max_penetration_by_contact.get(geom_pair, 0.0),
                        max(0.0, -float(contact.dist)),
                    )
            elapsed_base += duration

        accepted_contacts: list[dict[str, float | str]] = []
        unexpected_contacts: list[str] = []
        for geom_pair in sorted(max_penetration_by_contact):
            pair = contact_bodies[geom_pair]
            penetration = max_penetration_by_contact[geom_pair]
            limit = self.reviewed_contact_limits_m.get(geom_pair)
            if limit is not None and penetration <= limit + 1e-12:
                accepted_contacts.append({
                    "pair": pair,
                    "geom_pair": " <-> ".join(geom_pair),
                    "max_penetration_m": penetration,
                    "limit_m": limit,
                })
            else:
                unexpected_contacts.append(pair)

        return {
            "duration_sec": self.duration_sec,
            "segment_durations_sec": list(self.segment_durations),
            "max_velocity_rad_s": max_velocity,
            "max_acceleration_rad_s2": max_acceleration,
            "max_jerk_rad_s3": max_jerk,
            "self_contacts": sorted(contacts),
            "accepted_self_contacts": accepted_contacts,
            "unexpected_self_contacts": unexpected_contacts,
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


def _model_bundle_sha256(model_path: Path) -> str:
    root = model_path.parent
    digest = hashlib.sha256()
    for path in sorted(candidate for candidate in root.rglob("*") if candidate.is_file()):
        digest.update(path.relative_to(root).as_posix().encode("utf-8"))
        digest.update(b"\0")
        digest.update(path.read_bytes())
        digest.update(b"\0")
    return digest.hexdigest()


def load_transition(model_path: Path | str = DEFAULT_MODEL, pose_path: Path | str = DEFAULT_POSE) -> StandingTransition:
    model_path = Path(model_path).expanduser().resolve()
    pose_path = Path(pose_path).expanduser().resolve()
    if not model_path.is_file():
        raise TransitionError(f"MuJoCo model does not exist: {model_path}")
    if not pose_path.is_file():
        raise TransitionError(f"reviewed pose does not exist: {pose_path}")
    if _model_bundle_sha256(model_path) != REVIEWED_MODEL_BUNDLE_SHA256:
        raise TransitionError("reviewed model digest mismatch")
    if hashlib.sha256(pose_path.read_bytes()).hexdigest() != REVIEWED_POSE_SHA256:
        raise TransitionError("reviewed pose digest mismatch")

    payload = json.loads(pose_path.read_text(encoding="utf-8"))
    if payload.get("schema") != "r1.violin.manual_tuned.v7":
        raise TransitionError("pose is not the exact user-reviewed v7 capture")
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

    captured_qpos = payload.get("captured_qpos_rad")
    if not isinstance(captured_qpos, list) or len(captured_qpos) != model.nq:
        raise TransitionError(f"v7 capture must contain exactly {model.nq} qpos values")
    target = np.asarray(captured_qpos, dtype=float)
    if not np.all(np.isfinite(target)):
        raise TransitionError("v7 capture contains non-finite qpos values")
    model_joint_order = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        for joint_id in range(model.njnt)
    ]
    if payload.get("qpos_joint_order") != model_joint_order:
        raise TransitionError("v7 qpos joint order does not match the compiled model")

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
        if target[address] != value:
            raise TransitionError(f"v7 captured qpos disagrees with target for {name}")
        addresses[name] = address
        clean_targets[name] = value

    controlled_addresses = set(addresses.values())
    for address in range(model.nq):
        if address not in controlled_addresses and target[address] != start[address]:
            raise TransitionError("v7 changes an unreviewed lower-body or waist joint")

    # Move all reviewed arm targets and head pitch first while retaining standing
    # head yaw, then apply head yaw as a separate bounded segment. The final
    # segment approaches the narrowly reviewed head/torso model-mesh interface;
    # validation still rejects every other contact or excess penetration.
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
        reviewed_contact_limits_m=REVIEWED_CONTACT_LIMITS_M,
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
        not report["unexpected_self_contacts"]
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
        "path_kind": "bounded_two_segment_v7_with_reviewed_head_torso_interface",
        "pose_schema": transition.pose_schema,
        "segment_count": transition.segment_count,
        "model": str(Path(args.model).resolve()),
        "pose": str(Path(args.pose).resolve()),
    })
    print(json.dumps(report, sort_keys=True), flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
