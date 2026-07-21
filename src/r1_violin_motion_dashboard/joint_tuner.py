"""MuJoCo-native numbered joint controls for simulation-only pose tuning."""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import argparse
import json
from pathlib import Path
import tempfile
import time
from xml.etree import ElementTree

import mujoco
import numpy as np

from .motion import DEFAULT_MODEL, DEFAULT_POSE


@dataclass(frozen=True)
class JointControl:
    number: int
    joint_name: str
    actuator_name: str
    joint_id: int
    actuator_id: int
    qpos_address: int
    limits: np.ndarray


def create_manual_model(model_path: Path) -> tuple[mujoco.MjModel, tuple[JointControl, ...]]:
    """Compile a model whose native Control panel has one slider per scalar joint."""
    model_path = Path(model_path).resolve()
    source_model = mujoco.MjModel.from_xml_path(str(model_path))
    joint_ids = [
        joint_id
        for joint_id in range(source_model.njnt)
        if source_model.jnt_type[joint_id]
        in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE)
        and source_model.jnt_limited[joint_id]
    ]
    if not joint_ids:
        raise ValueError("model has no limited scalar joints to expose")

    tree = ElementTree.parse(model_path)
    root = tree.getroot()
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ElementTree.SubElement(root, "compiler")
    compiler.set("meshdir", str(model_path.parent / "meshes"))

    actuator = root.find("actuator")
    if actuator is None:
        actuator = ElementTree.SubElement(root, "actuator")
    elif len(actuator):
        raise ValueError("manual tuner requires a source model without actuators")

    actuator_names: list[str] = []
    for number, joint_id in enumerate(joint_ids):
        joint_name = mujoco.mj_id2name(
            source_model, mujoco.mjtObj.mjOBJ_JOINT, joint_id
        )
        if joint_name is None:
            raise ValueError(f"joint {joint_id} has no name")
        low, high = source_model.jnt_range[joint_id]
        actuator_name = f"J{number:02d} {joint_name}"
        ElementTree.SubElement(
            actuator,
            "position",
            name=actuator_name,
            joint=joint_name,
            kp="1",
            ctrllimited="true",
            ctrlrange=f"{low:.17g} {high:.17g}",
        )
        actuator_names.append(actuator_name)

    temporary_path: str | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb", prefix="r1-native-joint-tuner-", suffix=".xml", delete=False
        ) as temporary:
            tree.write(temporary, encoding="utf-8", xml_declaration=True)
            temporary_path = temporary.name
        model = mujoco.MjModel.from_xml_path(temporary_path)
    finally:
        if temporary_path is not None:
            Path(temporary_path).unlink(missing_ok=True)

    controls = tuple(
        JointControl(
            number=number,
            joint_name=mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id),
            actuator_name=actuator_names[number],
            joint_id=joint_id,
            actuator_id=mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_names[number]
            ),
            qpos_address=int(model.jnt_qposadr[joint_id]),
            limits=np.asarray(model.jnt_range[joint_id], dtype=float).copy(),
        )
        for number, joint_id in enumerate(joint_ids)
    )
    return model, controls


def initialize_data(
    model: mujoco.MjModel,
    controls: tuple[JointControl, ...],
    *,
    pose_path: Path | None,
) -> mujoco.MjData:
    """Initialize native sliders and qpos at standing or a reviewed pose."""
    data = mujoco.MjData(model)
    if pose_path is not None:
        payload = json.loads(Path(pose_path).read_text(encoding="utf-8"))
        targets = payload.get("joint_targets_rad")
        if not isinstance(targets, dict):
            raise ValueError("pose does not contain joint_targets_rad")
        for joint_name, raw_value in targets.items():
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            if joint_id < 0:
                raise ValueError(f"pose references unknown joint: {joint_name}")
            value = float(raw_value)
            low, high = model.jnt_range[joint_id]
            if not low <= value <= high:
                raise ValueError(f"pose target is outside limits: {joint_name}")
            data.qpos[int(model.jnt_qposadr[joint_id])] = value

    for control in controls:
        data.ctrl[control.actuator_id] = data.qpos[control.qpos_address]
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)
    return data


def apply_controls(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    controls: tuple[JointControl, ...],
) -> None:
    """Apply native Control-panel values directly as bounded joint positions."""
    for control in controls:
        value = float(np.clip(data.ctrl[control.actuator_id], *control.limits))
        data.ctrl[control.actuator_id] = value
        data.qpos[control.qpos_address] = value
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)


def ensure_right_ui(viewer) -> None:
    """Keep MuJoCo's native right-side Control panel visible under WSLg."""
    simulate = viewer._sim()
    if simulate is not None:
        simulate.ui1_enable = True


def shutdown_viewer(viewer, *, sleeper: Callable[[float], None] = time.sleep) -> None:
    """Close the viewer and let WSLg's native render thread finish teardown."""
    viewer.close()
    sleeper(0.25)


def parser() -> argparse.ArgumentParser:
    command = argparse.ArgumentParser(
        description=(
            "Open the R1 model with numbered joint sliders in MuJoCo's native "
            "Control panel; no HTTP server or browser dashboard is started."
        )
    )
    command.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    command.add_argument("--pose", type=Path, default=DEFAULT_POSE)
    command.add_argument("--initial", choices=("standing", "pose"), default="pose")
    command.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Seconds to keep the viewer open; zero means until manually closed.",
    )
    return command


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    if args.duration < 0.0:
        raise SystemExit("--duration must be non-negative")

    model, controls = create_manual_model(args.model)
    data = initialize_data(
        model,
        controls,
        pose_path=args.pose if args.initial == "pose" else None,
    )

    print("R1 MUJOCO NATIVE JOINT TUNER — SIMULATION ONLY", flush=True)
    print(
        "Use MuJoCo's right-side Control panel. Each Jxx slider is a joint "
        "position in radians and is clamped to the model limit.",
        flush=True,
    )
    print("No dashboard, DDS, SDK network, LowCmd, or robot hardware output.", flush=True)
    for control in controls:
        print(
            f"J{control.number:02d} {control.joint_name}: "
            f"[{control.limits[0]:.6f}, {control.limits[1]:.6f}] rad",
            flush=True,
        )

    import mujoco.viewer

    viewer = mujoco.viewer.launch_passive(
        model,
        data,
        show_left_ui=True,
        show_right_ui=True,
    )
    ensure_right_ui(viewer)
    viewer.cam.lookat[:] = [0.04, 0.0, -0.14]
    viewer.cam.distance = 1.50
    viewer.cam.azimuth = 180.0
    viewer.cam.elevation = 0.0
    viewer.cam.orthographic = 1

    started = time.monotonic()
    try:
        while viewer.is_running():
            if args.duration > 0.0 and time.monotonic() - started >= args.duration:
                break
            with viewer.lock():
                ensure_right_ui(viewer)
                apply_controls(model, data, controls)
            viewer.sync()
            time.sleep(1.0 / 60.0)
    except KeyboardInterrupt:
        pass
    finally:
        shutdown_viewer(viewer)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
