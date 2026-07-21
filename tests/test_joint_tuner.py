from __future__ import annotations

from pathlib import Path
import unittest

import mujoco
import numpy as np

from r1_violin_motion_dashboard import joint_tuner, motion


class NativeJointTunerTests(unittest.TestCase):
    def test_manual_model_exposes_every_limited_scalar_joint_as_numbered_control(self):
        model, controls = joint_tuner.create_manual_model(motion.DEFAULT_MODEL)
        limited_scalar_joints = [
            jid
            for jid in range(model.njnt)
            if model.jnt_type[jid]
            in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE)
            and model.jnt_limited[jid]
        ]
        self.assertEqual(len(controls), len(limited_scalar_joints))
        self.assertEqual(model.nu, len(controls))
        for number, control in enumerate(controls):
            self.assertEqual(control.number, number)
            self.assertEqual(control.actuator_name, f"J{number:02d} {control.joint_name}")
            self.assertEqual(control.joint_id, limited_scalar_joints[number])
            self.assertEqual(control.qpos_address, model.jnt_qposadr[control.joint_id])
            self.assertTrue(np.array_equal(model.actuator_ctrlrange[control.actuator_id], control.limits))
    def test_pose_initialization_and_native_slider_updates_are_joint_limited(self):
        model, controls = joint_tuner.create_manual_model(motion.DEFAULT_MODEL)
        data = joint_tuner.initialize_data(
            model, controls, pose_path=motion.DEFAULT_POSE
        )
        left_wrist = next(
            control for control in controls
            if control.joint_name == "left_wrist_roll_joint"
        )
        self.assertAlmostEqual(data.qpos[left_wrist.qpos_address], -1.22874)
        self.assertAlmostEqual(data.ctrl[left_wrist.actuator_id], -1.22874)

        before = data.qpos.copy()
        data.ctrl[left_wrist.actuator_id] = left_wrist.limits[1] + 1.0
        joint_tuner.apply_controls(model, data, controls)
        self.assertEqual(data.ctrl[left_wrist.actuator_id], left_wrist.limits[1])
        self.assertEqual(data.qpos[left_wrist.qpos_address], left_wrist.limits[1])
        changed = np.flatnonzero(data.qpos != before).tolist()
        self.assertEqual(changed, [left_wrist.qpos_address])
        self.assertTrue(np.array_equal(data.qvel, np.zeros(model.nv)))

    def test_right_control_panel_is_forced_visible(self):
        class FakeSim:
            ui1_enable = False

        class FakeViewer:
            def __init__(self):
                self.sim = FakeSim()

            def _sim(self):
                return self.sim

        viewer = FakeViewer()
        joint_tuner.ensure_right_ui(viewer)
        self.assertTrue(viewer.sim.ui1_enable)

    def test_viewer_shutdown_waits_for_native_thread_teardown(self):
        events: list[tuple[str, float | None]] = []

        class FakeViewer:
            def close(self) -> None:
                events.append(("close", None))

        joint_tuner.shutdown_viewer(
            FakeViewer(), sleeper=lambda seconds: events.append(("sleep", seconds))
        )
        self.assertEqual(events, [("close", None), ("sleep", 0.25)])

    def test_cli_defaults_to_pose_and_has_a_dedicated_native_entrypoint(self):
        args = joint_tuner.parser().parse_args([])
        self.assertEqual(args.initial, "pose")
        self.assertEqual(args.model, motion.DEFAULT_MODEL)
        self.assertEqual(args.pose, motion.DEFAULT_POSE)
        pyproject = Path(__file__).resolve().parents[1] / "pyproject.toml"
        self.assertIn(
            'r1-violin-joint-tuner = "r1_violin_motion_dashboard.joint_tuner:main"',
            pyproject.read_text(encoding="utf-8"),
        )


if __name__ == "__main__":
    unittest.main()
