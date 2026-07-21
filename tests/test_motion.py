from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from r1_violin_motion_dashboard import motion


class MotionAcceptanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.transition = motion.load_transition()

    def test_reviewed_endpoints_and_uncontrolled_joints_are_exact(self):
        t = self.transition
        self.assertEqual(t.pose_schema, "r1.violin.manual_tuned.v7")
        self.assertEqual(motion.DEFAULT_POSE.name, "violin_pose_v7_manual_tuned.json")
        self.assertTrue(np.array_equal(t.sample(0.0), t.start_qpos))
        self.assertTrue(np.array_equal(t.sample(t.duration_sec), t.target_qpos))
        artifact = json.loads(motion.DEFAULT_POSE.read_text(encoding="utf-8"))
        self.assertTrue(
            np.array_equal(t.target_qpos, np.asarray(artifact["captured_qpos_rad"]))
        )
        controlled = set(t.commanded_qpos_addresses.values())
        for address in range(t.model.nq):
            if address not in controlled:
                self.assertEqual(t.start_qpos[address], t.target_qpos[address])

    def test_manual_tuned_v7_is_the_exact_motion_default(self):
        v7_path = motion.PACKAGE_ROOT / "assets" / "poses" / "violin_pose_v7_manual_tuned.json"
        self.assertEqual(motion.DEFAULT_POSE, v7_path)
        revised = json.loads(v7_path.read_text(encoding="utf-8"))
        expected_qpos = [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.575076, 0.45109, 1.06875, -0.96564, -1.22874,
            -1.0625, -0.499899, 1.26807, -0.427736, 0.287985,
            0.370709, 0.923266,
        ]
        expected_targets = {
            "left_shoulder_pitch_joint": 0.575076,
            "left_shoulder_roll_joint": 0.45109,
            "left_shoulder_yaw_joint": 1.06875,
            "left_elbow_joint": -0.96564,
            "left_wrist_roll_joint": -1.22874,
            "right_shoulder_pitch_joint": -1.0625,
            "right_shoulder_roll_joint": -0.499899,
            "right_shoulder_yaw_joint": 1.26807,
            "right_elbow_joint": -0.427736,
            "right_wrist_roll_joint": 0.287985,
            "head_pitch_joint": 0.370709,
            "head_yaw_joint": 0.923266,
        }
        self.assertEqual(revised["schema"], "r1.violin.manual_tuned.v7")
        self.assertEqual(revised["captured_qpos_rad"], expected_qpos)
        self.assertEqual(revised["joint_targets_rad"], expected_targets)
        self.assertEqual(revised["change_scope"], list(expected_targets))

    def test_two_segment_path_accepts_only_the_reviewed_head_torso_interface(self):
        t = self.transition
        self.assertEqual(t.segment_count, 2)
        yaw = t.commanded_qpos_addresses["head_yaw_joint"]
        self.assertEqual(t.waypoints[1][yaw], t.start_qpos[yaw])
        report = t.validate(samples_per_segment=301)
        pair = "head_yaw_link <-> waist_yaw_link"
        self.assertEqual(report["self_contacts"], [pair])
        self.assertEqual(report["unexpected_self_contacts"], [])
        self.assertEqual(len(report["accepted_self_contacts"]), 1)
        accepted = report["accepted_self_contacts"][0]
        self.assertEqual(accepted["pair"], pair)
        self.assertEqual(
            accepted["geom_pair"],
            "head_yaw_collision <-> waist_yaw_collision",
        )
        self.assertLessEqual(accepted["max_penetration_m"], accepted["limit_m"])
        self.assertEqual(
            accepted["limit_m"],
            motion.REVIEWED_CONTACT_LIMITS_M[
                ("head_yaw_collision", "waist_yaw_collision")
            ],
        )
        self.assertEqual(report["joint_limit_violations"], [])
        self.assertLessEqual(report["max_velocity_rad_s"], motion.MAX_VELOCITY_RAD_S + 1e-10)
        self.assertLessEqual(report["max_acceleration_rad_s2"], motion.MAX_ACCELERATION_RAD_S2 + 1e-10)
        self.assertLessEqual(report["max_jerk_rad_s3"], motion.MAX_JERK_RAD_S3 + 1e-10)
        self.assertLess(t.duration_sec, 30.0)

    def test_release_loader_rejects_modified_v7_pose_bytes(self):
        payload = json.loads(motion.DEFAULT_POSE.read_text(encoding="utf-8"))
        payload["captured_qpos_rad"][14] = 0.25
        payload["joint_targets_rad"]["left_shoulder_pitch_joint"] = 0.25
        with tempfile.TemporaryDirectory() as directory:
            changed_pose = Path(directory) / motion.DEFAULT_POSE.name
            changed_pose.write_text(json.dumps(payload), encoding="utf-8")
            with self.assertRaisesRegex(motion.TransitionError, "reviewed pose digest"):
                motion.load_transition(pose_path=changed_pose)

    def test_release_loader_rejects_modified_model_bytes(self):
        model_text = motion.DEFAULT_MODEL.read_text(encoding="utf-8")
        model_text = model_text.replace(
            'name="head_yaw_collision"',
            'name="head_yaw_collision_changed"',
            1,
        )
        with tempfile.TemporaryDirectory() as directory:
            changed_model = Path(directory) / motion.DEFAULT_MODEL.name
            changed_model.write_text(model_text, encoding="utf-8")
            with self.assertRaisesRegex(motion.TransitionError, "reviewed model digest"):
                motion.load_transition(model_path=changed_model)

    def test_reviewed_contact_is_scoped_to_exact_named_collision_geoms(self):
        t = self.transition
        self.assertEqual(
            t.reviewed_contact_limits_m,
            {("head_yaw_collision", "waist_yaw_collision"): 0.0032},
        )
        for geom_name in ("head_yaw_collision", "waist_yaw_collision"):
            geom_id = t.model.geom(geom_name).id
            self.assertGreaterEqual(geom_id, 0)
            self.assertNotEqual(int(t.model.geom_contype[geom_id]), 0)
            self.assertNotEqual(int(t.model.geom_conaffinity[geom_id]), 0)

    def test_bundled_assets_are_relocatable(self):
        model_text = motion.DEFAULT_MODEL.read_text(encoding="utf-8")
        pose_text = motion.DEFAULT_POSE.read_text(encoding="utf-8")
        self.assertIn('meshdir="meshes"', model_text)
        self.assertNotIn("/home/", model_text)
        self.assertNotIn("/home/", pose_text)


if __name__ == "__main__":
    unittest.main()
