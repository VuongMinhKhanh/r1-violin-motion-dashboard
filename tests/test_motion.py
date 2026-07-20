from __future__ import annotations

import unittest

import numpy as np

from r1_violin_motion_dashboard import motion


class MotionAcceptanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.transition = motion.load_transition()

    def test_reviewed_endpoints_and_uncontrolled_joints_are_exact(self):
        t = self.transition
        self.assertEqual(t.pose_schema, "r1.violin.static_head_lookat.v5")
        self.assertTrue(np.array_equal(t.sample(0.0), t.start_qpos))
        self.assertTrue(np.array_equal(t.sample(t.duration_sec), t.target_qpos))
        controlled = set(t.commanded_qpos_addresses.values())
        for address in range(t.model.nq):
            if address not in controlled:
                self.assertEqual(t.start_qpos[address], t.target_qpos[address])

    def test_two_segment_path_passes_dense_model_acceptance(self):
        t = self.transition
        self.assertEqual(t.segment_count, 2)
        yaw = t.commanded_qpos_addresses["head_yaw_joint"]
        self.assertEqual(t.waypoints[1][yaw], t.start_qpos[yaw])
        report = t.validate(samples_per_segment=301)
        self.assertEqual(report["self_contacts"], [])
        self.assertEqual(report["joint_limit_violations"], [])
        self.assertLessEqual(report["max_velocity_rad_s"], motion.MAX_VELOCITY_RAD_S + 1e-10)
        self.assertLessEqual(report["max_acceleration_rad_s2"], motion.MAX_ACCELERATION_RAD_S2 + 1e-10)
        self.assertLessEqual(report["max_jerk_rad_s3"], motion.MAX_JERK_RAD_S3 + 1e-10)
        self.assertLess(t.duration_sec, 24.0)

    def test_bundled_assets_are_relocatable(self):
        model_text = motion.DEFAULT_MODEL.read_text(encoding="utf-8")
        pose_text = motion.DEFAULT_POSE.read_text(encoding="utf-8")
        self.assertIn('meshdir="meshes"', model_text)
        self.assertNotIn("/home/", model_text)
        self.assertNotIn("/home/", pose_text)


if __name__ == "__main__":
    unittest.main()
