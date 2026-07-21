from __future__ import annotations

import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np

from r1_violin_motion_dashboard import dashboard


class EndpointControllerTests(unittest.TestCase):
    def setUp(self):
        self.transition = dashboard.load_transition()
        self.controller = dashboard.EndpointHoldController(self.transition)

    def test_each_direction_runs_once_and_holds_forever(self):
        c, t = self.controller, self.transition
        c.command("to_pose")
        c.tick(t.duration_sec)
        self.assertEqual(c.status()["state"], "POSE_HOLD")
        pose = c.qpos()
        c.tick(1000.0)
        self.assertTrue(np.array_equal(c.qpos(), pose))
        c.command("to_standing")
        c.tick(t.duration_sec)
        self.assertEqual(c.status()["state"], "STANDING_HOLD")
        standing = c.qpos()
        c.tick(1000.0)
        self.assertTrue(np.array_equal(c.qpos(), standing))
        self.assertFalse(c.status()["looping"])

    def test_reset_is_clickable_at_standing_acknowledged_and_motionless(self):
        c, t = self.controller, self.transition
        before = c.qpos()
        self.assertTrue(c.status()["allowed"]["reset"])
        status = c.command("reset")
        self.assertEqual(status["last_command"], "reset")
        self.assertEqual(status["command_revision"], 1)
        self.assertEqual(status["state"], "STANDING_HOLD")
        self.assertTrue(np.array_equal(c.qpos(), before))
        c.command("to_pose")
        c.tick(t.duration_sec)
        with self.assertRaisesRegex(dashboard.MotionCommandError, "never moves or snaps"):
            c.command("reset")
        self.assertTrue(np.array_equal(c.qpos(), t.target_qpos))

    def test_hold_resume_does_not_change_direction(self):
        c = self.controller
        c.command("to_pose")
        c.tick(1.0)
        c.command("hold")
        held = c.qpos()
        c.tick(100.0)
        self.assertTrue(np.array_equal(c.qpos(), held))
        c.command("resume")
        self.assertEqual(c.status()["state"], "MOVING_TO_POSE")

    def test_caution_speed_profile_shortens_motion_without_changing_path(self):
        c, t = self.controller, self.transition
        status = c.set_speed_multiplier(1.25)
        profile = status["speed_profile"]
        self.assertEqual(profile["zone"], "caution")
        self.assertTrue(profile["start_allowed"])
        self.assertAlmostEqual(profile["multiplier"], 1.25)
        self.assertAlmostEqual(profile["effective_duration_sec"], t.duration_sec / 1.25)
        self.assertAlmostEqual(profile["max_velocity_rad_s"], 0.1875)
        c.command("to_pose")
        c.tick(t.duration_sec / 1.25)
        self.assertEqual(c.status()["state"], "POSE_HOLD")
        self.assertTrue(np.array_equal(c.qpos(), t.target_qpos))

    def test_danger_zone_blocks_start_and_speed_changes_during_motion(self):
        c = self.controller
        blocked = c.set_speed_multiplier(1.50)
        self.assertEqual(blocked["speed_profile"]["zone"], "blocked")
        self.assertFalse(blocked["speed_profile"]["start_allowed"])
        self.assertFalse(blocked["allowed"]["to_pose"])
        with self.assertRaisesRegex(dashboard.MotionCommandError, "blocked speed"):
            c.command("to_pose")

        c.set_speed_multiplier(1.00)
        c.command("to_pose")
        with self.assertRaisesRegex(dashboard.MotionCommandError, "holding an endpoint"):
            c.set_speed_multiplier(0.75)


class AdjustedPoseMotionTests(unittest.TestCase):
    def setUp(self):
        self.transition = dashboard.load_transition()
        self.controller = dashboard.EndpointHoldController(self.transition)

    def test_exact_v7_pose_is_reached_by_the_bidirectional_motion_controller(self):
        expected = np.array([
            *([0.0] * 14),
            0.575076, 0.45109, 1.06875, -0.96564, -1.22874,
            -1.0625, -0.499899, 1.26807, -0.427736, 0.287985,
            0.370709, 0.923266,
        ])
        status = self.controller.status()
        self.assertEqual(status["pose_schema"], "r1.violin.manual_tuned.v7")
        self.assertTrue(status["trajectory_available"])
        self.assertTrue(status["allowed"]["to_pose"])
        self.assertEqual(
            status["reviewed_self_contacts"],
            ["head_yaw_link <-> waist_yaw_link"],
        )
        self.controller.command("to_pose")
        self.controller.tick(self.transition.duration_sec)
        self.assertEqual(self.controller.status()["state"], "POSE_HOLD")
        self.assertTrue(np.array_equal(self.controller.qpos(), expected))

    def test_exact_v7_returns_to_standing_through_the_reverse_path(self):
        self.controller.command("to_pose")
        self.controller.tick(self.transition.duration_sec)
        self.controller.command("to_standing")
        self.controller.tick(self.transition.duration_sec)
        self.assertEqual(self.controller.status()["state"], "STANDING_HOLD")
        self.assertTrue(
            np.array_equal(self.controller.qpos(), self.transition.start_qpos)
        )


class ApiAndUiTests(unittest.TestCase):
    def setUp(self):
        self.controller = dashboard.EndpointHoldController(dashboard.load_transition())
        self.server = dashboard.make_server(self.controller, "127.0.0.1", 0)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"
        self.origin = self.base

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def post_json(self, path: str, payload: dict, origin: str | None = None):
        request = Request(
            self.base + path,
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json", "Origin": origin or self.origin},
            method="POST",
        )
        with urlopen(request, timeout=3) as response:
            return json.load(response)

    def post(self, command: str, origin: str | None = None):
        return self.post_json("/api/command", {"command": command}, origin)

    def test_health_endpoint_is_lightweight_and_simulation_only(self):
        with urlopen(self.base + "/healthz", timeout=3) as response:
            payload = json.load(response)
        self.assertEqual(payload, {"status": "ok", "simulation_only": True})

    def test_same_origin_api_accepts_standing_reset_and_rejects_cross_origin(self):
        status = self.post("reset")
        self.assertEqual(status["last_command"], "reset")
        self.assertTrue(status["allowed"]["reset"])
        with self.assertRaises(HTTPError) as blocked:
            self.post("reset", "http://evil.invalid")
        self.assertEqual(blocked.exception.code, 403)

    def test_speed_api_sets_profile_and_danger_profile_blocks_motion(self):
        caution = self.post_json("/api/speed", {"multiplier": 1.25})
        self.assertEqual(caution["speed_profile"]["zone"], "caution")
        blocked = self.post_json("/api/speed", {"multiplier": 1.50})
        self.assertEqual(blocked["speed_profile"]["zone"], "blocked")
        with self.assertRaises(HTTPError) as rejected:
            self.post("to_pose")
        self.assertEqual(rejected.exception.code, 409)

    def test_ui_has_bidirectional_controls_and_persistent_reset_ack(self):
        html = dashboard.UI_PATH.read_text(encoding="utf-8")
        for text in (
            'id="toPoseBtn"', 'id="toStandingBtn"', 'id="resetBtn"',
            'id="resetAck"', 'id="speedSlider"', 'id="speedZone"',
            'id="speedDuration"', 'id="speedVelocity"', 'id="speedAcceleration"',
            'id="speedJerk"', "Verified simulation", "Caution", "Danger · motion blocked",
            "No looping", "Standing reset acknowledged",
            "Synthetic deterministic joint-space transition—not captured human motion.",
            "Exact adjusted v7 pose", "Reviewed model-interface contact",
            "head_yaw_link &lt;-&gt; waist_yaw_link",
        ):
            self.assertIn(text, html)
        self.assertNotIn('id="staticPosePanel"', html)
        self.assertNotIn('id="reapplyPoseBtn"', html)


class AdjustedPoseMotionApiTests(unittest.TestCase):
    def setUp(self):
        self.controller = dashboard.EndpointHoldController(dashboard.load_transition())
        self.server = dashboard.make_server(self.controller, "127.0.0.1", 0)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"
        self.origin = self.base

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=3)

    def post(self, action):
        request = Request(
            self.base + "/api/command",
            method="POST",
            data=json.dumps({"command": action}).encode(),
            headers={"Content-Type": "application/json", "Origin": self.origin},
        )
        with urlopen(request, timeout=3) as response:
            return json.load(response)

    def test_status_discloses_reviewed_contact_and_api_starts_v7_motion(self):
        with urlopen(self.base + "/api/status", timeout=3) as response:
            status = json.load(response)
        self.assertEqual(status["pose_schema"], "r1.violin.manual_tuned.v7")
        self.assertEqual(
            status["reviewed_self_contacts"],
            ["head_yaw_link <-> waist_yaw_link"],
        )
        moving = self.post("to_pose")
        self.assertEqual(moving["state"], "MOVING_TO_POSE")


if __name__ == "__main__":
    unittest.main()
