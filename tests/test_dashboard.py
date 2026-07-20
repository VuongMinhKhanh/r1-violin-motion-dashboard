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

    def post(self, command: str, origin: str | None = None):
        request = Request(
            self.base + "/api/command",
            data=json.dumps({"command": command}).encode(),
            headers={"Content-Type": "application/json", "Origin": origin or self.origin},
            method="POST",
        )
        with urlopen(request, timeout=3) as response:
            return json.load(response)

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

    def test_ui_has_bidirectional_controls_and_persistent_reset_ack(self):
        html = dashboard.UI_PATH.read_text(encoding="utf-8")
        for text in (
            'id="toPoseBtn"', 'id="toStandingBtn"', 'id="resetBtn"',
            'id="resetAck"', "No looping", "Standing reset acknowledged",
            "Synthetic deterministic joint-space transition—not captured human motion.",
        ):
            self.assertIn(text, html)


if __name__ == "__main__":
    unittest.main()
