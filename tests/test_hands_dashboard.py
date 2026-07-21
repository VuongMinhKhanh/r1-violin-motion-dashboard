from __future__ import annotations

import unittest
import json
import threading
from urllib.request import Request, urlopen

import mujoco
import numpy as np

from r1_violin_motion_dashboard import dashboard
from r1_violin_motion_dashboard.hands import (
    CANONICAL_CHANNELS,
    LEFT_VIOLIN_HOLD,
    RIGHT_BOW_POWER_GRIP,
    DualHandMotionController,
    load_r1_with_revo2_hands,
)


class CombinedRevo2ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_r1_with_revo2_hands()

    def test_official_side_specific_hands_are_attached_to_r1(self):
        self.assertEqual(
            CANONICAL_CHANNELS,
            ("thumb_aux", "thumb_flex", "index_flex", "middle_flex", "ring_flex", "pinky_flex"),
        )
        self.assertEqual(len(CANONICAL_CHANNELS), 6)
        for side in ("left", "right"):
            for stem in (
                "thumb_metacarpal", "thumb_proximal", "thumb_distal",
                "index_proximal", "index_distal", "middle_proximal",
                "middle_distal", "ring_proximal", "ring_distal",
                "pinky_proximal", "pinky_distal",
            ):
                self.assertGreaterEqual(
                    mujoco.mj_name2id(
                        self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_{stem}_joint"
                    ),
                    0,
                )
        self.assertGreater(self.model.nq, 26)

    def test_mimics_are_derived_from_six_normalized_channels(self):
        hands = DualHandMotionController(self.model)
        hands.command("right", "to_pose")
        hands.tick(100.0)
        qpos = np.zeros(self.model.nq)
        hands.apply_to_qpos(qpos)

        def value(name: str) -> float:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            return float(qpos[self.model.jnt_qposadr[jid]])

        self.assertAlmostEqual(
            value("right_thumb_distal_joint"),
            value("right_thumb_proximal_joint"),
        )
        self.assertAlmostEqual(
            value("right_index_distal_joint"),
            min(1.63, 1.155 * value("right_index_proximal_joint")),
        )
        self.assertEqual(hands.status()["right"]["preset"], RIGHT_BOW_POWER_GRIP)
        self.assertEqual(hands.status()["left"]["preset"], LEFT_VIOLIN_HOLD)


class DualHandControllerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_r1_with_revo2_hands()

    def setUp(self):
        self.hands = DualHandMotionController(self.model)

    def test_both_hands_move_once_to_pose_and_back_to_exact_neutral(self):
        h = self.hands
        h.command("both", "to_pose")
        h.tick(100.0)
        status = h.status()
        self.assertEqual(status["left"]["state"], "POSE_HOLD")
        self.assertEqual(status["right"]["state"], "POSE_HOLD")
        held = h.normalized_values()
        h.tick(1000.0)
        self.assertEqual(h.normalized_values(), held)
        h.command("both", "to_neutral")
        h.tick(100.0)
        self.assertEqual(h.status()["left"]["state"], "NEUTRAL_HOLD")
        self.assertEqual(h.status()["right"]["state"], "NEUTRAL_HOLD")
        for values in h.normalized_values().values():
            self.assertEqual(values, {channel: 0.0 for channel in CANONICAL_CHANNELS})

    def test_speed_accepts_1_5x_only_while_selected_hands_are_held(self):
        h = self.hands
        status = h.set_speed_multiplier(1.5)
        self.assertEqual(status["speed_multiplier"], 1.5)
        h.command("both", "to_pose")
        with self.assertRaisesRegex(dashboard.MotionCommandError, "held"):
            h.set_speed_multiplier(1.0)
        h.command("both", "hold")
        paused = h.normalized_values()
        h.set_speed_multiplier(0.75)
        h.tick(50.0)
        self.assertEqual(h.normalized_values(), paused)
        h.command("both", "resume")
        h.tick(100.0)
        self.assertEqual(h.status()["right"]["state"], "POSE_HOLD")

    def test_1_5x_is_time_stretched_to_the_hand_velocity_cap(self):
        self.hands.set_speed_multiplier(1.5)
        qpos = np.zeros(self.model.nq)
        self.hands.apply_to_qpos(qpos)
        previous = qpos.copy()
        max_velocity = 0.0
        self.hands.command("both", "to_pose")
        for _ in range(1000):
            self.hands.tick(0.01)
            qpos = np.zeros(self.model.nq)
            self.hands.apply_to_qpos(qpos)
            max_velocity = max(max_velocity, float(np.max(np.abs(qpos - previous))) / 0.01)
            previous = qpos.copy()
            if self.hands.status()["left"]["state"] == "POSE_HOLD" and self.hands.status()["right"]["state"] == "POSE_HOLD":
                break
        self.assertLessEqual(max_velocity, 0.60)
        self.assertEqual(self.hands.status()["right"]["state"], "POSE_HOLD")

    def test_paused_speed_change_preserves_current_hand_pose_exactly(self):
        h = self.hands
        h.command("both", "to_pose")
        h.tick(1.0)
        h.command("both", "hold")
        before = h.normalized_values()
        h.set_speed_multiplier(1.5)
        self.assertEqual(h.normalized_values(), before)
        h.command("both", "resume")
        h.tick(100.0)
        self.assertEqual(h.status()["left"]["state"], "POSE_HOLD")
        self.assertEqual(h.status()["right"]["state"], "POSE_HOLD")

    def test_reversal_starts_from_current_held_values_without_jump(self):
        h = self.hands
        h.command("right", "to_pose")
        h.tick(0.4)
        h.command("right", "hold")
        before = h.normalized_values()["right"]
        h.command("right", "to_neutral")
        self.assertEqual(h.normalized_values()["right"], before)
        h.tick(0.01)
        after = h.normalized_values()["right"]
        self.assertTrue(all(after[k] <= before[k] + 1e-12 for k in CANONICAL_CHANNELS))


class InterruptReturnTests(unittest.TestCase):
    def test_return_to_standing_interrupts_forward_motion_without_snap(self):
        transition = dashboard.load_transition()
        controller = dashboard.EndpointHoldController(transition)
        controller.command("to_pose")
        controller.tick(transition.segment_durations[0] * 0.5)
        before = controller.qpos()
        status = controller.command("return_to_standing")
        self.assertEqual(status["state"], "MOVING_TO_STANDING")
        self.assertTrue(np.array_equal(controller.qpos(), before))
        controller.tick(100.0)
        self.assertEqual(controller.status()["state"], "STANDING_HOLD")
        self.assertTrue(np.array_equal(controller.qpos(), transition.start_qpos))
        self.assertEqual(controller.status()["last_command"], "reset_on_standing_arrival")


class IntegratedDashboardTests(unittest.TestCase):
    def setUp(self):
        self.controller = dashboard.ViolinDashboardController(dashboard.load_transition())
        self.server = dashboard.make_server(self.controller, "127.0.0.1", 0)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def post(self, path: str, payload: dict):
        request = Request(
            self.base + path,
            method="POST",
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json", "Origin": self.base},
        )
        with urlopen(request, timeout=5) as response:
            return json.load(response)

    def test_status_and_qpos_combine_v7_body_with_both_hands(self):
        status = self.controller.status()
        self.assertEqual(status["schema"], "r1.violin.motion-dashboard.v4")
        self.assertIn("hands", status)
        self.assertEqual(self.controller.qpos().shape, (self.controller.model.nq,))
        self.controller.command("to_pose")
        self.controller.hand_command("both", "to_pose")
        self.controller.tick(100.0)
        self.assertEqual(self.controller.status()["state"], "POSE_HOLD")
        self.assertEqual(self.controller.status()["hands"]["right"]["state"], "POSE_HOLD")

    def test_hand_api_moves_both_and_accepts_1_5x_while_held(self):
        speed = self.post("/api/hands/speed", {"multiplier": 1.5})
        self.assertEqual(speed["hands"]["speed_multiplier"], 1.5)
        moving = self.post("/api/hands/command", {"side": "both", "command": "to_pose"})
        self.assertEqual(moving["hands"]["left"]["state"], "MOVING_TO_POSE")
        self.assertEqual(moving["hands"]["right"]["state"], "MOVING_TO_POSE")

    def test_ui_has_separate_hands_tab_and_interrupt_return(self):
        html = dashboard.UI_PATH.read_text(encoding="utf-8")
        for required in (
            'id="motionTabButton"', 'id="handsTabButton"', 'id="handsPanel"',
            'id="leftHandToPoseBtn"', 'id="leftHandToNeutralBtn"',
            'id="rightHandToPoseBtn"', 'id="rightHandToNeutralBtn"',
            'id="bothHandsToPoseBtn"', 'id="bothHandsToNeutralBtn"',
            'id="handSpeedSlider"', 'max="1.50"', 'id="returnStandingBtn"',
            "RIGHT_BOW_POWER_GRIP", "LEFT_VIOLIN_HOLD",
        ):
            self.assertIn(required, html)


if __name__ == "__main__":
    unittest.main()
