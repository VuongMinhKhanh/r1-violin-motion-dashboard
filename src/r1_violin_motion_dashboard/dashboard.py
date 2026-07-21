#!/usr/bin/env python3
"""Local, simulation-only dashboard for reviewed R1 violin endpoint motion.

This process has no DDS, Unitree SDK, or robot command dependency. It controls
only a fixed-base MuJoCo viewer using the verified synthetic two-segment path.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import sys
import threading
import time
from typing import cast
from urllib.parse import urlparse
import webbrowser

import mujoco
import numpy as np

PACKAGE_ROOT = Path(__file__).resolve().parent

from .motion import (
    MAX_ACCELERATION_RAD_S2,
    MAX_JERK_RAD_S3,
    MAX_VELOCITY_RAD_S,
    REVIEWED_CONTACT_BODY_PAIRS,
    StandingTransition,
    load_transition,
)
from .errors import MotionCommandError
from .hands import DualHandMotionController, load_r1_with_revo2_hands


MIN_SPEED_MULTIPLIER = 0.50
VERIFIED_SPEED_MULTIPLIER = 1.00
MAX_ALLOWED_SPEED_MULTIPLIER = 1.25
MAX_SELECTABLE_SPEED_MULTIPLIER = 1.50


class EndpointHoldController:
    """One-shot A↔B simulation state machine with persistent endpoint holds."""

    STANDING_HOLD = "STANDING_HOLD"
    MOVING_TO_POSE = "MOVING_TO_POSE"
    POSE_HOLD = "POSE_HOLD"
    MOVING_TO_STANDING = "MOVING_TO_STANDING"
    PAUSED_TO_POSE = "PAUSED_TO_POSE"
    PAUSED_TO_STANDING = "PAUSED_TO_STANDING"

    def __init__(self, transition: StandingTransition) -> None:
        self.transition = transition
        self.model = transition.model
        self._lock = threading.RLock()
        self._state = self.STANDING_HOLD
        self._elapsed = 0.0
        self._qpos = transition.start_qpos.copy()
        self._command_revision = 0
        self._last_command = "initialize"
        self._speed_multiplier = VERIFIED_SPEED_MULTIPLIER
        baseline = transition.validate(samples_per_segment=2)
        self._baseline_max_velocity = cast(float, baseline["max_velocity_rad_s"])
        self._baseline_max_acceleration = cast(float, baseline["max_acceleration_rad_s2"])
        self._baseline_max_jerk = cast(float, baseline["max_jerk_rad_s3"])

    def set_speed_multiplier(self, multiplier: float) -> dict:
        multiplier = float(multiplier)
        if not math.isfinite(multiplier):
            raise MotionCommandError("speed multiplier must be finite")
        if not MIN_SPEED_MULTIPLIER <= multiplier <= MAX_SELECTABLE_SPEED_MULTIPLIER:
            raise MotionCommandError(
                f"speed multiplier must be between {MIN_SPEED_MULTIPLIER:.2f}x "
                f"and {MAX_SELECTABLE_SPEED_MULTIPLIER:.2f}x"
            )
        with self._lock:
            if self._state not in {self.STANDING_HOLD, self.POSE_HOLD}:
                raise MotionCommandError("speed can be changed only while holding an endpoint")
            self._speed_multiplier = multiplier
            self._command_revision += 1
            self._last_command = "set_speed"
            return self.status()

    def _speed_profile(self) -> dict:
        multiplier = self._speed_multiplier
        if multiplier <= VERIFIED_SPEED_MULTIPLIER:
            zone = "verified"
        elif multiplier <= MAX_ALLOWED_SPEED_MULTIPLIER:
            zone = "caution"
        else:
            zone = "blocked"
        return {
            "multiplier": multiplier,
            "minimum_multiplier": MIN_SPEED_MULTIPLIER,
            "verified_max_multiplier": VERIFIED_SPEED_MULTIPLIER,
            "allowed_max_multiplier": MAX_ALLOWED_SPEED_MULTIPLIER,
            "selectable_max_multiplier": MAX_SELECTABLE_SPEED_MULTIPLIER,
            "zone": zone,
            "start_allowed": zone != "blocked",
            "effective_duration_sec": self.transition.duration_sec / multiplier,
            "max_velocity_rad_s": self._baseline_max_velocity * multiplier,
            "max_acceleration_rad_s2": self._baseline_max_acceleration * multiplier**2,
            "max_jerk_rad_s3": self._baseline_max_jerk * multiplier**3,
        }

    def _moving_state(self) -> str | None:
        if self._state in {self.MOVING_TO_POSE, self.PAUSED_TO_POSE}:
            return self.MOVING_TO_POSE
        if self._state in {self.MOVING_TO_STANDING, self.PAUSED_TO_STANDING}:
            return self.MOVING_TO_STANDING
        return None

    def _update_qpos(self) -> None:
        if self._state == self.STANDING_HOLD:
            self._qpos = self.transition.start_qpos.copy()
        elif self._state == self.POSE_HOLD:
            self._qpos = self.transition.target_qpos.copy()
        elif self._moving_state() == self.MOVING_TO_POSE:
            self._qpos = self.transition.sample(self._elapsed)
        elif self._moving_state() == self.MOVING_TO_STANDING:
            self._qpos = self.transition.sample(self.transition.duration_sec - self._elapsed)

    def command(self, action: str) -> dict:
        action = str(action).strip().lower()
        with self._lock:
            before_qpos = self._qpos.copy()
            if action == "to_pose":
                if not self._speed_profile()["start_allowed"]:
                    raise MotionCommandError("blocked speed profile cannot start motion")
                if self._state != self.STANDING_HOLD:
                    if self._state in {self.MOVING_TO_POSE, self.PAUSED_TO_POSE}:
                        raise MotionCommandError("standing-to-pose motion must finish or reset first")
                    raise MotionCommandError("standing-to-pose requires standing hold")
                self._state = self.MOVING_TO_POSE
                self._elapsed = 0.0
            elif action == "to_standing":
                if not self._speed_profile()["start_allowed"]:
                    raise MotionCommandError("blocked speed profile cannot start motion")
                if self._state != self.POSE_HOLD:
                    if self._moving_state() is not None:
                        raise MotionCommandError("current motion must finish or reset before changing direction")
                    raise MotionCommandError("pose-to-standing requires pose hold")
                self._state = self.MOVING_TO_STANDING
                self._elapsed = 0.0
            elif action == "return_to_standing":
                # Reverse the exact verified path from its current coordinate.
                # Acceptance does not change qpos, so interruption cannot snap.
                if self._state == self.STANDING_HOLD:
                    self._elapsed = 0.0
                elif self._state == self.POSE_HOLD:
                    if not self._speed_profile()["start_allowed"]:
                        raise MotionCommandError("blocked speed profile cannot start return motion")
                    self._state = self.MOVING_TO_STANDING
                    self._elapsed = 0.0
                elif self._state in {self.MOVING_TO_POSE, self.PAUSED_TO_POSE}:
                    self._elapsed = self.transition.duration_sec - self._elapsed
                    self._state = self.MOVING_TO_STANDING
                elif self._state in {self.MOVING_TO_STANDING, self.PAUSED_TO_STANDING}:
                    self._state = self.MOVING_TO_STANDING
                else:
                    raise MotionCommandError("current state cannot return to standing")
            elif action in {"hold", "pause"}:
                if self._state == self.MOVING_TO_POSE:
                    self._state = self.PAUSED_TO_POSE
                elif self._state == self.MOVING_TO_STANDING:
                    self._state = self.PAUSED_TO_STANDING
                elif self._state not in {self.STANDING_HOLD, self.POSE_HOLD}:
                    raise MotionCommandError("motion is already held")
            elif action == "resume":
                if self._state == self.PAUSED_TO_POSE:
                    self._state = self.MOVING_TO_POSE
                elif self._state == self.PAUSED_TO_STANDING:
                    self._state = self.MOVING_TO_STANDING
                else:
                    raise MotionCommandError("resume requires a paused transition")
            elif action == "reset":
                if self._state != self.STANDING_HOLD:
                    raise MotionCommandError(
                        "reset never moves or snaps joints; use hold/resume and the verified return path"
                    )
                self._elapsed = 0.0
            else:
                raise MotionCommandError(f"unknown simulation command: {action}")
            self._command_revision += 1
            self._last_command = action
            self._update_qpos()
            if action == "return_to_standing":
                self._qpos = before_qpos
            return self.status()

    def tick(self, dt: float) -> dict:
        dt = float(dt)
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError("simulation tick must be finite and non-negative")
        with self._lock:
            if self._state not in {self.MOVING_TO_POSE, self.MOVING_TO_STANDING}:
                return self.status()
            self._elapsed = min(
                self.transition.duration_sec,
                self._elapsed + dt * self._speed_multiplier,
            )
            if self._elapsed >= self.transition.duration_sec:
                self._state = (
                    self.POSE_HOLD
                    if self._state == self.MOVING_TO_POSE
                    else self.STANDING_HOLD
                )
                if self._state == self.STANDING_HOLD and self._last_command == "return_to_standing":
                    self._last_command = "reset_on_standing_arrival"
            self._update_qpos()
            return self.status()

    def qpos(self) -> np.ndarray:
        with self._lock:
            return self._qpos.copy()

    def status(self) -> dict:
        with self._lock:
            moving = self._moving_state()
            speed_profile = self._speed_profile()
            reviewed_contact_limits = {
                REVIEWED_CONTACT_BODY_PAIRS[geom_pair]: limit
                for geom_pair, limit in self.transition.reviewed_contact_limits_m.items()
            }
            if self._state == self.POSE_HOLD:
                progress = 1.0
                endpoint = "POSE"
            elif self._state == self.STANDING_HOLD:
                progress = 0.0
                endpoint = "STANDING"
            else:
                progress = min(1.0, max(0.0, self._elapsed / self.transition.duration_sec))
                endpoint = None
            return {
                "schema": "r1.violin.motion-dashboard.v3",
                "mode": "verified_transition",
                "simulation_only": True,
                "deployable": False,
                "hardware_connected": False,
                "looping": False,
                "static_only": False,
                "trajectory_available": True,
                "pose_schema": self.transition.pose_schema,
                "reviewed_self_contacts": sorted(reviewed_contact_limits),
                "endpoint_contacts": sorted(reviewed_contact_limits),
                "reviewed_contact_limits_m": reviewed_contact_limits,
                "state": self._state,
                "endpoint": endpoint,
                "progress": progress,
                "elapsed_sec": self._elapsed / self._speed_multiplier,
                "duration_sec": speed_profile["effective_duration_sec"],
                "base_duration_sec": self.transition.duration_sec,
                "speed_profile": speed_profile,
                "held": self._state in {
                    self.STANDING_HOLD,
                    self.POSE_HOLD,
                    self.PAUSED_TO_POSE,
                    self.PAUSED_TO_STANDING,
                },
                "paused": self._state in {self.PAUSED_TO_POSE, self.PAUSED_TO_STANDING},
                "moving": moving is not None and self._state == moving,
                "command_revision": self._command_revision,
                "last_command": self._last_command,
                "allowed": {
                    "to_pose": (
                        self._state == self.STANDING_HOLD
                        and speed_profile["start_allowed"]
                    ),
                    "to_standing": (
                        self._state == self.POSE_HOLD
                        and speed_profile["start_allowed"]
                    ),
                    "return_to_standing": self._state != self.STANDING_HOLD,
                    "hold": self._state in {self.MOVING_TO_POSE, self.MOVING_TO_STANDING},
                    "resume": self._state in {self.PAUSED_TO_POSE, self.PAUSED_TO_STANDING},
                    "reset": self._state == self.STANDING_HOLD,
                    "set_speed": self._state in {self.STANDING_HOLD, self.POSE_HOLD},
                },
                "trajectory_kind": "synthetic_deterministic_minimum_jerk",
                "path_kind": "bounded_two_segment_v7_with_reviewed_head_torso_interface",
            }


class ViolinDashboardController:
    """One authoritative controller for the v7 body path and both Revo2 hands."""

    def __init__(self, transition: StandingTransition) -> None:
        self.body = EndpointHoldController(transition)
        self.model = load_r1_with_revo2_hands()
        self.hands = DualHandMotionController(self.model)
        self._lock = threading.RLock()
        self._base_to_combined: list[tuple[int, int]] = []
        for jid in range(transition.model.njnt):
            name = mujoco.mj_id2name(transition.model, mujoco.mjtObj.mjOBJ_JOINT, jid)
            combined_jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if combined_jid < 0:
                raise ValueError(f"combined model is missing R1 joint: {name}")
            self._base_to_combined.append((
                int(transition.model.jnt_qposadr[jid]),
                int(self.model.jnt_qposadr[combined_jid]),
            ))

    def command(self, action: str) -> dict:
        self.body.command(action)
        return self.status()

    def set_speed_multiplier(self, multiplier: float) -> dict:
        self.body.set_speed_multiplier(multiplier)
        return self.status()

    def hand_command(self, side: str, action: str) -> dict:
        self.hands.command(side, action)
        return self.status()

    def set_hand_speed_multiplier(self, multiplier: float) -> dict:
        self.hands.set_speed_multiplier(multiplier)
        return self.status()

    def tick(self, dt: float) -> dict:
        with self._lock:
            self.body.tick(dt)
            self.hands.tick(dt)
            return self.status()

    def qpos(self) -> np.ndarray:
        with self._lock:
            data = mujoco.MjData(self.model)
            mujoco.mj_resetData(self.model, data)
            body_qpos = self.body.qpos()
            for base_address, combined_address in self._base_to_combined:
                data.qpos[combined_address] = body_qpos[base_address]
            self.hands.apply_to_qpos(data.qpos)
            return data.qpos.copy()

    def status(self) -> dict:
        status = self.body.status()
        status["schema"] = "r1.violin.motion-dashboard.v4"
        status["hands"] = self.hands.status()
        status["model_configuration"] = "R1 + official left/right BrainCo Revo2 URDF"
        return status


DashboardController = EndpointHoldController

UI_PATH = PACKAGE_ROOT / "web" / "index.html"


def _loopback_host(host: str) -> str:
    if host == "localhost":
        return host
    try:
        address = ipaddress.ip_address(host)
    except ValueError as exc:
        raise ValueError("dashboard host must be localhost or IPv4 loopback") from exc
    if address.version != 4 or not address.is_loopback:
        raise ValueError("dashboard host must be localhost or IPv4 loopback")
    return host


class MotionDashboardServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, controller: DashboardController, ui_path: Path):
        host, port = address
        super().__init__((_loopback_host(host), int(port)), MotionDashboardHandler)
        self.controller = controller
        self.ui_path = Path(ui_path).resolve()


class MotionDashboardHandler(BaseHTTPRequestHandler):
    server_version = "R1ViolinMotionDashboard/1.2"

    @property
    def dashboard_server(self) -> MotionDashboardServer:
        return cast(MotionDashboardServer, self.server)

    def log_message(self, format, *args):
        return

    def _send(self, status: int, body: bytes, content_type: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; script-src 'self' 'unsafe-inline'; "
            "style-src 'self' 'unsafe-inline'; connect-src 'self'; "
            "object-src 'none'; base-uri 'none'; frame-ancestors 'none'",
        )
        self.end_headers()
        self.wfile.write(body)

    def _json(self, status: int, payload: dict) -> None:
        self._send(status, json.dumps(payload).encode(), "application/json; charset=utf-8")

    def _request_path(self) -> str:
        parsed = urlparse(self.path)
        if not self.path.startswith("/") or self.path.startswith("//") or parsed.scheme or parsed.netloc:
            raise MotionCommandError("request must use local origin-form")
        return parsed.path

    def _expected_origin(self) -> str:
        hosts = self.headers.get_all("Host", [])
        if len(hosts) != 1:
            raise PermissionError("exactly one Host header is required")
        parsed = urlparse("//" + hosts[0])
        if parsed.hostname not in {"127.0.0.1", "localhost"}:
            raise PermissionError("Host must be loopback")
        port = parsed.port or 80
        if port != self.dashboard_server.server_port:
            raise PermissionError("Host port does not match dashboard")
        return f"http://{parsed.hostname}:{port}"

    def _body(self) -> dict:
        expected_origin = self._expected_origin()
        origins = self.headers.get_all("Origin", [])
        if len(origins) != 1 or origins[0] != expected_origin:
            raise PermissionError("same-origin request required")
        types = self.headers.get_all("Content-Type", [])
        if len(types) != 1 or types[0].split(";", 1)[0].strip().lower() != "application/json":
            raise TypeError("application/json is required")
        lengths = self.headers.get_all("Content-Length", [])
        if len(lengths) != 1:
            raise ValueError("exactly one Content-Length is required")
        length = int(lengths[0])
        if length < 0 or length > 4096:
            raise ValueError("invalid request length")
        body = json.loads(self.rfile.read(length).decode() if length else "{}")
        if not isinstance(body, dict):
            raise ValueError("JSON body must be an object")
        return body

    def do_GET(self) -> None:
        try:
            self._expected_origin()
            path = self._request_path()
            if path == "/":
                self._send(200, self.dashboard_server.ui_path.read_bytes(), "text/html; charset=utf-8")
            elif path == "/healthz":
                self._json(200, {"status": "ok", "simulation_only": True})
            elif path == "/api/status":
                self._json(200, self.dashboard_server.controller.status())
            else:
                self._json(404, {"error": "not_found"})
        except PermissionError as exc:
            self._json(403, {"error": "forbidden", "message": str(exc)})
        except (MotionCommandError, OSError, ValueError) as exc:
            self._json(409, {"error": "request_rejected", "message": str(exc)})

    def do_POST(self) -> None:
        try:
            path = self._request_path()
            body = self._body()
            if path == "/api/command":
                payload = self.dashboard_server.controller.command(str(body["command"]))
            elif path == "/api/speed":
                payload = self.dashboard_server.controller.set_speed_multiplier(float(body["multiplier"]))
            elif path == "/api/hands/command":
                controller = self.dashboard_server.controller
                if not hasattr(controller, "hand_command"):
                    raise MotionCommandError("dual-hand controller is not loaded")
                payload = controller.hand_command(str(body["side"]), str(body["command"]))
            elif path == "/api/hands/speed":
                controller = self.dashboard_server.controller
                if not hasattr(controller, "set_hand_speed_multiplier"):
                    raise MotionCommandError("dual-hand controller is not loaded")
                payload = controller.set_hand_speed_multiplier(float(body["multiplier"]))
            else:
                self._json(404, {"error": "not_found"})
                return
            self._json(200, payload)
        except PermissionError as exc:
            self._json(403, {"error": "forbidden", "message": str(exc)})
        except KeyError as exc:
            self._json(400, {"error": "invalid_request", "message": f"missing {exc.args[0]}"})
        except TypeError as exc:
            self._json(415, {"error": "unsupported_media_type", "message": str(exc)})
        except (json.JSONDecodeError, ValueError) as exc:
            status = 409 if isinstance(exc, MotionCommandError) else 400
            self._json(status, {"error": "command_rejected", "message": str(exc)})


def make_server(
    controller: DashboardController,
    host: str = "127.0.0.1",
    port: int = 8791,
    ui_path: Path = UI_PATH,
) -> MotionDashboardServer:
    return MotionDashboardServer((host, port), controller, ui_path)


def _key_callback(controller: DashboardController, keycode: int) -> None:
    key = chr(keycode).lower() if 0 <= keycode < 256 else ""
    try:
        if key == "p":
            controller.command("to_pose")
        elif key == "s":
            controller.command("to_standing")
        elif key == "r":
            controller.command("reset")
        elif key == " ":
            controller.command("resume" if controller.status()["paused"] else "hold")
    except MotionCommandError:
        pass


def _run_loop(
    controller: DashboardController,
    *,
    no_viewer: bool,
    duration_sec: float,
) -> bool:
    viewer_used = not no_viewer
    viewer = None
    data = None
    mujoco = None
    if viewer_used:
        import mujoco as mujoco_module
        import mujoco.viewer

        mujoco = mujoco_module
        data = mujoco.MjData(controller.model)
        viewer = mujoco.viewer.launch_passive(
            controller.model,
            data,
            key_callback=lambda key: _key_callback(controller, key),
        )
        viewer.cam.lookat[:] = [0.04, 0.0, -0.14]
        viewer.cam.distance = 1.50
        viewer.cam.azimuth = 180.0
        viewer.cam.elevation = 0.0
        viewer.cam.orthographic = 1

    started = last = time.monotonic()
    try:
        while viewer is None or viewer.is_running():
            now = time.monotonic()
            if duration_sec > 0.0 and now - started >= duration_sec:
                break
            controller.tick(min(0.1, max(0.0, now - last)))
            last = now
            if viewer is not None:
                with viewer.lock():
                    data.qpos[:] = controller.qpos()
                    data.qvel[:] = 0.0
                    mujoco.mj_forward(controller.model, data)
                viewer.sync()
            time.sleep(1.0 / 60.0)
    except KeyboardInterrupt:
        pass
    finally:
        if viewer is not None:
            viewer.close()
    return viewer_used


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8791)
    p.add_argument("--model", type=Path)
    p.add_argument("--pose", type=Path)
    p.add_argument("--samples-per-segment", type=int, default=301)
    p.add_argument("--no-viewer", action="store_true")
    p.add_argument("--duration", type=float, default=0.0, help="Seconds; zero runs until closed")
    p.add_argument("--open-browser", action="store_true")
    return p


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    if args.duration < 0.0:
        raise SystemExit("--duration must be non-negative")
    transition_kwargs = {}
    if args.model is not None:
        transition_kwargs["model_path"] = args.model
    if args.pose is not None:
        transition_kwargs["pose_path"] = args.pose
    transition = load_transition(**transition_kwargs)
    report = transition.validate(samples_per_segment=args.samples_per_segment)
    passed = (
        not report["unexpected_self_contacts"]
        and not report["joint_limit_violations"]
        and float(report["max_velocity_rad_s"]) <= MAX_VELOCITY_RAD_S + 1e-9
        and float(report["max_acceleration_rad_s2"]) <= MAX_ACCELERATION_RAD_S2 + 1e-9
        and float(report["max_jerk_rad_s3"]) <= MAX_JERK_RAD_S3 + 1e-9
    )
    if not passed:
        print("DASHBOARD BLOCKED — trajectory acceptance failed", flush=True)
        print(json.dumps(report, sort_keys=True), flush=True)
        return 1
    controller = ViolinDashboardController(transition)
    readiness = (
        "Acceptance: status=PASS; unexpected_self_contacts=0; "
        f"reviewed_self_contacts={len(cast(list, report['accepted_self_contacts']))}; "
        f"joint_limit_violations=0; duration={transition.duration_sec:.3f}s"
    )
    key_help = "MuJoCo keys: P to pose | S to standing | SPACE hold/resume | R reset"

    server = make_server(controller, args.host, args.port)
    server_thread = threading.Thread(target=server.serve_forever, name="violin-dashboard-http", daemon=True)
    server_thread.start()
    url = f"http://{args.host}:{server.server_port}/"
    print("R1 VIOLIN MOTION DASHBOARD READY — SIMULATION ONLY", flush=True)
    print(f"Dashboard: {url}", flush=True)
    print(readiness, flush=True)
    print("No looping. No DDS, SDK, or hardware command path is loaded.", flush=True)
    print(key_help, flush=True)
    if args.open_browser:
        webbrowser.open(url, new=1)

    viewer_used = False
    try:
        viewer_used = _run_loop(controller, no_viewer=args.no_viewer, duration_sec=args.duration)
    finally:
        server.shutdown()
        server.server_close()
        server_thread.join(timeout=2.0)
    # MuJoCo 3.10 / GLFW 2.10 can double-teardown under Python 3.13 on WSLg.
    # The viewer context and HTTP server are already closed at this point.
    if viewer_used and argv is None:
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
