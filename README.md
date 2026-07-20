# R1 Violin Motion Dashboard

A self-contained, **simulation-only** MuJoCo dashboard for manually commanding
one reviewed Unitree R1 transition in either direction:

```text
Standing A → reviewed violin pose B → hold indefinitely
Reviewed violin pose B → standing A → hold indefinitely
```

Each command is one-shot. There is no automatic looping or reversal.

> **Synthetic deterministic joint-space transition—not captured human motion.**

## Safety boundary

This repository cannot command a robot. It contains no DDS client, Unitree SDK
publisher, `rt/lowcmd`, `rt/arm_sdk`, network control, teleoperation, or hardware
adapter. The dashboard reports `simulation_only=true`, `deployable=false`, and
`hardware_connected=false`.

MuJoCo uses a fixed base here. Collision and joint-limit checks do **not** prove
real-world balance, actuator feasibility, tracking accuracy, environment
clearance, violin/support clearance, or physical safety.

### Reset invariant

**Reset never moves or snaps joints.** It is clickable only at `STANDING_HOLD`
and acknowledges/reinitializes controller state while preserving the exact
standing configuration. From any other state, Reset is rejected. Physical
return in the simulation always uses the bounded **Pose → Standing** trajectory.
During movement, **Hold current** pauses the interpolated configuration.

Any future hardware integration must be a separate reviewed project. A physical
return must first hold measured joint positions, then construct a bounded
trajectory from the measured state with limits, telemetry, watchdogs, and an
independent stop path. Never map this dashboard's Reset command to a joint-target
snap.

## Motion profile

| Property | Verified value |
|---|---:|
| One-way duration | 21.905 s |
| Maximum velocity | 0.150 rad/s |
| Maximum acceleration observed | 0.0763 rad/s² |
| Maximum jerk observed | 0.1310 rad/s³ |
| Path segments | 2 |
| Automatic looping | Disabled / unavailable |

Direct simultaneous interpolation is intentionally not used: dense model
sampling found transient `head_yaw_link ↔ waist_yaw_link` contact. The accepted
route moves arms, waist, and head pitch while head yaw remains at standing,
then applies head yaw. B→A reverses the exact same route.

## Quick start

Requirements: Python 3.11+ and a desktop session capable of displaying MuJoCo.

```bash
git clone https://github.com/VuongMinhKhanh/r1-violin-motion-dashboard.git
cd r1-violin-motion-dashboard
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e '.[test]'
r1-violin-verify
r1-violin-dashboard --open-browser
```

Or use the bootstrap runner:

```bash
./scripts/run_dashboard.sh
```

The dashboard binds only to IPv4 loopback by default:

```text
http://127.0.0.1:8791/
```

For WSL, the browser may be opened manually at the same URL if Python's browser
launcher is unavailable.

## Dashboard controls

- **Standing → Pose**: run A→B once, then hold B.
- **Pose → Standing**: run B→A once, then hold A.
- **Hold current**: pause an active transition without resetting.
- **Resume**: continue the paused direction.
- **Reset state at standing**: motionless, idempotent acknowledgement available
  only at standing. The UI displays the accepted command revision.

MuJoCo keyboard fallbacks:

- `P`: standing to pose
- `S`: pose to standing
- `Space`: hold/resume
- `R`: reset state, accepted only at standing

## Verification

```bash
python -m unittest discover -s tests -v
r1-violin-verify --samples-per-segment 1001
python -m py_compile src/r1_violin_motion_dashboard/*.py tests/*.py
```

The verifier blocks dashboard startup if it finds modeled self-contact,
joint-limit violations, or derivative values above the configured profile.

## Architecture

```text
Browser (same-origin localhost HTTP)
  ↕ JSON status / explicit commands
EndpointHoldController
  ↕ one-shot state machine
Two-segment synchronized minimum-jerk transition
  ↕ qpos only
Fixed-base MuJoCo model + passive viewer
```

All mutation requests require a same-origin `Origin` header. The server refuses
non-loopback bind addresses.

## Repository layout

```text
src/r1_violin_motion_dashboard/
  motion.py                 trajectory generation and dense verifier
  dashboard.py              controller, local HTTP API, MuJoCo runtime
  web/index.html            app-like control dashboard
  assets/model/             relocatable MuJoCo XML and R1 meshes
  assets/poses/             reviewed simulation-only endpoint B
scripts/run_dashboard.sh    bootstrap, verify, and launch
 tests/                     controller, API, UI, and path acceptance tests
```

## Licensing

Dashboard and transition code are MIT licensed. Bundled Unitree R1 model meshes
retain their upstream BSD 3-Clause license. See `THIRD_PARTY_NOTICES.md` and
`src/r1_violin_motion_dashboard/assets/model/LICENSE`.
