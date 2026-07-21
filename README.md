# R1 Violin Motion Dashboard

A self-contained, **simulation-only** MuJoCo dashboard for manually commanding
one reviewed Unitree R1 transition in either direction:

```text
Standing A → reviewed violin pose B → hold indefinitely
Reviewed violin pose B → standing A → hold indefinitely
```

Each command is one-shot. There is no automatic looping or reversal.

Endpoint B is the exact 26-value `r1.violin.manual_tuned.v7` state captured from
MuJoCo's native joint tuner and accepted by the user. The lower body and waist
remain at standing; both arms, both wrist-roll joints, head pitch, and head yaw
follow the reviewed v7 values. The simulation additionally attaches the official,
side-specific left and right BrainCo Revo2 URDF models. This does not add wrist
pitch/yaw, bow/violin contact, grip-force evidence, or hardware approval.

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
return in the simulation always uses the bounded reverse trajectory. The
authority-reducing **Return to Standing** command may interrupt A→B: it reverses
the same path from the exact current path coordinate without changing qpos on
acceptance, reaches standing, and only then records the reset acknowledgement.
During movement, **Hold current** pauses the interpolated configuration.

Any future hardware integration must be a separate reviewed project. A physical
return must first hold measured joint positions, then construct a bounded
trajectory from the measured state with limits, telemetry, watchdogs, and an
independent stop path. Never map this dashboard's Reset command to a joint-target
snap.

## Motion profile

| Property | Baseline verified value |
|---|---:|
| One-way duration at 1.00× | 27.392 s |
| Maximum velocity at 1.00× | 0.150 rad/s |
| Maximum acceleration observed at 1.00× | 0.0401 rad/s² |
| Maximum jerk observed at 1.00× | 0.0361 rad/s³ |
| Path segments | 2 |
| Automatic looping | Disabled / unavailable |

### Simulation speed bar

The dashboard exposes a `0.50×`–`1.50×` transition-speed bar. It changes
trajectory timing only; it does not alter either endpoint or the two-segment
joint-space path.

| Selected range | Dashboard zone | Start behavior |
|---|---|---|
| `0.50×`–`1.00×` | Green · Verified simulation | Enabled at an endpoint hold |
| above `1.00×` through `1.25×` | Amber · Caution | Enabled, simulation-only |
| above `1.25×` through `1.50×` | Red · Danger | Both direction starts blocked |

At `1.25×`, the projected one-way duration is `21.913 s`; displayed analytical
maxima are `0.1875 rad/s`, `0.0625 rad/s²`, and `0.0704 rad/s³`. Faster profiles
are not real-robot approvals. Fixed-base MuJoCo cannot certify balance, actuator
tracking, payload behavior, or physical safety.

Speed can be changed only at `STANDING_HOLD` or `POSE_HOLD`. It is locked during
movement and while paused, so one transition cannot change timing halfway
through. The red zone remains selectable for clear threshold visualization, but
the server—not only the browser—rejects motion-start commands there.

### Revo2 Hands tab

The separate **Revo2 hands** tab commands left, right, or both hands between
neutral and a draft saved pose:

- left: `LEFT_VIOLIN_HOLD`;
- right: `RIGHT_BOW_POWER_GRIP`;
- six normalized independent channels per side: `thumb_aux`, `thumb_flex`,
  `index_flex`, `middle_flex`, `ring_flex`, and `pinky_flex`;
- five distal joints per side derived from the official URDF mimic ratios and
  clamped to the URDF joint limits;
- synchronized quintic minimum-jerk transitions with one-shot endpoint holds;
- hand speed from `0.50×` through `1.50×`, changeable only while both hands are
  held (including a paused transition). A paused speed change preserves the
  current pose exactly and re-times the remaining path.

The `1.50×` request is time-stretched as needed to keep the largest modeled hand
joint below the simulation cap of `0.60 rad/s`; speed selection never overrides
that bound. The supplied photographs seed qualitative visual presets, not exact
motor measurements. MuJoCo cannot validate grip force, instrument retention,
thermal limits, skin compliance, or emergency release under load.

Direct simultaneous interpolation is intentionally not used. The accepted route
moves the reviewed arms and head pitch while head yaw remains at standing, then
applies head yaw. B→A reverses the exact same route. Dense 1,001-sample checking
accepts only the reviewed `head_yaw_link ↔ waist_yaw_link` convex-mesh interface
overlap, measured at 2.958 mm against a hard 3.2 mm ceiling. This pair is the
head shell meeting the torso shell across the intervening head-pitch assembly;
all other contacts, excess penetration, joint-limit violations, or derivative
limit failures block startup. It is a simulation-model review exception—not a
real-robot collision or safety approval.

## One-click desktop app (Windows + WSL)

This is a local desktop deployment because the native MuJoCo viewer cannot run
as a hosted GitHub Pages application. Requirements are Windows 10/11, WSL with
WSLg, and Python 3.11+ inside the selected WSL distribution.

After cloning the repository, open it in Windows Explorer and double-click:

```text
Install R1 Violin Dashboard App.cmd
```

That one-time installer creates:

```text
Desktop\R1 Violin Dashboard.lnk
```

From then on, click **R1 Violin Dashboard** on the Windows Desktop. The app:

1. resolves the correct WSL distribution and repository path;
2. creates `.venv` and installs dependencies only on first launch or after
   `pyproject.toml` changes;
3. runs the simulation safety/trajectory verifier;
4. launches the native MuJoCo viewer and local dashboard in a hidden WSL
   process;
5. waits for readiness and opens `http://127.0.0.1:8791/` automatically.

You can also skip shortcut installation and directly double-click:

```text
Launch R1 Violin Dashboard.cmd
```

The first launch can take several minutes while Python packages install.
Subsequent launches reuse the environment. Close the MuJoCo viewer to stop the
app. Startup logs are stored at:

```text
%LOCALAPPDATA%\R1ViolinDashboard\app.log
%LOCALAPPDATA%\R1ViolinDashboard\app-error.log
```

The app remains loopback-only and simulation-only; one-click deployment does
not add a robot SDK, DDS publisher, hardware adapter, or remote bind address.

## Manual CLI quick start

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

## MuJoCo-native joint tuner — no dashboard

To edit joint values directly in MuJoCo's own UI, run:

```bash
r1-violin-joint-tuner
```

The native viewer starts at the reviewed violin pose. Open or scroll the
right-side **Control** panel and adjust the numbered `J00`, `J01`, … sliders.
Every slider value is a joint position in radians, and its range comes directly
from that joint's modeled limits. The displayed number is stable for this model
and is included in the actuator label next to the semantic joint name.

Start from the stock standing configuration instead with:

```bash
r1-violin-joint-tuner --initial standing
```

This tuner does not start an HTTP server or browser dashboard. It applies the
native slider values directly to simulation `qpos`, with zero velocity and no
physics stepping, DDS, SDK network, LowCmd, or hardware output. Adjustments are
manual and temporary; closing the viewer does not overwrite the reviewed pose
artifact.

## Dashboard controls

- **Transition speed**: choose `0.50×`–`1.50×` while holding an endpoint. Green
  is the verified baseline or slower, amber is faster simulation-only motion,
  and red blocks both transition starts.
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

The verifier blocks dashboard startup if the `1.00×` baseline path has any
unexpected modeled contact, exceeds the reviewed 3.2 mm head/torso interface
limit, violates a joint limit, or exceeds the configured derivative profile. The
speed bar reports analytically scaled derivative maxima for the selected timing
profile, and the controller hard-blocks starts above `1.25×`.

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
scripts/launch_app.sh       idempotent one-click app bootstrap
scripts/windows/            Windows launcher and shortcut installer
*.cmd                       direct launch and one-time app installer
 tests/                     controller, API, UI, and path acceptance tests
```

## Licensing

Dashboard and transition code are MIT licensed. Bundled Unitree R1 model meshes
retain their upstream BSD 3-Clause license. See `THIRD_PARTY_NOTICES.md` and
`src/r1_violin_motion_dashboard/assets/model/LICENSE`.
