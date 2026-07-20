# AGENTS.md

## Scope

This is a simulation-only fixed-base MuJoCo project. Do not add DDS, Unitree SDK
publishers, `rt/lowcmd`, `rt/arm_sdk`, sockets to robot controllers, hardware
adapters, teleoperation, or auto-deployment.

## Non-negotiable invariants

1. No looping or automatic reversal.
2. A→B and B→A end in indefinite exact endpoint holds.
3. Reset is state-only, accepted only at exact standing, and never changes qpos.
4. Physical return semantics are represented only by the bounded B→A path.
5. Preserve uncontrolled/lower-body qpos exactly.
6. Keep the two-segment head-yaw collision detour; direct interpolation is
   prohibited unless a new model-level proof supersedes it.
7. Keep `simulation_only=true`, `deployable=false`, and
   `hardware_connected=false` in status output.
8. Keep the required label: “Synthetic deterministic joint-space
   transition—not captured human motion.”

## Development

```bash
python -m pip install -e '.[test]'
python -m unittest discover -s tests -v
r1-violin-verify --samples-per-segment 1001
```

Write a failing test first for controller or safety behavior. Validate model
contacts and limits densely after every trajectory/profile change. Do not call a
fixed-base preview physically safe or deployable.
