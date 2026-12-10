# CLAUDE.md – BoxDroid

Context for Claude Code working in `Arduino/BoxDroid` of the BBDroids repo.

## What this is

A ≈ 55 cm cube droid with rounded edges (radius ≈ 13 % of edge length) that moves by tumbling
over its edges, driven by three orthogonal flywheels (BLDC spin-up, regulated hydraulic brakes).
Read `docs/design-notes.md` and `docs/simulation-results.md` first – they contain the decisions
made so far and the reasoning behind them.

## Decisions (don't revisit without being asked)

- Flywheels + brakes (Cubli principle), not an internal linear mass actuator.
- Brakes: Magura hydraulic bicycle brakes on the flywheel rim, **regulated** via pressure control.
  Not spring-applied on/off, not a pawl, not motor-only braking (power would be 15–30 kW).
- Motors: BLDC with external FOC controllers over CAN.
- Electronics: ESP32 + BNO085 + external controllers, no custom PCB.
- Frame: 2020 aluminium profiles; stiff coupling to the shell, damping in TPU edge covers.

## Repo conventions

- Other droids (`../BB8Droid`, `../DODroid`) and the shared library `../LibBB` exist.
  Look at them before writing firmware and follow their structure, naming and LibBB usage.
- **Do not modify** `../DODroid` (works well) or other droids unless explicitly asked.
- Remote control goes through BBRemotes (separate repo `bjoerngiesler/BBRemotes`).

## Simulation

- Python + MuJoCo in `sim/`. `python sim/scripts/run.py <scenario>`; see `sim/README.md`.
- Keep physical parameters in `sim/boxdroid_sim/model.py` and actuator limits in
  `controllers.py` (`T_MOTOR`, `T_BRAKE`) – single source of truth.
- When adding a scenario, add it to `scripts/run.py` and record results in `docs/simulation-results.md`.

## Open tasks (suggested order)

1. Simulate jump-up face → edge → corner (two brake impulses, then hand over to `CornerBalancer`).
2. Motor-assisted landing: during the fall, decelerate the body with the motor (softer landing,
   wheel pre-spun for the next tumble).
3. Brake model with pressure dynamics (first-order lag + dead time) and randomized friction/brake
   gain; check robustness of tumble + correction.
4. Optional: BB8-style HTML5/JS visualisation or a digital-twin bridge (SimBridge / BBRemotes),
   consistent with `../BB8Droid/sim`.
5. Firmware skeleton per `firmware/README.md` once the hardware design is fixed.
