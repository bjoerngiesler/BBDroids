# BoxDroid – design notes

## Motion concept

| Move | How | Notes |
|---|---|---|
| Tumble (one step ≈ 52.6 cm at 13 % edge radius) | Spin up the wheel whose axis is parallel to the tipping edge, then brake it | Main locomotion |
| Yaw in place | Spin up the currently vertical wheel, brake it | ≈ 1600 rpm for 45° on TPU (µ ≈ 0.9); angle ∝ rpm² |
| Arbitrary target point | Two tumbles with a yaw in between reach any point at 0 … 2 L distance | Only the final face orientation is quantized |
| Fine positioning | "Waddle" (fridge walking): rock onto one edge with a brake impulse, yaw about that edge, yaw back while flat | ≈ 7 cm per cycle, ≈ 5–6 s per cycle |
| Show effect | Balance on an edge or a corner (motors only) | Jump-up face → edge → corner via brake impulses, not yet simulated |

True continuous sliding is not possible with flywheels (they produce torques, not forces).

## Mechanics (current plan)

- Cube ≈ 55 cm edge, rounded edges/corners with radius ≈ 13 % of edge length (≈ 7 cm),
  estimated from trailer frames.
- Inner frame from 20×20 aluminium profiles, somewhat smaller than the shell.
- Flywheels mounted on the inner frame, outside of it (between frame and shell) so no
  space is wasted. Simulated: 3 × 3 kg, r = 16 cm, ring-like (I ≈ 0.073 kg m²).
- Battery/electronics block placed to balance the wheels so the COM sits in the center.
- Coupling frame ↔ shell: **torsionally stiff** (hard rubber bushings, ~70 Shore A).
  Soft buffers would oscillate on the same time scale as braking (100–180 ms) and eat energy.
  Impact damping instead via TPU edge covers on the rounded edges.
- Flywheel energy at ~2000 rpm ≈ 1.7 kJ per wheel: robust hubs, shell must contain parts on failure.

## Actuation

- **Motors:** BLDC with FOC controllers (moteus / ODrive class), CAN bus.
  Example: 63xx outrunner (~3 Nm peak) with 1:2 belt → ~6 Nm at the wheel, 3–4 s spin-up.
  Motors do spin-up and all fine control (balancing, landing correction, catching).
- **Brakes:** Magura hydraulic bicycle brakes acting on the flywheel rim (r ≈ 15 cm).
  - Required torque 100–150 Nm (→ ≈ 1000 N friction force, ≈ 1250 N clamp force at µ ≈ 0.4).
  - Must be clearly above M·g·(a/2 − r) ≈ 47 Nm, otherwise the cube does not lift during braking.
  - Regulated, not on/off: master cylinder driven by a strong servo or linear actuator,
    with an inline **pressure sensor** for closed-loop pressure control (first test:
    measure pressure → brake torque curve on one wheel).
  - Two opposing calipers per wheel cancel the radial bearing load (heat is not the issue:
    1.7 kJ per tumble warms a 3 kg steel rim by only 1–2 K).
- **Why not motor-only braking:** 100–150 Nm at ~2000 rpm is 15–30 kW peak per wheel.
  Gearing trades torque for speed but not power.
- **Why not a spring-applied brake / pawl:** not controllable enough; the end of a tumble
  needs regulation.

## Electronics (planned)

- ESP32 (has a CAN controller, "TWAI"), BNO085 IMU, external BLDC controllers via CAN.
- Use calibrated gyro rates directly in the balance loop, not only the fused orientation
  (latency). 0.2 s tipping time constant on a corner → ~1 kHz loop is comfortable.
- Remote control and safety behaviour via BBRemotes (see ../../BBRemotes repo / LibBB integration).

## Key physics

- Energy to tip over an edge: M·g·(√2 − 1)·(a/2 − r). Rounding the edges lowers it and also lowers
  the inertia about the pivot.
- Required angular momentum ≈ √(2 · I_pivot · E); wheel speed = L / I_wheel.
  Bigger, heavier rings at lower rpm reduce brake losses (loss ∝ L² / I_wheel).
- Friction at the tipping edge matters: with µ = 0.3 the cube slips at high wheel speeds.
