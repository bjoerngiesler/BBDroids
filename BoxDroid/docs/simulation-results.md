# Simulation results (MuJoCo)

Model: 55 cm cube, 24 kg total (shell 12 kg, 3 flywheels × 3 kg, r = 16 cm, battery 3 kg),
floor friction µ = 0.9 unless stated. Reproduce with `sim/scripts/run.py`.

## Minimum wheel speed for one tumble vs. edge radius (near-instant brake, 600 Nm)

| Edge radius | Min. rpm | Wheel energy (≈ brake heat) | Peak landing force | Flat footprint |
|---|---|---|---|---|
| 0 (sharp) | ≈ 2300 | 100 % | ≈ 3.5 kN | 100 % |
| 5 % | ≈ 2100 | ≈ 83 % | ≈ 3.3 kN | 81 % |
| 10 % | ≈ 1900 | ≈ 68 % | ≈ 3.0 kN | 64 % |
| 13 % | ≈ 1780 | ≈ 60 % | ≈ 2.9 kN | 55 % |

Landing forces depend strongly on contact stiffness – indicative only.
Larger radius: less energy, but ~(1 − 2r/a) less tipping resistance against pushes/slopes.

## Brake torque (13 % radius)

| Brake torque | Min. rpm | Brake duration |
|---|---|---|
| 600 Nm | 1780 | ≈ 30 ms |
| 300 Nm | 1860 | ≈ 50 ms |
| 150 Nm | 2070 | ≈ 105 ms |
| 100 Nm | 2350 | ≈ 180 ms |
| 60 Nm | does not tip | – |

## Friction

- Yaw in place: µ = 0.3 → 45° at ≈ 900 rpm; µ = 0.9 → 45° at ≈ 1600 rpm.
  MuJoCo puts few contact points at the footprint rim, so yaw friction is if anything overestimated.
- Tumbling at µ = 0.3: works close to the threshold (2100 rpm), slips at 2800 rpm.

## Corner balancing

PD on tilt (KP = 300, KD = 60) + wheel-momentum feedback (KH = −3), motors limited to 6 Nm.
Holds within ~1° undisturbed, survives pushes ≥ 6 Ns. Without the wheel-momentum term the wheels
run away (13 800 rpm after 30 s); with it they stay below ~400 rpm.
Gravity stiffness on the corner ≈ 82 Nm/rad, tipping time constant ≈ 0.2 s.

## Waddle gait

Tilt wheel 1100 rpm, yaw wheel 1100 rpm, Z brake 0.1 s after X brake, max tilt ≈ 10°.
≈ 7 cm forward per cycle, heading held by IMU feedback on the flat yaw-back step,
slight sideways drift (≈ −2.4 cm/cycle) to be compensated by alternating sides.

## Not yet simulated

- Jump-up face → edge → corner.
- Elastic frame–shell coupling, brake pressure dynamics, sensor noise/latency.
- Motor catching during the fall (soft landing + pre-spinning the wheel for the next tumble).
