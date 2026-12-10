# BoxDroid firmware (planned – not started)

Target: ESP32 (Arduino framework), integrated with LibBB like the other droids in this repo
(see `../../LibBB`, `../../DODroid`, `../../BB8Droid`). Follow their structure and conventions.

## Hardware I/O

| Function | Interface | Notes |
|---|---|---|
| IMU BNO085 | I²C or SPI (SH-2) | gyro rates + game rotation vector, ≥ 400 Hz |
| 3 × BLDC controller (moteus/ODrive class) | CAN (ESP32 TWAI) | torque mode, wheel speed/position feedback |
| 3 × brake actuator (servo or linear actuator on master cylinder) | PWM / driver | one per wheel (2 calipers can share a master cylinder) |
| 3 × brake pressure sensor | ADC | closed-loop pressure control |
| Remote | BBRemotes | incl. safe behaviour on link loss |

## Control structure

1. **Brake pressure loop** per wheel (fast, ≥ 500 Hz): pressure setpoint → actuator.
2. **Wheel loop** (in the BLDC controller): torque or speed setpoint.
3. **Motion state machine** (main loop ~1 kHz):
   `IDLE → SPINUP → COAST → BRAKE(profile) → TUMBLE(catch/correct with motor) → LANDED`
   plus `TWIST`, `WADDLE`, `JUMP_TO_EDGE`, `BALANCE_EDGE`, `JUMP_TO_CORNER`, `BALANCE_CORNER`.
4. **Wheel selection:** the wheel whose body axis is most parallel to the desired rotation
   axis (world z × direction); sign from the projection. See `sim/boxdroid_sim/controllers.py`.
5. **Corner/edge balance:** PD on tilt + wheel-momentum feedback (acts as the integrator).

## Safety

- Flywheels store ~1.7 kJ each: spin-down (motor + brake) on link loss, low battery, fault, or tilt
  outside expected range.
- Brake must engage safely on power loss (decide mechanically: normally-closed vs. hold).
- Watchdog on CAN and IMU data.
