# BB-8: control concept

This page explains how BB-8's controllers work together, which measurements go through which parameters, and how
the dome's motion adds up. The parameter names are the ones Monaco Deck and the console show (groups `drive`,
`roll`, `dome`, `fa`); the console is in [console.md](console.md). The simulator's findings behind most of the
defaults are in [sim/README.md](../sim/README.md).

## BB-8 is a pendulum in a ball

Inside the ball, a pendulum hangs from the drive axle, with its weight below the ball's centre. The drive motor turns
the ball around the axle; to do that, it pushes against the pendulum. When BB-8 speeds up, the pendulum swings forward;
when it brakes, it swings back. Like D-O, BB-8 is **not** an inverted pendulum: the pendulum hangs, it doesn't
balance on top. The balance controller keeps the swing small, so BB-8 doesn't rock after every start and stop.

Sideways, a servo tilts the pendulum against the axle. Its weight then sits off-centre, and the ball rolls to that
side until the weight is below the centre again: BB-8 leans. A leaning ball rolls in a curve, which is how BB-8 turns.

The dome sits on top of the ball, held by magnets. The dome mast is fixed to the frame inside, which tilts with the
pendulum (pitch) and with the axle (roll). Two servos tilt the dome against that frame through 2:1 Bowden cables.

All of it runs in `BB8::step()` at about 100 Hz.

## Drive: speed setpoint, balance, motor

![BB-8 drive cascade](images/control-drive.svg)

```
 stick "vel" (−1..1, drive_deadband)            position PID (POS / AUTO_POS)
        |  × drive_speed_max                           |  goal: position at the switch
        v                                              v  input: drive encoder position
  speed ramp: drive_accel_max, drive_decel_max         |
        |                                              |
        +------------------ v_sp ----------------------+
        |
        v
  balance PID:  speed goal = v_sp + PID(goal − pendulum pitch)
        |       goal = fa_dome_pitch_wt · measured dome pitch (remote share)
        v
  drive speed PID (input: encoder speed) --> motor PWM
```

### Level 0: drive speed

One PID controller turns the speed goal into the motor's PWM (−255 to 255); its input is the drive encoder's
speed. Parameters: `drive_speed_kp`, `drive_speed_ki`, `drive_speed_kd`. The integral part is limited to
`drive_speed_imax` PWM. Too much ki against kp makes the droid rock; ki / kp of 4 is fine (D-O's rocking came from
13).

### Level 1: speed setpoint and balance

The stick gives a speed (`drive_speed_max` at full stick, `drive_deadband` around the centre). A ramp limits how fast
the setpoint changes: `drive_accel_max` while speeding up, `drive_decel_max` while braking. The ramp's slope is the
commanded acceleration a_cmd, which the dome uses (below).

**Balance:** a PID controller compares the pendulum's pitch from the IMU with its goal. Its output is a speed: the
ramped setpoint v_sp enters as a control offset, and the PID adds a correction that moves the ball under the
pendulum. Its P term already acts as a damper on the swing. Parameters: `bal_kp`, `bal_ki`, `bal_kd`.

- `bal_kp`: more gives less swing, but BB-8 reaches less of its setpoint, because the controller holds the pendulum
  back against its natural lean. In the simulator: kp 12 reaches 94 % of the setpoint with 18° swing, kp 25 reaches
  82 % with 10°, kp 52 reaches 66 % with 3°.
- `bal_ki`: leave it at 0; it fights the natural lean while driving.

The balance goal is not 0: when the dome is tilted forward with the remote, its weight sits forward, and the
pendulum has to hang a little back to keep the combined centre of mass in place. `fa_dome_pitch_wt` (−0.46 pendulum
degrees per dome degree) does that from the measured dome pitch. With `dome_comp_remote` on, only the remote's share
counts: the automatic share from speed and acceleration (below) is subtracted first, so the compensation doesn't
fight the drive.

### Level 2: position

At rest, BB-8 shouldn't roll away. With `auto_pos_control` on, after 0.5 s with the stick centred and the speed below
`auto_pos_maxspeed` (or `auto_pos_max_wait` seconds later at the latest), BB-8 switches to auto position. A position
PID controller takes the drive encoder's position as its input and the position at the switch as its goal, and
writes the balance controller's control offset instead of the ramp. Parameters: `auto_pos_kp`, `auto_pos_ki`,
`auto_pos_kd`. Position mode (the secondary drive button) works the same way with `pos_kp`, `pos_ki`, `pos_kd`, and
its goal is the start position plus the stick × 1 m.

## Roll: pendulum tilt by position servo

![BB-8 roll loop](images/control-roll.svg)

```
 stick "turn" (−1..1)
        |  × −roll_angle_max                   = roll goal g (degrees of lean)
        v
  input shaper (roll_shaper, roll_shaper_t; off by default)
        v
  tilt = roll_kff · g                          feedforward
       + roll_kp · e + roll_ki · ∫e            e = g − IMU roll
       − roll_kd · gyro roll rate              damping, scaled by roll_kd_speed / |v| above roll_kd_speed
       + fa_dome_roll_wt · measured dome roll  dome compensation
        v
  body roll servo: 180 + tilt (limited to ±body_roll_range)
```

The gains are in pendulum degrees. `roll_kd` acts on the gyro's roll rate, not on the error's derivative, so a stick
step gives no derivative kick. The integral is limited to `roll_imax` and bleeds off (`roll_ibleed_tau`) while the
goal returns towards 0, for `roll_return_win` seconds. With `roll_direct` the controller is bypassed: servo = 180 + g +
dome compensation.

**Turning at speed:** BB-8 turns because it leans, and the turn pushes the pendulum outwards (centrifugal force, plus
the spinning ball's gyroscopic torque). The faster BB-8 goes, the more pendulum tilt it takes to hold the same lean.
Above about 1.3 m/s the pendulum reaches `body_roll_range` and BB-8 leans less: the turn radius grows. In the
simulator, half turn stick gives 10° of lean up to about 0.9 m/s and 5° at 1.7 m/s.

## Dome: what adds up to its pitch and roll

The firmware never measures the dome against the ground, and the IMU never enters the dome goals: a dome that
followed the IMU would pull the IMU with its weight and oscillate. Each servo goal is 180 plus a sum of feedforward
terms, in servo degrees. The 2:1 Bowden halves them on the way to the dome, and the frame adds its own tilt.

### Pitch

![Dome pitch](images/control-dome-pitch.svg)

```
servo goal = 180 + remote headP                       (slewed by dome_remote_rate)
                 + fa_speed_to_dome · v_sp            servo degrees per mm/s
                 + fa_accel_to_dome · 2 · a_cmd       dome degrees per m/s², a_cmd low-passed with dome_accel_tau
                 + fa_dome_sp_accel · (v_sp − v)      servo degrees per mm/s
           limited to 180 ± 2 · dome_pitch_range
dome (relative to the frame) = (servo − 180) / 2
dome over the ground         = dome (relative to the frame) + pendulum pitch
```

When BB-8 speeds up, the pendulum swings forward and carries the dome back with it. `fa_accel_to_dome` and
`fa_speed_to_dome` move the dome forward to cancel that.

### Roll

![Dome roll](images/control-dome-roll.svg)

```
servo goal = 180 + remote headR                       (slewed by dome_remote_rate)
                 + fa_roll_to_dome · g                servo degrees per degree of roll goal (raw, not shaped)
           limited to 180 ± 2 · dome_roll_range
dome (relative to the frame) = (servo − 180) / 2
dome over the ground         = dome (relative to the frame) + body lean
```

The roll goal term doesn't depend on speed. In a fast turn the body leans less, so the dome does too.

### What each term contributes (defaults)

| Axis | Term | Parameter (default) | At the dome | Example |
|---|---|---|---|---|
| Pitch | Remote headP | ±180 servo° at full stick, `dome_remote_rate` 60 | limited to ±45°, ≤ 60°/s | full stick: 45°, reached in 0.75 s |
| Pitch | Speed setpoint | `fa_speed_to_dome` 0.01 servo° per mm/s | 0.5° per 100 mm/s | 1 m/s: 5°; 2 m/s: 10° |
| Pitch | Commanded acceleration | `fa_accel_to_dome` 15 dome° per m/s², `dome_accel_tau` 0.5 s | 15° per m/s², lags 0.5 s | ramp 1.2 m/s²: 18° after about 1.5 s |
| Pitch | Speed error | `fa_dome_sp_accel` 0 | off | – |
| Pitch | Limits | `dome_pitch_range` 45, degrees at the dome | ±45° | servo 90–270 |
| Pitch → balance | Weight compensation | `fa_dome_pitch_wt` −0.46 | pendulum ° per dome ° | head 20° forward (remote): balance goal −9.2° |
| Roll | Remote headR | as pitch, `dome_remote_rate` 60 | limited to ±20° | – |
| Roll | Roll goal | `fa_roll_to_dome` −0.5 servo° per goal° | −0.25° per goal° | full turn stick (goal ±20°): ∓5° |
| Roll | Limits | `dome_roll_range` 20, degrees at the dome | ±20° | servo 140–220 |
| Roll → roll loop | Weight compensation | `fa_dome_roll_wt` −0.32 | pendulum ° per dome ° | dome 10° to the side: pendulum −3.2° |

The remote's head commands follow the stick only while `headAnneal` is held; 0.3 s after release they return to 0
within 0.5 s. Dome heading: 180 + headH × 180, limited to ±`dome_hdg_range`, no feedforward.

The dome is held by magnets. A full head stick swing (forward and back, 3 s each) is the biggest load on them in the
simulator: about 105 % of their estimated hold at standstill, 123 % at full speed. Lower `dome_remote_rate` or
`dome_pitch_range` if the dome comes off.

## Modes and when the controllers reset

- **OFF:** motor at 0, the roll loop still runs.
- The primary drive button switches to **VEL** (or **AUTO_POS** with `auto_pos_control`); stick idle → **AUTO_POS**
  as above; any stick → **VEL**; the secondary button → **POS**.
- **Every mode switch** resets the drive speed, balance and both position controllers; the balance offset, goal,
  ramp and a_cmd go to 0; position goals become the present position.
- **E-stop:** the drive motor is braked (not set to 0, which would let the ball roll), the roll and dome servos hold
  their last position, no controller runs, and the drive stays off after the reset (`bb8 estop reset`).
- **Lost link (0.5 s):** drive off, roll goal 0 (the pendulum comes back upright), sticks must be centred once before
  they act again.

## Tuning and autotune

| Loop | Parameters (default) | Shapes what |
|---|---|---|
| Drive speed | `drive_speed_kp` 0.05, `drive_speed_ki` 0.2, `drive_speed_imax` 255 | how well the motor follows the speed goal |
| Balance | `bal_kp` 25, `bal_ki` 0, `bal_kd` 0.2 | pendulum swing vs. reached speed |
| Ramp | `drive_accel_max` 1200, `drive_decel_max` 3000 | start and stop swing, dome load |
| Roll | `roll_kp` 0.5, `roll_ki` 0.4, `roll_kd` 0.4, `roll_kff` 0.5, `roll_kd_speed` 1000 | turn-in speed, side rocking, stability in fast turns |
| Roll shaper | `roll_shaper` 0, `roll_shaper_t` 2.3 s | cancels the sideways rocking; needs its period |
| Position | `auto_pos_kp` 3, `auto_pos_ki` 0.5; `pos_kp` 1.2, `pos_ki` 0.2 | stop distance, hold on slopes |

`bb8 autotune drive|balance|roll` tunes the drive speed, balance and roll controllers on the droid
([console.md](console.md)). The simulator has the same autotune, plus experiments that aren't in the firmware yet:
lean feedforward with an S-curve ramp (as on D-O), dome lean into the motion, and a dome shear limiter.

Sources: [BB8Droid.cpp](../src/BB8Droid.cpp) (`step`, `stepDriveMotor`, `stepRollMotor`, `stepDome`,
`domePitchAngle`, `domeRollAngle`, `stepRemoteInput`, `switchDrive`), [BB8Controllers.cpp](../src/BB8Controllers.cpp),
[BB8Config.h](../include/BB8Config.h). The yaw motor is wired but not used yet.
