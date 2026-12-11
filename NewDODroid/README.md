# NewDODroid: Arduino Software for D-O

This is the firmware for a self-balancing D-O, the droid from the Lucasfilm Star Wars movie *The Rise of Skywalker*. It replaces the older [DODroid](../DODroid) firmware.

D-O stands on one wheel and balances like an inverted pendulum. The firmware keeps the body upright with a cascade of PID controllers. It drives with remote input or holds its position by itself, and it animates the neck, head and aerials from the droid's motion. You control it with [BBRemotes](https://github.com/bjoerngiesler/BBRemotes) remotes, which pair with it and can change its parameters live, as can Monaco Deck.

This software was written in 2023 and later by Björn Giesler <bjoern@giesler.de>. It is licensed under the Apache 2.0 license.

## Hardware

| Part | Purpose | Connection |
|------|---------|------------|
| Arduino MKR WiFi 1010 | Main controller | |
| ISM330DHCX IMU | Pitch, roll, heading and rates for balancing | I2C `0x6a` |
| INA219 | Battery voltage and current | I2C `0x40` |
| 2 encoder DC motors with H-bridge drivers | Drive, left and right | PWM pins 18/19 (left), 2/3 (right); encoders on 16/17 and 6/7 |
| 4 Dynamixel servos (via DynamixelShield) | ID 1 neck, 2 head pitch, 3 head heading, 4 head roll | Serial on pins 13/14, RTS on A6 |
| Head board | Aerial servos, eyes and the control strip | I2C `0x17` |
| DFPlayer Mini with SD card | Sounds | Serial on pins 8/9, 9600 bps |
| XBee | Radio link to the remotes (Monaco protocol over XBee) | Serial on pins 0/1 |
| 3 NeoPixels | Status LEDs | Pin 4 |
| 4S LiPo | Power, 13 to 16 V | |

Only the neck servo is required. The head servos and the head board are optional. Without them the droid runs in degraded mode, and the head animation and eyes stay off.

The pins, servo IDs, wheel geometry and voltage limits are in [include/DOConfig.h](include/DOConfig.h).

## Building and flashing

The project uses PlatformIO and builds for the MKR WiFi 1010:

```sh
pio run -t upload
```

Before the first build:
- **Pairing password:** put it on the first line of `bbr_password.txt` next to `platformio.ini`. The remotes and Monaco Deck pair with the same password. The build stops without this file. Git ignores it; keep it out of version control.
- **Builder ID:** `pre_build_script.py` generates [include/BuilderID.h](include/BuilderID.h) from your user name on each build.

Flashing erases the MKR's flash, and with it the pairing and the saved parameters. Pair the remotes again after a firmware update, and save your parameters again if you changed them. The parameters' defaults are in [include/DOConfig.h](include/DOConfig.h).

The `wifitest` and `wifitest_fast` environments build a WiFi round-trip test instead of the droid firmware. See [src/wifitest/wifitest.cpp](src/wifitest/wifitest.cpp).

### SD card

The DFPlayer expects numbered folders:

| Folder | Content |
|--------|---------|
| `01` | System sounds, the files from [resources/mp3](resources/mp3) (`001Sound system ready.mp3` and so on) |
| `02` | Greeting sounds |
| `03` | Happy sounds |
| `04` | Sad sounds |

Folders 02 to 04 play in order, one file per button press. The system sound list is in [resources/systemsoundlist.txt](resources/systemsoundlist.txt); [resources/generatesystemsounds.py](resources/generatesystemsounds.py) regenerates the header from it.

## Startup and self-test

At power-on the droid runs a self-test and announces each step:
1. **Power:** checks the battery monitor and the voltage. If the voltage is below 13 V or above 16 V, the droid doesn't start. Below 1 V it assumes it's on USB power only and starts without the drive (blue status LED).
2. **Servos:** homes the neck servo, then the head servos that are present.
3. **Aerials:** looks for the head board.
4. **IMU:** the droid must be upright, within 5° in pitch and roll. Then the IMU calibrates, and the pitch at rest becomes the balancing setpoint. **Hold the droid still and upright while it says "Calibrating".**
5. **Motors:** drives each motor briefly and checks that the motor and encoder are connected and turn the right way. Stand clear.

If a required step fails, the status LED turns red and the drive stays off. The console's `selftest` command runs the test again.

While running, the droid switches everything off if the battery drops below 13 V, except the neck servo so the head doesn't fall. It then repeats "Voltage too low" until it's powered off.

## Drive modes

| Mode | Drive LED | What it does |
|------|-----------|--------------|
| Off | off | Motors off. Balancing is off; the droid must be held or resting. |
| Velocity | green | Balances and drives at the speed and turn rate from the stick. |
| Auto position | blue | Balances and holds its position when there's no drive input. |
| Position | yellow | Balances and holds the position where the mode was switched on. |

The head's control strip shows the mode as well.

### State machine

```mermaid
stateDiagram-v2
    [*] --> Off
    Off --> Velocity: primary stick button
    Velocity --> Off: primary stick button
    Velocity --> AutoPosition: no stick input for 0.5 s (Position.auto_control on)
    AutoPosition --> Velocity: stick moved
    AutoPosition --> Off: primary stick button
    Off --> Position: secondary stick button
    Velocity --> Position: secondary stick button
    AutoPosition --> Position: secondary stick button
    Position --> Off: secondary stick button
    Position --> Off: primary stick button
    Velocity --> Off: no packets from primary remote for 0.5 s
    AutoPosition --> Off: no packets from primary remote for 0.5 s
    Position --> Off: no packets from primary remote for 0.5 s
```

Details:
- **Auto position** is only entered from velocity mode, and only if the parameter `Position.auto_control` is on (the default). "No stick input" means both stick axes are at zero.
- On entering auto position, the droid takes its present position as the goal. The auto position controller then drives it back there if it's pushed or rolls away.
- Any stick movement switches back to velocity mode at once, so driving feels the same as in plain velocity mode.
- **Each mode switch resets all controllers.** The wheel speed goals go to zero, the balance goal goes back to the pitch at rest, and the position controllers take the present position as their goal.
- **Position mode** holds the position where it was switched on. It has no way to set a goal on purpose: a stick is no good for that, and moving to a goal properly would need a trajectory controller or sensors on the droid. D-O isn't an autonomous robot (yet).
- The console's `drive off|vel|pos` command switches modes directly. Auto position is reached only through velocity mode.

### Control structure

The control loop runs at 100 Hz and alternates between drive and head, so each runs at 50 Hz.

```
 stick (vel, turn)                         position PID (auto or manual)
        |                                       |  goal: position when switched on
        v                                       v  input: mean wheel position
  goal velocity / rotation  <-------------------+
        |
        v
  acceleration ramp (Drive.accel), limited to Drive.max_speed
        |
        +---- minus balance PID output (input: IMU pitch, goal: pitch at rest)
        v
  left / right wheel speed goals
        |
        v
  wheel speed PIDs (input: encoder speed) --> motor PWM
```

## Remote controls

These are the default mixes. They can be changed from a remote or from Monaco Deck, and the changes are saved on the droid.

**Primary remote:**

| Remote control | Droid input | Effect |
|----------------|-------------|--------|
| Stick horizontal | `turn` | Turn rate |
| Stick vertical | `vel` | Speed |
| Remote roll | `headP` | Head pitch (while button 3 is held) |
| Remote pitch | `headR` | Head roll (while button 3 is held) |
| Remote heading | `headH` | Head heading (while button 3 is held) |
| Potentiometer 1 | `vol` | Sound volume |
| Button 1 | `playGreet` | Next greeting sound (folder 02) |
| Button 2 | `playHappy` | Next happy sound (folder 03) |
| Button 3 | `headAnneal` | Head follows the remote's orientation while held, then returns to center |
| Button 4 | `playSad` | Next sad sound (folder 04) |
| Stick button | `drvVel` | Drive off / velocity mode |

**Secondary remote:**

| Remote control | Droid input | Effect |
|----------------|-------------|--------|
| Stick vertical | `nod` | Lean the neck forward and back |
| Stick button | `drvPos` | Position mode / drive off |
| Left top button | `twitch1` | Twitch aerial 1 |
| Right top button | `twitch2` | Twitch aerial 2 |
| Confirm button | `twitch3` | Twitch aerial 3 |

Head pitch follows the remote's roll and head roll its pitch. This is probably due to how the IMU is oriented in the remotes, and still needs to be checked.

After button 3 is released, the head waits `FreeAnim.head_anneal_delay` seconds, then moves back to center over `FreeAnim.head_anneal_time` seconds.

## Parameters

All parameters can be changed live from the remotes, Monaco Deck or the serial console, and saved to flash. They're grouped as follows; the defaults are in [include/DOConfig.h](include/DOConfig.h).

### Servos

| Name | Default | Description |
|------|---------|-------------|
| `neck_range` | 45 | Neck movement range, ± degrees. Careful: too much makes it easy to nosedive. |
| `neck_offset` | 0 | Neck servo offset, degrees |
| `roll_range` | 45 | Head roll range, ± degrees |
| `roll_offset` | 0 | Head roll servo offset, degrees |
| `pitch_range` | 45 | Head pitch range, ± degrees |
| `pitch_offset` | 0 | Head pitch servo offset, degrees |
| `heading_range` | 90 | Head heading range, ± degrees |
| `heading_offset` | 0 | Head heading servo offset, degrees |

### Drive

| Name | Default | Description |
|------|---------|-------------|
| `deadband` | 10 | Motor deadband, PWM 0 to 255 |
| `wheel_kp` | 0.06 | Wheel speed PID, proportional |
| `wheel_ki` | 0.8 | Wheel speed PID, integral |
| `wheel_kd` | 0 | Wheel speed PID, derivative |
| `accel` | 2500 | Acceleration ramp for speed and turn goals, mm/s² |
| `max_speed` | 1000 | Maximum wheel speed, mm/s |
| `speed_axis_gain` | 1.0 | Stick vertical to speed, as a fraction of `max_speed` |
| `rot_axis_gain` | 0.4 | Stick horizontal to turn rate, as a fraction of `max_speed` |

### Balance

| Name | Default | Description |
|------|---------|-------------|
| `kp` | 20 | Balance PID, proportional |
| `ki` | 0 | Balance PID, integral |
| `kd` | 0 | Balance PID, derivative |
| `lean_head_to_body` | 0 | Shifts the balance goal with the neck lean, so the body counters head motion |

### Position

| Name | Default | Description |
|------|---------|-------------|
| `auto_control` | on | Switch to auto position mode when there's no stick input |
| `auto_kp` | 6 | Auto position PID, proportional |
| `auto_ki` | 0.2 | Auto position PID, integral |
| `auto_kd` | 0 | Auto position PID, derivative |
| `kp` | 1.2 | Manual position PID, proportional |
| `ki` | 0.2 | Manual position PID, integral |
| `kd` | 0 | Manual position PID, derivative |

### Aerials

| Name | Default | Description |
|------|---------|-------------|
| `offset` | 0 | Aerial rest position offset from 90°, degrees |
| `anim` | -45 | How far an aerial moves when its twitch button is pressed, degrees |

### FreeAnim

The free animation moves the neck, head and aerials from the droid's own motion. Each value is a gain from an input to a servo angle in degrees. Mind the input units: speeds are in mm/s and reach `max_speed`, so their gains are small.

| Name | Default | Description |
|------|---------|-------------|
| `neck_imu_pitch` | 0.7 | Neck from IMU pitch, degrees per degree |
| `neck_imu_accel` | 0 | Neck from IMU forward acceleration |
| `neck_sp_accel` | -0.005 | Neck from acceleration (speed goal minus present speed) |
| `neck_speed` | -0.01 | Neck from wheel speed |
| `neck_speed_sp` | -0.04 | Neck from speed goal (half as much when reversing) |
| `head_pitch_spd_sp` | -0.01 | Head pitch from speed goal, to counter the neck at speed |
| `head_roll_turn` | 0.10 | Head roll from turn rate |
| `head_heading_turn` | 0.14 | Head heading from turn rate |
| `aerial_speed` | 0.05 | Aerials from speed goal |
| `head_anneal_time` | 0.5 | Time for the head to return to center after button 3 is released, s |
| `head_anneal_delay` | 0.3 | Delay before the head returns to center, s |

## Console

The serial console runs at 2,000,000 bps. Besides LibBB's general commands, the droid (`d-o`) understands:

| Command | Effect |
|---------|--------|
| `status` | Show status: battery, servos, motors, IMU, packets received |
| `selftest` | Run the self-test again |
| `drive off\|vel\|pos` | Switch the drive mode |
| `play_sound [<folder>] <num>` | Play a sound |
| `set_aerials A1 [A2 A3]` | Move the aerials, 0 to 180° |
| `params` | List all parameters with their values |
| `param <group> <name> <value>` | Set a parameter, e.g. `param Balance kp 22` |
| `save_params` | Save all parameters to flash |

## Status LEDs

| LED | Color | Meaning |
|-----|-------|---------|
| Status | white | Starting |
| | green | Running, servos OK |
| | yellow | Running, servos not started |
| | blue | USB power only, drive disabled |
| | red | Self-test failed or battery too low |
| Comm | flashing white | Receiving packets from the remotes |
| | red | No packets from the primary remote for 0.5 s |
| Drive | | The drive mode, see [Drive modes](#drive-modes) |

## Telemetry

Besides the standard telemetry (battery, status, drive mode, IMU, speed), the droid sends extended telemetry channels. The names and units match the D-O model in BBRemotes and the BBRemotes Simulator, so the Transmitter can animate the model and plot simulation and real droid side by side.

| Group | Channels |
|-------|----------|
| `base` | `x`, `y` (odometry from the start, m), `yaw`, `speed`, `yaw_rate`, `roll` |
| `body` | `pitch`, `pitch_rate`, `neck_rel`, `neck_servo` |
| `drive` | `wheelL_ang`, `wheelR_ang`, `wheelL_vel`, `wheelR_vel`, `pwmL`, `pwmR`, `vel_setpoint`, `vel_ramped` |
| `head` | `pitch`, `heading`, `roll` and their `_goal` values |
| `ctrl` | `mode` (0 off, 1 velocity, 2 position, 3 auto position), `balance_out` |

Conventions follow ROS REP-103: x forward, y left, angles counter-clockwise, radians and meters. See [src/DODroidTelemetry.cpp](src/DODroidTelemetry.cpp).
