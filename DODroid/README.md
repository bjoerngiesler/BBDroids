# DODroid: Arduino Software for D-O

This is the firmware for a self-balancing D-O, the droid from the Lucasfilm Star Wars movie *The Rise of Skywalker*. It replaces the old D-O firmware, now in [Attic/DODroid](../Attic/DODroid); to switch, see [Converting from the old DODroid firmware](doc/converting-from-old-dodroid.md). (For a while this firmware was called NewDODroid.)

D-O stands on one wheel. Its body hangs below the axle, weighted like a roly-poly toy, so it stays upright even with the motors off. The firmware's cascade of PID controllers keeps the body's pitch steady while it drives. It drives with remote input or holds its position by itself, and it animates the neck, head and aerials from the droid's motion. You control it with [BBRemotes](https://github.com/bjoerngiesler/BBRemotes) remotes, which pair with it and can change its parameters live, as can Monaco Deck.

This software was written in 2023 and later by Björn Giesler <bjoern@giesler.de>. It is licensed under the Apache 2.0 license.

## Documentation

**Coming from the old D-O firmware?** Start with [Converting from the old DODroid firmware](doc/converting-from-old-dodroid.md).

Building:
- [Overview](doc/overview.md): what D-Ov2Evo is, skills you need, parts list, where to ask, battery safety
- [Building the hardware](doc/hardware-build.md): build order, print files, build decisions (aerials, head counterweight, materials)
- [Building the power and main boards](doc/electronics-build.md), with the first software test
- [Building and flashing the software](doc/building-and-flashing.md): tools, droid, head board and remote firmware, updates
- [Servo setup](doc/servo-setup.md): IDs and speed for the Dynamixels
- [Electronics reference](doc/electronics-reference.md): wiring, pins, cable colors
- [Sounds](doc/sounds.md): SD card contents

Running:
- [Usage](doc/usage.md): remote mapping, drive modes, E-stop, low battery, self-test, LEDs, console
- [Console reference](doc/console.md): every console command
- [Caveats and FAQ](doc/faq.md): **read this before you operate your droid**

Tuning:
- [Parameters and tuning](doc/parameters.md): every parameter, the free animation, tuning the controllers
- [Control concept](doc/control-concept.md): how the controllers work together
- [Calibrating the drive motors](doc/motor-calibration.md)

Remotes: the [Monaco Remotes guide](https://github.com/bjoerngiesler/BBRemotes/blob/main/apps/MonacoRemotes/README.md) (controls, menus, pairing).

## Hardware

The full parts list is the [D-O BOM](../Documentation/D-O/D-O%20BOM.pdf), including the Bavarian Builders main and power boards, cables, screws and other hardware. The schematic is in [Documentation/D-O/Schematic.pdf](../Documentation/D-O/Schematic.pdf). The parts the firmware talks to:

| Part | Purpose | Connection |
|------|---------|------------|
| Arduino MKR WiFi 1010 | Main controller | Plugs into the main board |
| Arduino MKR Dynamixel Shield | Dynamixel bus | Serial on pins 13/14, RTS on A6 |
| Adafruit ISM330DHCX board (4502) | IMU: pitch, roll, heading and rates for balancing | I2C `0x6a` |
| INA219 | Battery voltage and current | I2C `0x40` |
| 2 Pololu 4863 motors with encoders | Drive, left and right | Encoders on pins 16/17 (left) and 6/7 (right) |
| 2 Adafruit DRV8871 motor drivers | Motor power | PWM pins 18/19 (left), 2/3 (right) |
| Dynamixel XL430-W250-T | Neck, servo ID 1 | Dynamixel bus |
| 3 Dynamixel XL330-M288 | Head pitch (ID 2), heading (ID 3), roll (ID 4) | Dynamixel bus |
| Adafruit QT Py ESP32-S2 with 3 nano linear servos | Head board: aerials, eyes and the control strip | I2C `0x17` |
| Seeed XIAO ESP32S3 Sense with [HeadCam](../Utilities/HeadCam) (optional) | Camera for the EKF-SLAM demo; gets the droid's clock for its time stamps | I2C `0x18` |
| DFPlayer Mini (DFR0299) with SD card, TPA3110 amplifier, 2 speakers (5 W, 8 Ω) | Sounds | Serial on pins 8/9, 9600 bps |
| XBee (XB24CAUIT) | Radio link to the remotes (Monaco protocol over XBee) | Serial on pins 0/1 |
| 3 RGB LEDs on the main board | Status LEDs | Pin 4 |
| 4 × 18650 cells (4S) in two Keystone 1049 holders, 12 V and 5 V UBECs | Power, 13 to 16 V | |

Only the neck servo is required. The head servos and the head board are optional. Without them the droid runs in degraded mode, and the head animation and eyes stay off.

The pins, servo IDs, wheel geometry and voltage limits are in [include/DOConfig.h](include/DOConfig.h).

## Building and flashing

You don't need the command line for this. [Building and flashing](doc/building-and-flashing.md) shows step by step how to install VS Code and PlatformIO, download the code, and build and upload it with a few clicks.

In short:
1. **Open the `DODroid` folder** in VS Code (File → Open Folder).
2. **Create the password file before the first build.** In VS Code, choose File → New File, type your droid password on the first line, and save it as `bbr_password.txt` in the `DODroid` folder, next to `platformio.ini`. Your remotes and Monaco Deck pair with the droid using the same password. Without this file the build stops with a message saying so.
3. **Connect the MKR WiFi 1010 by USB** and choose "Upload" from PlatformIO's menu at the top right.

Uploading new firmware erases the droid's pairing and any parameters you saved. Afterwards, pair the remotes again, and set your parameters again if you changed them.

Before the first start, the Dynamixel servos need their IDs and speed set; see [Servo setup](doc/servo-setup.md). The head board needs its own firmware from `Utilities/AntennaI2CServer`.

### SD card

The easiest way is the ready-made SD card contents from [Sounds](doc/sounds.md). Copy only the folders, and make sure there are no hidden files on the card (such as `.DS_Store` on a Mac).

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
1. **Power:** checks the battery monitor and the voltage. If the voltage is below 12 V or above 17 V, the droid doesn't start. Below 1 V it assumes it's on USB power only and starts without the drive (blue status LED).
2. **Servos:** homes the neck servo, then the head servos that are present.
3. **Aerials:** looks for the head board.
4. **IMU:** the droid must be upright, within 5° in pitch and roll. Then the IMU calibrates, and the pitch at rest becomes the balancing setpoint. **Hold the droid still and upright while it says "Calibrating".**
5. **Motors:** drives each motor briefly and checks that the motor and encoder are connected and turn the right way. Stand clear.

If a required step fails, the status LED turns red and the drive stays off. The console's `selftest` command runs the test again.

While running, if the battery stays below 13 V for a second, the droid locks until a restart: drive and head servos off, the neck servo keeps holding so the head doesn't fall, and it says "Voltage too low" every 5 seconds. Radio, telemetry and console keep running, so the remote shows the error. Below 13.6 V the remote shows the battery as degraded.

**E-stop:** both top buttons + Confirm on either remote. The droid freezes: drive off, wheels braked, head and neck hold still. Clear it in the droid's menu on the left remote (Clear E-Stop) or with `d-o estop reset`; the drive stays off until you switch it on again. See [Usage](doc/usage.md#e-stop).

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
  heading hold: corrects the rotation (input: gyro heading, goal: moved by the turn command)
        |
        +---- minus balance PID output (input: IMU pitch, goal: pitch at rest)
        v
  left / right wheel speed goals
        |
        v
  wheel speed PIDs (input: encoder speed) --> motor PWM
```

## Remote controls

[Usage](doc/usage.md#default-remote-mapping) has pictures of the default mapping on the remotes. These are the default mixes. They can be changed from a remote or from Monaco Deck, and the changes are saved on the droid.

**Primary remote:**

| Remote control | Droid input | Effect |
|----------------|-------------|--------|
| Stick horizontal | `turn` | Turn rate |
| Stick vertical | `vel` | Speed |
| Remote pitch | `headP` | Head pitch (while the action "Head/Move" is held) |
| Remote roll | `headR` | Head roll (while "Head/Move" is held) |
| Remote heading | `headH` | Head heading (while "Head/Move" is held) |
| Potentiometer 1 | `vol` | Sound volume |
| Button 1 | `playGreet` | Next greeting sound (folder 02) |
| Button 2 | `playHappy` | Next happy sound (folder 03) |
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

The head follows the remote only while the hold action "Head/Move" is held. Put it on a button of the remote first (Actions... > On buttons...). The head then follows how far the remote turns from where it was when the hold began.

After the button is released, the head waits `FreeAnim.head_anneal_delay` seconds, then moves back to center over `FreeAnim.head_anneal_time` seconds.

## Parameters

All parameters can be changed live from the remotes, Monaco Deck or the serial console, and saved to flash. The easiest way is Monaco Deck or the left remote's menu (the droid's menu, named after your droid, > Parameters...). [Parameters and tuning](doc/parameters.md) explains in more depth what the controller and animation parameters do and how to tune them. They're grouped as follows; the defaults are in [include/DOConfig.h](include/DOConfig.h).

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
| `heading_kp`, `heading_kd` | 5, 2 | Heading control while driving: correction per heading error (1/s) and per turn rate error. Both 0: off |

### Balance

| Name | Default | Description |
|------|---------|-------------|
| `kp` | 32 | Balance PID, proportional |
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
| `head_anneal_time` | 0.5 | Time for the head to return to center after Head/Move is released, s |
| `head_anneal_delay` | 0.3 | Delay before the head returns to center, s |

## Console

To use the console, connect the droid by USB and open PlatformIO's Serial Monitor (the plug icon in VS Code's bottom bar). Type `d-o` before each of these commands, for example `d-o selftest`:

| Command | Effect |
|---------|--------|
| `status` | Show status: battery, servos, motors, IMU, packets received |
| `selftest` | Run the self-test again |
| `drive off\|vel\|pos` | Switch the drive mode |
| `estop [reset]` | Show whether the E-stop is latched, or clear it |
| `play_sound [<folder>] <num>` | Play a sound |
| `set_aerials <a> \| <a1> <a2> <a3>` | Move the aerials, 0 to 180° |

These are typed without `d-o`:

| Command | Effect |
|---------|--------|
| `params` | List all parameters with their values |
| `param <group> <name> <value>` | Set a parameter, e.g. `param Balance kp 22` |
| `store` | Save all parameters to flash |
| `crash` | Memory, the last reset's cause, and where the last crash happened (also printed at boot) |

All commands, including the servo and timing commands, are in the [console reference](doc/console.md).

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
| `ctrl` | `mode` (0 off, 1 velocity, 2 position, 3 auto position), `balance_out`, `rot_setpoint` (commanded turn rate), `heading_err`, `gyro_bias` (learned from the standing wheels) |

Conventions follow ROS REP-103: x forward, y left, angles counter-clockwise, radians and meters. See [src/DODroidTelemetry.cpp](src/DODroidTelemetry.cpp).

## For developers

- `pre_build_script.py` generates [include/BuilderID.h](include/BuilderID.h) from your user name on each build.
- From the command line, `pio run -t upload` builds and flashes the droid firmware.
- The `wifitest` and `wifitest_fast` environments build a WiFi round-trip test instead of the droid firmware. See [src/wifitest/wifitest.cpp](src/wifitest/wifitest.cpp).
