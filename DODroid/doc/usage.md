# D-Ov2Evo: usage

## Default remote mapping

These are the defaults. You can change every assignment in the left remote's mixing menu (the droid's menu > Mixing...)
or in Monaco Deck; the changes are saved on the droid. The [README](../README.md#remote-controls) has the full list
with the droid's input names.

**Left remote primary:**

![](../../Documentation/D-O/D-ORemoteMappingLeftPrimary.png)

**Right remote primary** (for left-handers; switch with Remotes... > Primary):

![](../../Documentation/D-O/D-ORemoteMappingRightPrimary.png)

**Two differences from the pictures:**
- **Turning the head:** the pictures show a fixed head button. Now the head follows the remote while the action **Head/Move** is held, and you put that action on a button yourself: Actions... > On buttons.... Until you do, the head doesn't follow the remote. While it's held, the head follows how far you turn the remote from where it was when you pressed the button. After you release it, the head waits a moment and returns to center.
- **Position mode:** a click on the secondary remote's stick switches it on (see below).

Both top buttons + Confirm on either remote trigger the [E-stop](#e-stop).

## Drive modes

| Mode | Drive LED | What it does |
|------|-----------|--------------|
| Off | off | Motors off. Use it to carry D-O between the station and the floor. |
| Velocity | green | Balances and drives at the speed and turn rate from the stick. |
| Auto position | blue | Balances and holds its position while the stick is centered. |
| Position | yellow | Balances and holds the position where the mode was switched on. |

### Velocity mode

The primary remote's stick sets D-O's speed and turn rate. Hold the stick forward at some angle, and D-O accelerates
to the matching speed and holds it. Let go, and it slows down to a stop. The speed range comes from
`Drive → max_speed` and the axis gains; see [Parameters](parameters.md).

While driving, D-O holds its heading with the gyro, so it drives straight when you push the stick straight.

A click on the primary stick switches velocity mode on, and off again.

### Auto position

If `Position → auto_control` is on (the default) and the stick has been centered for 0.5 s, D-O switches to auto
position: it takes its present position as the goal and drives back there if it's pushed or rolls away. The wheel
encoders measure the position. Any stick movement switches back to velocity mode at once.

"Centered" means both stick axes are exactly zero. The remote's stick deadband takes care of that; if auto position
never kicks in, calibrate the stick (see the [Monaco Remotes guide](https://github.com/bjoerngiesler/BBRemotes/blob/main/apps/MonacoRemotes/README.md)).

### Position mode

D-O holds the position where you switched the mode on, using its own position controller. The stick doesn't move
it: a stick is no good way to give a position goal, and driving to a goal properly would need a trajectory
controller or sensors on the droid.

A click on the secondary remote's stick switches position mode on from any mode, and off again.

### When the drive switches off by itself

- **No packets from the primary remote for 0.5 s:** the drive switches off and the COMM LED turns red.
- **E-stop** (below).
- **Battery too low** (below).
- **IMU lost:** D-O can't balance without it, so the drive switches off and can't be switched on again until the IMU answers.

### All mode switches at a glance

```mermaid
stateDiagram-v2
    [*] --> Off
    Off --> Velocity: primary stick click
    Velocity --> Off: primary stick click
    Velocity --> AutoPosition: stick centered for 0.5 s
    AutoPosition --> Velocity: stick moved
    AutoPosition --> Off: primary stick click
    Off --> Position: secondary stick click
    Velocity --> Position: secondary stick click
    AutoPosition --> Position: secondary stick click
    Position --> Off: either stick click
    Velocity --> Off: link lost, E-stop, battery
    AutoPosition --> Off: link lost, E-stop, battery
    Position --> Off: link lost, E-stop, battery
```

**Every mode switch resets all controllers:** the wheel goals go to zero, the balance goal back to the pitch at rest,
and the position controllers take the present position as their goal.

## E-stop

Press **both top buttons and Confirm** on either remote (on Monaco Deck: the E-STOP button). D-O freezes:
- the drive switches off and the wheels are braked,
- head and neck hold still where they are,
- the remote shows a red "E-STOP" in its top bar.

D-O doesn't fall over, because it doesn't need the drive to stay upright.

To clear it: on the left remote, the droid's menu > Clear E-Stop; or on the console, `d-o estop reset`. The drive
stays off afterwards; switch it on again with the stick, after centering the stick. `d-o estop` shows whether the
E-stop is latched.

## Low battery

If the battery voltage stays below 13.0 V for one second, D-O locks until a restart:
- drive and head servos off; the neck servo keeps holding so the head doesn't drop,
- the status LED turns red, and every 5 seconds D-O says "Voltage too low",
- the radio and the console keep working, so the remote shows the battery error.

Below 13.6 V the remote already shows the battery as degraded (the "D" turns yellow). Charge the batteries then.

## The self-test

### Why we do a self-test

D-O's controllers depend on a few things being right before they can work. What can go wrong (not a complete list):
* If the battery meter isn't found or the voltage is too low, we may deep-discharge empty batteries and ruin them.
* If the IMU isn't found, the balance controller can't work.
* If the neck servo isn't found or doesn't work, the head may drag on the ground in the following tests.
* If an encoder counts the other way than its motor turns, the wheel speed controller sees motion in the wrong direction and speeds up to compensate: the wheel runs faster and faster.
* If both motors are reversed or the IMU is turned by 180°, D-O balances in the wrong direction and rocks more and more violently.
* If one motor is reversed, D-O spins on the spot.
* If the IMU is turned by 90°, the balance controller sees no pitch change and does nothing useful.

Most of these end with D-O crashing into something at speed. So D-O runs a self-test at every start. The console's
`d-o selftest` runs it again.

### Run the self-test on the floor

**D-O needs a bit of room.** Run the self-test with D-O on the floor and nobody next to it.

Only run it in the station once you know your droid. To tell whether a motor turns the right way, the self-test
needs to see D-O actually move. When the IMU sees no motion, it concludes that D-O is in the station, and then it
can't detect reversed motors or encoders.

The head doesn't have to be on. The self-test finds out which servos are there. In fact it's best to leave the head
off until the base drives well.

### How it works

1. **Power:** checks the battery meter and the voltage. Below 12 V or above 17 V, D-O doesn't start. Below 1 V it assumes it runs on USB power only and starts without drive and servos (blue status LED).
2. **Servos:** slowly moves the neck upright, then the head servos that are there, to center. This puts the body in its normal balance for the IMU calibration, and keeps the head off the floor during the motor test. A missing neck servo is an error; missing head servos only mean degraded mode.
3. **Aerials:** looks for the head board. Without it D-O runs without aerials and eyes.
4. **IMU:** D-O must be upright, within 5° in pitch and roll. Then the IMU calibrates, and the pitch at rest becomes the balance goal. **Hold D-O still and upright while it says "Calibrating".**
5. **Motors:** for each motor in turn, raises the PWM slowly while it measures the current, the acceleration and the heading from the IMU, and the distance from the encoder. It stops early when the current gets too high, the droid accelerates or turns enough, or the wheel has turned far enough. Then it ramps down and judges:
   * current too high: the motor is blocked;
   * acceleration sideways rather than forward: the IMU is turned by 90°;
   * not enough distance on the encoder: with acceleration, the encoder is disconnected; without, the motor is;
   * distance but no acceleration: D-O is in its station. Not an error, but reversed motors and encoders can't be told apart then;
   * encoder and PWM disagree in direction: the encoder is reversed if the acceleration follows the PWM, otherwise the motor is.

If a required step fails, the status LED turns red, the head's control strip shows an error, and the drive stays off.
The console shows what failed.

## Status displays

### On the remote

The letter **"D"** in the left remote's bottom bar shows D-O's state:
- white: all OK
- black on yellow: something is degraded (for example a head servo missing, or the battery getting low)
- black on red: an error, or the E-stop is latched
- grey: no telemetry from D-O (link lost, or D-O off)

The bars next to it show only the radio link.

### Main board LEDs

**Status LED** (board label "STATE" on newer boards):
- White: starting
- Green: running, all OK
- Yellow: running, but the servos didn't start
- Blue: USB power only, drive and servos off
- Red: the self-test failed, or the battery is too low

**Communication LED** ("COMM"):
- Off: no packets received yet
- Flashing white: packets are coming in from the remotes
- Red: no packets from the primary remote for 0.5 s; the drive is off

**Drive mode LED** ("DRIVE"):
- Off: drive off
- Green: velocity mode
- Blue: auto position
- Yellow: position mode

The head's control strip shows the drive mode as well.

## Console

The console is a command line into the firmware. Connect D-O by USB and open a serial monitor:
- **VS Code / PlatformIO:** the plug icon in the bottom bar (or Ctrl-Alt-S).
- **Arduino IDE:** Tools > Serial Monitor (Ctrl-Shift-M). It sends a whole line at a time; the console echoes each character, so you see some odd output (`> h> he> hel> help` when you send `help`). That's only cosmetic.

**Top-level commands:**

| Command | Effect |
|---|---|
| `help` | List the commands |
| `status` | One status line per subsystem (`console`, `runloop`, `servos`, `d-o`) |
| `params` | List all parameters with their values |
| `param <group> <name> <value>` | Set a parameter, for example `param Balance kp 22` |
| `store` | Save the parameters to flash, so they survive a restart |
| `scan_i2c` | List the devices on the I2C bus |
| `crash` | Memory, the last reset's cause, and where the last crash happened |

**D-O's commands**, typed with `d-o` in front:

| Command | Effect |
|---|---|
| `d-o status` | Detailed status: radio packets per second, motors, IMU, battery |
| `d-o selftest` | Run the self-test again |
| `d-o drive off\|vel\|pos` | Switch the drive mode |
| `d-o estop`, `d-o estop reset` | Show whether the E-stop is latched, or clear it |
| `d-o play_sound [<folder>] <num>` | Play a sound |
| `d-o set_aerials A1 [A2 A3]` | Move the aerials, 0 to 180° |

Every subsystem also understands `<subsystem> help`, `status`, `start` and `stop`. `servos help` lists the servo
commands; `runloop timing` shows how long each loop cycle takes.
