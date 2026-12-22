# D-O: console reference

The console is a command line into D-O's firmware. Use it to check what D-O sees, to change parameters without a
remote, and to test motors, servos and sounds one at a time.

## Connecting

Connect D-O's main board (the Arduino MKR WiFi 1010) to your computer by USB and open a serial monitor. The speed
setting doesn't matter, because the MKR's USB port ignores it.

- **VS Code / PlatformIO:** the plug icon in the bottom bar (or Ctrl-Alt-S).
- **Arduino IDE:** Tools > Serial Monitor (Ctrl-Shift-M). It sends a whole line at a time. The console echoes each
  character, so you see odd output such as `> h> he> hel> help` when you send `help`. That's only cosmetic.

**Don't** use the 1200 baud "touch" to restart D-O (some tools do it before an upload). On the MKR it erases the start
of the firmware, and then D-O must be flashed again.

Commands are words separated by spaces. Upper and lower case count: `param Balance kp 22` works, but
`param balance kp 22` doesn't. A command answers with its output, or with an error such as "Invalid argument count".

Commands that move something (`d-o drive`, `d-o selftest`, `servos move` and so on) move D-O for real. Hold D-O or put
it in its station, and keep a hand near the power switch.

## Top-level commands

| Command | What it does |
|---|---|
| `help` | List the top-level commands. |
| `status` | One line per subsystem: started or stopped, and whether it works. |
| `params` | List all parameters by group, with their values, ranges and help texts. |
| `param <group> <name> <value>` | Set a parameter, for example `param Balance kp 22`. Takes effect at once. |
| `store` | Save the parameters to flash, so they survive a restart. |
| `start`, `stop` | Start or stop all subsystems. |
| `scan_i2c` | List the addresses of the devices on the I2C bus. |
| `crash` | Free memory, the cause of the last reset, and where the last crash happened. |

A parameter changed with `param` is lost at the next restart unless you `store` it. A parameter changed from the remote
is stored right away. The groups and names are listed in [Parameters](parameters.md).

## Subsystems

D-O's firmware consists of four subsystems. The console sends a command that starts with a subsystem's name to that
subsystem. Every subsystem understands these:

| Command | What it does |
|---|---|
| `<subsystem>` or `<subsystem> help` | List the subsystem's own commands. |
| `<subsystem> status` | Detailed status. |
| `<subsystem> start`, `<subsystem> stop` | Start or stop just this subsystem. |
| `<subsystem> get <name>`, `<subsystem> set <name> <value>` | Read or set one of the subsystem's own settings (see below). |

The subsystems:

- `d-o`: D-O itself: drive, balance, head, sound, radio.
- `servos`: the Dynamixel servos (neck and head).
- `runloop`: the main loop that runs everything else about 100 times a second.
- `console`: the console.

### d-o

| Command | What it does |
|---|---|
| `d-o status` | Control packets per second from each remote since the last `d-o status`, with the longest gap and the number of gaps over 100 ms; damaged radio packets; whether Head/Move is held; motor status and encoder positions; IMU pitch, roll, heading and acceleration, with failed reads, I2C bus resets and dropouts; battery voltage and current. |
| `d-o selftest` | Run the self-test again (see [Usage](usage.md#the-self-test)). It moves the wheels and the head. Refused while the E-stop is latched or the battery is too low. |
| `d-o drive off` | Switch the drive off. The wheels turn freely. |
| `d-o drive vel` | Switch to velocity mode: D-O balances and follows the stick. |
| `d-o drive pos` | Switch to position mode: D-O balances and holds its place. |
| `d-o estop` | Show whether the E-stop is latched. |
| `d-o estop reset` | Clear a latched E-stop. The drive stays off until you switch it on again, and the sticks must be centred once before they drive. |
| `d-o play_sound <num>` | Play file `<num>` from the SD card. |
| `d-o play_sound <folder> <num>` | Play file `<num>` from folder `<folder>`. The folders are listed in [Sounds](sounds.md). |
| `d-o set_aerials <angle>` | Move all three aerials to `<angle>`, 0 to 180°. Needs the head. |
| `d-o set_aerials <a1> <a2> <a3>` | Move the three aerials separately. |

The drive modes and what switches between them are explained in [Usage](usage.md#drive-modes).

### servos

The servo IDs: 1 neck, 2 head pitch, 3 head heading, 4 head roll. `all` means all servos where the table shows it.
These commands bypass D-O's head control. Switch the drive off first, or the head control takes the servos back at once.

| Command | What it does |
|---|---|
| `servos info <id>\|all` | Model, position, goal, speed, current, load and control mode. |
| `servos torque <id>\|all on\|off` | Switch a servo's torque on or off. Off means you can turn it by hand. |
| `servos move <id>\|all <angle>` | Move to `<angle>`, 0 to 360° (180 is the centre). Switches the servo to position control. |
| `servos set_prf_vel <id>\|all <speed>` | Limit the speed of position moves, in °/s; 0 means no limit. |
| `servos set_goal_vel <id> <speed>` | Turn continuously at `<speed>` °/s, -300 to 300. Switches the servo to velocity control. |
| `servos set_goal_cur <id> <mA>` | Drive with a fixed current, -3000 to 3000 mA. Switches the servo to current control. |
| `servos home <id>\|all` | Move slowly to the middle of the servo's allowed range. |
| `servos reboot <id>\|all` | Restart a servo, for example after an overload error. |
| `servos <item> <id>` | Read an item from the servo's control table. |
| `servos <item> <id> <value>` | Write an item to the servo's control table, in the servo's raw units. |

The control table items: `vel_limit`, `current_limit`, `profile_acc`, `profile_vel`, `operating_mode`,
`goal_velocity`, `goal_current`, `pos_p_gain`, `pos_i_gain`, `pos_d_gain`. They are described in the ROBOTIS e-Manual for
the servo model. What you write there lasts until the servo is switched off.

### runloop

| Command | What it does |
|---|---|
| `runloop timing` | How long each subsystem and the whole cycle took over the last second: mean, standard deviation, min and max in µs, plus the cycle budget and the number of overruns. |
| `runloop running_status on\|off` | Print the timing continuously. |
| `runloop suppress_overrun on\|off` | Hide the "overrun" messages that appear when a cycle takes too long. |

The cycle budget is about 9600 µs. Printing the timing takes a few milliseconds itself and can cause one overrun.

### console and subsystem settings

Every subsystem has a setting `loglevel`, which says how much it prints: 0 everything, 1 debug, 2 info (the default),
3 warnings, 4 errors, 5 only fatal errors. For example, `d-o set loglevel 1` shows debug messages from D-O.

The console has one more, `line_mode`: `console set line_mode true` switches off the echo and line editing. That's
useful when a program, not a person, sends the commands.

These settings are not saved by `store`, and they are back to their defaults after a restart.

## Examples

Check the battery, the IMU and the radio:

```
d-o status
```

Change the balance gain, try it, and keep it:

```
d-o drive off
param Balance kp 28
d-o drive vel
store
```

Find out whether the IMU and the battery monitor answer on the I2C bus:

```
scan_i2c
```

The IMU answers at 0x6a and the battery monitor at 0x40. The MKR's charger chip at 0x6b is always there.

Look at the neck servo after it reported an error:

```
servos info 1
servos reboot 1
```
