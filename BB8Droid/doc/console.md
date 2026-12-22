# BB-8: console reference

The console is a command line into BB-8's firmware. Use it to check what BB-8 sees, to change parameters without a
remote, and to test the drive motor and the servos one at a time.

**BB-8's firmware is work in progress and hasn't been tested on the droid yet.** The commands below are taken from the
code. Some of them, like `mode`, are left over from older firmware and will change.

## Connecting

Connect BB-8's main board (an Arduino MKR WiFi 1010, like D-O's) to your computer by USB and open a serial monitor.
The speed setting doesn't matter. In VS Code with PlatformIO, that's the plug icon in the bottom bar.

**Don't** use the 1200 baud "touch" to restart the board (some tools do it before an upload). On the MKR it erases the
start of the firmware, and then the board must be flashed again.

Commands are words separated by spaces, and upper and lower case count. Commands that move something move BB-8 for
real: hold it, or put it on a stand with the ball free, and keep a hand near the power switch.

## Top-level commands

| Command | What it does |
|---|---|
| `help` | List the top-level commands. |
| `status` | One line per subsystem: started or stopped, and whether it works. |
| `params` | List all parameters by group, with their values, ranges and help texts. |
| `param <group> <name> <value>` | Set a parameter. Takes effect at once. |
| `store` | Save the parameters to flash, so they survive a restart. |
| `start`, `stop` | Start or stop all subsystems. |
| `scan_i2c` | List the addresses of the devices on the I2C bus. |
| `crash` | Free memory, the cause of the last reset, and where the last crash happened. |

A parameter changed with `param` is lost at the next restart unless you `store` it. A parameter changed from the remote
is stored right away.

## Subsystems

BB-8's firmware consists of four subsystems: `bb8` (BB-8 itself), `servos` (the Dynamixel servos), `runloop` (the main
loop) and `console`. The console sends a command that starts with a subsystem's name to that subsystem. Every subsystem
understands these:

| Command | What it does |
|---|---|
| `<subsystem>` or `<subsystem> help` | List the subsystem's own commands. |
| `<subsystem> status` | Detailed status. |
| `<subsystem> start`, `<subsystem> stop` | Start or stop just this subsystem. |
| `<subsystem> get <name>`, `<subsystem> set <name> <value>` | Read or set a subsystem setting, such as `loglevel`. |

### bb8

| Command | What it does |
|---|---|
| `bb8 status` | IMU pitch, roll and heading; voltage and current of both batteries; the highest load the body roll servo has seen. |
| `bb8 running_status on\|off` | Print the status continuously. |
| `bb8 selftest` | Run the self-test again. It moves the drive motor and the servos. Refused while the E-stop is latched. |
| `bb8 calibrate` | Measure the gyro's zero point over 2 seconds. Keep BB-8 completely still meanwhile. |
| `bb8 estop` | Show whether the E-stop is latched. |
| `bb8 estop reset` | Clear a latched E-stop. The sticks must be centred once before they drive. |
| `bb8 mode` | Show the mode. |
| `bb8 mode off` | Switch the drive off and the servos' torque off. Then the remote's drive button does nothing. |
| `bb8 mode speed_roll` | Back from `off`: the servos' torque on, the remote's drive button works again. This is the mode at start-up. |
| `bb8 drive pwm <value>` | Drive the main motor directly with PWM `<value>`, without the speed controller. |
| `bb8 drive speed <value>` | Set the speed controller's goal, in mm/s. |
| `bb8 drive position <value>` | Drive to position `<value>`, in mm along the ground. |
| `bb8 play_sound <folder> <num>` | Play file `<num>` from folder `<folder>` on the SD card. |
| `bb8 set_pixel <led> <r> <g> <b>` | Set a status LED's colour, 0 to 255 each. `<led>`: 0 status, 1 radio, 2 drive. |

The other modes (`roll`, `speed`, `pos`, `kiosk`, `calib`) are accepted, but at the moment they behave like
`speed_roll`. `bb8 drive` is refused while the E-stop is latched.

### servos

The servo IDs: 1 dome heading, 2 dome roll, 3 dome pitch, 4 body roll. `all` means all servos where the table shows it.
These commands bypass BB-8's dome and roll control; switch the drive off first.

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
| `servos <item> <id> [<value>]` | Read or write an item of the servo's control table, in raw units: `vel_limit`, `current_limit`, `profile_acc`, `profile_vel`, `operating_mode`, `goal_velocity`, `goal_current`, `pos_p_gain`, `pos_i_gain`, `pos_d_gain`. |

### runloop

| Command | What it does |
|---|---|
| `runloop timing` | How long each subsystem and the whole cycle took over the last second: mean, standard deviation, min and max in µs, plus the overruns. |
| `runloop running_status on\|off` | Print the timing continuously. |
| `runloop suppress_overrun on\|off` | Hide the "overrun" messages. |

### Subsystem settings

Every subsystem has a setting `loglevel`: 0 everything, 1 debug, 2 info (the default), 3 warnings, 4 errors, 5 only
fatal errors. For example, `bb8 set loglevel 1`. The console also has `line_mode`: `console set line_mode true` switches
off the echo and line editing, for programs that send commands. These settings are back to their defaults after a
restart.
