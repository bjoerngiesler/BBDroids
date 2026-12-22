# Mouse droid: console reference

The console is a command line into the Mouse's firmware. The Mouse is a simple droid, so there isn't much to it.

## Connecting

Connect the Mouse's Seeed XIAO ESP32-S3 to your computer by USB and open a serial monitor. The speed setting doesn't
matter. In VS Code with PlatformIO, that's the plug icon in the bottom bar.

**Careful:** USB power also reaches the drive motor and the steering servo. Lift the Mouse off the table before you
plug it in.

While the Mouse drives, it prints a line every time the speed or the steering changes, such as
`Speed: 0.50 Turn: 0.00 -> steer: 90 drive: ...`. That shows the remote's inputs and the servo angles they give.

Commands are words separated by spaces, and upper and lower case count.

## Top-level commands

| Command | What it does |
|---|---|
| `help` | List the top-level commands. |
| `status` | One line per subsystem: started or stopped, and whether it works. |
| `params` | List all parameters by group, with their values, ranges and help texts. |
| `param <group> <name> <value>` | Set a parameter. Takes effect at once. |
| `store` | Save the parameters, so they survive a restart. |
| `start`, `stop` | Start or stop all subsystems. |

A parameter changed with `param` is lost at the next restart unless you `store` it. A parameter changed from the remote
is stored right away.

## Subsystems

The Mouse's firmware consists of three subsystems: `mouse` (the droid itself), `runloop` (the main loop, 40 times a
second) and `console`. Every subsystem understands `<subsystem> help`, `status`, `start` and `stop`, and
`<subsystem> get <name>` / `<subsystem> set <name> <value>` for its settings (for example `mouse set loglevel 1` for
debug messages; 0 everything to 5 only fatal errors, default 2).

### mouse

| Command | What it does |
|---|---|
| `mouse play <num>` | Play track `<num>` on the DFPlayer Mini. |
| `mouse estop` | Clear a latched E-stop. The sticks must be centred once before the Mouse drives again. |

### runloop

| Command | What it does |
|---|---|
| `runloop timing` | How long each subsystem and the whole cycle took over the last second: mean, standard deviation, min and max in µs, plus the overruns. |
| `runloop running_status on\|off` | Print the timing continuously. |
| `runloop suppress_overrun on\|off` | Hide the "overrun" messages. |
