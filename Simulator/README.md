# Monaco Simulator

Simulated droids that remotes and Monaco Deck pair with like with the real ones. Each is a Monaco receiver with the droid's inputs, default mixes and parameters, driving a physics model of the droid and a replica of its firmware's control loop, drawn with Monaco Deck's 3D view, plus side and front cutaway views of the model (V toggles them; BB-8's counterweight swinging inside the ball, for example). The droids are plugins: **D-O**, **BB-8** and **BoxDroid** so far.

The simulator is meant for tuning first: controller gains in simulation, and fitting the simulation to the real droid (sim2real). Driving it with a remote is how you check the result. So the droid simulations run without a window as well: the batch runner and tuning tools load the same plugins and run them as fast as the CPU allows (see [Batch runs and tuning](#batch-runs-and-tuning)).

In the window, the simulation runs on its own thread in real time (1 ms physics steps, firmware at 100 Hz), independent of the drawing.

It lives here, next to the droids it simulates, and builds against [BBRemotes](https://github.com/bjoerngiesler/BBRemotes) -- the Monaco library, Monaco Deck's 3D view and ImGui, the host tools and the droid models -- from a checkout next to BBDroids (`make BBREMOTES=<path>` for another place). Ready-built packages for macOS, Linux and Windows: Actions, the latest "Simulator" run, Artifacts.

```
git clone https://github.com/bjoerngiesler/BBRemotes ../../BBRemotes   # once, if it isn't there yet
make                        # needs SDL3: brew install sdl3 / dnf install SDL3-devel
./MonacoSimulator           # D-O; remotes on Wi-Fi (UDP on the LAN)
./MonacoSimulator --droid bb8
./MonacoSimulator --droid boxdroid
./MonacoSimulator --ble     # remotes or a handheld on Bluetooth LE
./MonacoSimulator --sat /dev/cu.usbmodem2101 --sat-bridge xbee --sat-channel 26   # through a Monaco remote as the bridge
./MonacoSimulator --help    # all options (e.g. --tab droid opens the parameters)
```

On macOS, `make` also makes **Monaco Simulator.app**: an app bundle with the Bavarian Builders logo as its icon and the droid plugins and models inside (it starts D-O; `--droid` and the other options need the program itself). Signed ad hoc: it runs on the Mac it was built on.

Then search for **"DOSim"** (or **"BB8Sim"**, **"BoxSim"**) from a remote or Monaco Deck and pair. The pairing and the mixes a remote sets are kept, per droid name and transport, in the app's settings folder (`--data-dir` for another one).

- **Driving:** while a remote sends, it drives (the panel says "Remote drives" with the packet rate); otherwise the two on-screen sticks in the Drive tab and the keyboard. The left stick and W/S A/D drive (speed; turn for D-O, lean for BB-8, tumble for BoxDroid). The right stick turns (Q/E) and pitches (up / down arrows) D-O's head or BB-8's dome; the left / right arrows roll it. Up tilts BB-8's dome forward and nods D-O's head down, right rolls to the right, E turns to the right. Without a remote, full stick or a held key is the servo range, not the remote's +-180 degrees, so the sticks move the head proportionally across its range. Released, the sticks spring back unless "Hold sticks" is on (a key on that axis takes over and centres it); the dome follows while a stick or key is off centre and goes back when released. Z/X lean D-O's neck; Q/E twist BoxDroid. Space pauses, R resets. Ctrl + and Ctrl - (Cmd on the Mac) make the panel and its text larger or smaller, Ctrl 0 goes back; the size is kept. On Windows the panel follows the display scaling (150%, 200%).
- **Panel:** drive on/off, drive mode (velocity, position, auto position), slow motion, camera follow, the obstacle course; the droid's state and a plot of the speed over the last 10 s.
- **Telemetry:** speed, pitch, roll, heading and drive mode go back to the remote at 25 Hz, as from the droid.
- **Mappings:** Monaco Deck's Mappings tab (or a remote's mix editing) works on the simulator's mixes like on the droid's.
- **Droid parameters** (tab of the same name): the firmware's parameters -- speeds, controller gains, head animation. A configurator sees and changes them over Monaco as on the droid (Monaco Deck's Parameters tab), and "Save on droid" keeps them (`params_<droid>_<group>.par`). Names as in the firmware; those longer than the registry's 17 characters are shortened (their help texts give the firmware's names), a proposal for when the firmware moves to the registry. Parameters the simulation doesn't model (servo offsets, aerials, servo directions) are there too, greyed out, so the list matches the droid.
- **Physics** (tab): masses, inertias, friction, motor and servo figures, sensor signs and a few firmware constants -- for BB-8 also the browser simulation's experiments that aren't in the firmware. Private to the simulator: not visible over Monaco. "Save" keeps them in `physics_<droid>.txt`.
- **Extended telemetry:** the droid's channels (ROS REP-103: x forward, y left, z up, radians, metres) that a configurator queries and subscribes to -- Monaco Deck's Telemetry tab shows them. `bbr_simrun <droid> --list` lists them.
- **Model:** the droid's URDF model (BBRemotes [`apps/models/DO`](https://github.com/bjoerngiesler/BBRemotes/tree/main/apps/models/DO), [`apps/models/BB8`](https://github.com/bjoerngiesler/BBRemotes/tree/main/apps/models/BB8), [`apps/models/BoxDroid`](https://github.com/bjoerngiesler/BBRemotes/tree/main/apps/models/BoxDroid); `make` links them in as `models`), animated from the simulator's own telemetry channels through the model's bindings -- the same way Monaco Deck animates it from the stream. `--urdf <file>` loads another URDF model, `--model <file>` an OBJ or STL file (unarticulated), and for D-O `--simple-model` the older built-in shapes.

### D-O

As DODroid: inputs, default mixes and parameters (DOParams) in groups `drive`, `pid`, `head` and `fa`, 26 extended telemetry channels (groups `base`, `body`, `drive`, `head`, `ctrl`). It says it's a D-O type droid with the model `DO`.

### BB-8

As BB8Droid (BB8Config.h), with the firmware's defaults -- where the browser simulation proposes other values (`drive_accel_max` 1800, `drive_decel_max` 4500, `roll_shaper_t` 2.0), the help texts say so. Parameters in groups `drive`, `roll`, `dome` and `fa`. BB8Droid doesn't use BBRemotes yet: the inputs are those the BB-8 browser simulation reads from a remote (SimBridge's names and default mixes): `vel` drives, `turn` leans the body (which turns it while driving), `headP` / `headR` tilt the dome (unscaled, +-1 = +-180 servo degrees, as in the firmware; the dome follows the remote while it sends and returns to the front when it stops), `headH` turns the dome (only drawn). 24 extended telemetry channels (groups `base`, `body`, `drive`, `dome`, `ctrl`), among them the roll servo's load and the dome magnets' shear in % of their hold. It says it's a BB-8 type droid with the model `BB8`.

### BoxDroid

The concept in [`BoxDroid`](../BoxDroid/): a cube with rounded edges that tumbles over its edges on three flywheels (BLDC motors spin them up, hydraulic brakes stop them -- the Cubli principle), and its MuJoCo study's controllers. There is no firmware yet, so the inputs and parameter names are the plugin's, as a proposal:

- **Inputs:** `tumble_fwd` / `tumble_side` (primary stick): held past `stick_threshold` for `stick_hold`, the box tumbles that way, relative to its heading (W/S, A/D, left stick); `twist` (secondary stick, horizontal; Q/E): it twists in place, + = right; `balance` (button 1): balance on the edge or corner it stands on, a press toggles it; `waddle` (button 2): waddle forward ("fridge walking") while held; `stop` (button 3): wheels down, brakes on. The keyboard has no buttons: the Drive tab has balance and waddle switches, and "Start on" (face, edge, corner; changing it restarts) -- on an edge or a corner it balances from the start.
- **Droid parameters:** groups `move` (`tumble_rpm`, `coast_time`, `twist_rpm`, `respin`, `respin_angle`, `respin_hold`: the tumble wheel spun up again during the tumble, `idle_rpm`: the wheels' speed between moves, 0 = braked), `balance` (`bal_kp`, `bal_kd`, `bal_kh`, `fall_angle`), `waddle` and `input`.
- **Physics:** the box (edge length, radius of edges and corners, shell mass and inertia), the flywheels (mass, radius, inertia factor, offset from the centre, bearing friction), battery mass and offset, motors (torque, no-load speed = the wheels' top speed), brakes (torque in Nm, pressure lag and dead time), the ground (friction, contact stiffness and damping, contact points per face).
- **Telemetry:** 24 channels in groups `base` (the box's centre over ground, gyro heading), `pose` (the model's joints, see below), `body`, `wheel` (speeds, motor and brake torques per wheel) and `ctrl` (phase, tumbles, contacts, normal force). The plot shows the three wheels' speeds.
- **Model:** BBRemotes [`apps/models/BoxDroid`](https://github.com/bjoerngiesler/BBRemotes/tree/main/apps/models/BoxDroid), the default size (0.55 m, 71.5 mm radius; its `make_model.py` makes other sizes). Its orientation joints (yaw, roll, pitch) can't show a tumble sideways -- roll 90 degrees is their singularity -- so the `pose` channels give the orientation reduced by the cube's symmetry: of the 24 orientations that look the same, the one with the face nearest the top up. The flywheels aren't drawn for that reason.

It says it's a droid of unknown type (none of BBRTypes' fits) with the model `BoxDroid`. Flat floor only: the obstacle course draws, but doesn't tip it.

## Droids as plugins

A droid is a shared library in `droids/` (`do.dylib`, `bb8.dylib`, `boxdroid.dylib`; `.so` on Linux) with a plain C interface, [`include/BBSimPlugin.h`](include/BBSimPlugin.h). It declares the droid's inputs with their default mixes, its parameters (firmware, physics, simulator controls), its telemetry channels, the panel's readouts and plot, and functions to create, reset, step and read a simulation. An instance is self-contained -- no globals, no clock, no threads -- so it is deterministic and as many can run side by side as there are cores.

The simulator itself knows no droid: Monaco, the transports, the 3D view, the obstacle course and the keyboard are its part, the rest comes from the plugin. A new droid is a new plugin: its simulation, plus a table of inputs, parameters and channels (see [`plugins/do/DOPlugin.cpp`](plugins/do/DOPlugin.cpp) and [`plugins/bb8/BB8Plugin.cpp`](plugins/bb8/BB8Plugin.cpp); [`core/PluginSupport.h`](core/PluginSupport.h) has helpers). `--droid <file>` loads one from anywhere.

Because the interface is plain C, other languages can load the plugins directly, e.g. Python with `ctypes`, for an optimizer such as scipy or CMA-ES.

## Batch runs and tuning

`bbr_simrun` runs a plugin without window, remote or real time: scripted inputs in, channels out as CSV.

```
./bbr_simrun bb8 --list                                    # inputs, parameters (defaults, ranges), channels
./bbr_simrun bb8 --inputs drive.csv --set roll_kd=0.5 --channels base.speed,base.roll,body.roll_load -o run.csv
./bbr_simrun do --params physics_do.txt --inputs drive.csv --course
```

The inputs file has a header `t,<input>,...` (and optionally `drive` with 0/1) and one row per change, with the values the remote's mixes give. That is also the format for replaying what a remote sent to the real droid, to compare the simulation with its recorded telemetry -- the channels have the droid's names.

**D-O's look-goal head solve (experiment, not in the firmware).** D-O's head chain is pitch, then heading, then roll, so with the head turned aside the pitch servo no longer nods the head: at 60 deg heading half of a nod comes out as a roll, at 90 deg all of it. With `head_look` (head group, off by default) the head stick and the free animation say where the head looks (heading, a nod about the head's own sideways axis, a roll about its line of sight), and the plugin solves that into the three servos. Nod and roll shrink where the pitch and roll ranges run out, and fade out from `head_look_fade` (70 deg) towards 90 deg heading, where the chain can't nod at all. A 20 deg nod is kept fully up to about 70 deg heading (19 deg), 10 deg at 75, 4 at 80. Readout "Head pitch / heading / roll" shows the servo goals.

**D-O's autotune.** The firmware's autotune ([`DODroid/src/DOAutotune.cpp`](../DODroid/src/DOAutotune.cpp), plain C++, compiled into the D-O plugin) runs against the simulation: *Autotune* in the Drive panel (Station, Ground: wheel loop, Ground: balance, or All three; parameter `autotune` 0-4 for `bbr_simrun`). It drives the droid itself in velocity mode, holds the body in the station for the station phase, and sets the droid down standing before the ground phases. Its trial and final values go into the droid parameters (Droid parameters tab), its progress into the panel, its log to the console. Reset starts it again, Off or Drive off stops it. All three take about 8 minutes of simulated time: Speed 10x. Headless: `./bbr_simrun do --set autotune=4 --seconds 600`.

**BB-8's autotune.** The same for BB-8 ([`BB8Droid/src/BB8Autotune.cpp`](../BB8Droid/src/BB8Autotune.cpp), compiled into the BB-8 plugin): *Autotune* in the Drive panel (Drive loop, Balance, Roll, All three, and the two with feedforward below; parameter `autotune` 0-6). The drive loop raises the drive speed kp until the motor chatters, then ki until BB-8 rocks or swings more; each result is 0.6 of its limit. Balance searches balance kp / kd for the least swing after the speed ramps, as long as BB-8 still reaches *Autotune: speed share* of the goal speed (`autotune_speed`, default 0.8): the balance kp trades swing for speed, so that share is the builder's choice (sim defaults: kp 12 / 25 / 52 give 94 / 82 / 66 % of the speed and 18 / 10 / 3 deg of swing). The ramp stays as it is: without feedforward BB-8 saturates at about 0.6 m/s^2 over the ground (ramp 800 / 1200 / 3000: 0.51 / 0.59 / 0.63), a faster ramp mostly adds swing. Roll searches roll kp / ki / kd for the fastest settling of 8 degree roll steps, standing, within overshoot, servo load and residual limits. Both searches also find their way back from values outside the limits. All three take about 6 minutes of simulated time; from the firmware defaults the sim gives drive kp 0.111 ki 0.58, balance kp 30 kd 0.2, roll kp 0.62 ki 0.4 kd 0.4. Headless: `./bbr_simrun bb8 --set autotune=4 --seconds 450`.

*Balance + feedforward* (5) and *All three + feedforward* (6) tune the balance with the experiment options lean feedforward and S-curve (`balFFAccel`, `balFFSpeed`, `driveJerk`; not in BB-8's firmware yet): first a lean fit from trials at a constant 500 mm/s^2 ramp (lean = ka * a + kv * v, over the ground), then ramp levels from 800 mm/s^2 up, at each balance kp / kd and the jerk, for the least swing within the speed share, a lean limit of 28 deg and a dome magnet load limit (0.6 g, half of what the model's magnets hold), as long as BB-8 still follows the ramp. The dome load is estimated as on the droid, from the encoder, gyro, IMU pitch and dome pitch, (a cos h + L h'')/g - sin h with h the dome's tilt; it reads up to ~10 % below the simulator's true value. With the feedforward the balance kp no longer costs speed. From the firmware defaults: lean 9.4 deg per m/s^2 and 8.8 deg per m/s, accel 1200 (also for braking), jerk 3200, balance kp 39: swing after the ramps 2.3 instead of 9.7 deg, 96 instead of 85 % of the goal speed, 0.80 instead of 0.59 m/s^2, dome load about the same (0.35 g). About 8 minutes for all three: `--set autotune=6 --seconds 700`.

`build/bb8_robustness` is BB8Droid's roll stability sweep ([`BB8Droid/sim/README.md`](../BB8Droid/sim/README.md), section 3.7) on the plugin: 594 runs per parameter set over speeds, mass variants and disturbances, on all cores -- about 3 s, where the browser version takes about 40 s. Its source ([`tools/bb8_robustness.cpp`](tools/bb8_robustness.cpp)) is an example of tuning code against the plugin interface.

## The simulation

The simulator doesn't use a physics engine such as MuJoCo, Bullet or ODE. The droids' cores are models made for them, with the equations of motion derived by hand and written out directly. D-O's ([`plugins/do/DOSim.cpp`](plugins/do/DOSim.cpp), about 250 lines) is that of a two-wheeled self-balancing droid:

- **Pitch:** a planar model with 3 degrees of freedom: the wheel's position (rolling without slip), the chassis as a pendulum below the axle, and the neck with the head above it and the optional counterweight below. The Physics tab takes head and counterweight as a builder can weigh and measure them (section "Head and counterweight": head mass, its m*d above the axle and inertia; counterweight mass and distance below the axle, mass 0 for droids without one); the simulation uses their sum. The defaults reproduce the earlier assumption, a balanced head, and are placeholders until measured. Measuring: drive off, sweep the neck slowly and record the IMU pitch -- the pitch per neck angle gives the head's net unbalance relative to the chassis pendulum. The equations of motion are solved in closed form and integrated with RK4 at 1 ms.
- **Yaw:** one more degree of freedom, from the difference of the wheel torques, against scrub friction.
- **Actuators:** the drive motors with a linear torque-speed curve (stall torque, no-load speed, PWM deadband); the neck servo as a position controller limited by its torque-speed curve; the head servos (pitch, heading, roll) follow their goals with a bandwidth and a speed limit.
- **Ground:** rolling resistance with a viscous and a constant part (floors: smooth, office carpet, living-room carpet; Physics tab), and the slope along the droid's heading at the wheel's contact point.
- **Obstacle course** ([`core/Course.cpp`](core/Course.cpp); Drive tab, or `--course`): slalom, ramps at 5 / 10 / 12.5 / 15 % and a seesaw that tips under the droid's weight.
- **Firmware:** DODroid's control loop as on the droid: balancing, wheel speed PIDs, auto position, head animation, with LibBB's PID controller and filters and quantized encoders.

Masses and geometry come from the CAD (JamesB D-OEvo V3) where possible; inertias and friction are estimates (see [`plugins/do/DOSim.h`](plugins/do/DOSim.h) and the Physics tab). They are the parameters that sim2real is meant to fit.

BB-8's ([`plugins/bb8/BB8Sim.cpp`](plugins/bb8/BB8Sim.cpp)) is a port of the BB-8 browser simulation's core ([`BB8Droid/sim/sim.js`](../BB8Droid/sim/sim.js), whose README explains the model and the findings from it):

- **Pitch and roll:** two planar models with 3 degrees of freedom each: the sphere's position (rolling without slip), the pendulum below the sphere's centre, the head above it. Integrated with RK4 at 1 ms.
- **Cornering:** the yaw rate from the axle's lean, the centrifugal force in the roll plane.
- **Actuators:** the drive motor with a linear torque-speed curve; the roll and dome servos as Dynamixel profiles (velocity and acceleration limits) plus a position loop limited by the torque-speed curve. The shear the dome's magnets must hold.
- **Ground:** rolling resistance (floors as for D-O, with values for the sphere), a global incline, and the obstacle course's slope at the contact point, in both planes.
- **Firmware:** BB8Droid's control loop: balancing, drive speed PID, roll controller with feedforward, speed-scheduled damping, I bleed and input shaper, auto position, dome compensation and animation.

### Compared with a general physics engine (MuJoCo)

What the model leaves out:

- **Each droid is its own model.** The droid is in the equations, not in a model file: another droid (R2-D2, say) needs its own equations, in its own plugin. The URDF model is only drawn; the physics doesn't read masses or geometry from it, so the two can drift apart.
- **No contacts.** The wheel is always on the ground and never slips: no wheelspin when accelerating hard or on a steep ramp, no lifting off, no collisions with obstacles, walls or the floor. Tipping over sideways is computed as a limit (lateral acceleration against track width and centre of gravity), not simulated.
- **The planes are separate.** D-O has no roll, turning doesn't feed back into balancing, and only the slope along the heading counts; BB-8's pitch and roll planes are decoupled, coupled only through cornering.
- **One-way effects:** the head servos move the drawing but not the droid's centre of gravity, and don't push back on the body; the droid tips the seesaw, but the seesaw only acts on the droid through its slope.
- **Fixed-step explicit integration**, which is fine for this smooth model; stiff contacts, as in a general engine, would need an implicit integrator and a constraint solver, as MuJoCo has.

What it does better:

- **Small and transparent:** a handful of physically meaningful parameters, each in plain sight, which is what fitting the model to the real droid needs.
- **Fast and deterministic**, with no dependencies, and the same results on every machine (`make check` relies on that).
- **The firmware is in the loop:** the droid's own control code, timing and quantization, not an idealised controller.

For droids with more complicated contact, such as R2-D2 (three legs, casters), or to go beyond BB-8's decoupled planes, a general engine like MuJoCo would pay off: as a plugin, with the firmware replica and the Monaco side as they are.

### BoxDroid: a rigid body with contacts

BoxDroid can't be done in planes: it tumbles, lands, slides and balances on corners. Its core ([`plugins/boxdroid/BoxSim.cpp`](plugins/boxdroid/BoxSim.cpp)) is still its own model, but a 3D one with contacts:

- **Body and flywheels:** a rigid body (position, quaternion) with three flywheels on its axes; motor and brake are internal torques between wheel and body (the Cubli equations of motion). Mass properties from the parts: shell, wheels off centre, battery block.
- **Contact:** a cube with rounded edges is a smaller cube plus a sphere, so on a flat floor its corner spheres are the exact contacts; a grid of spheres on each face (`faceGrid`) adds the support a face lying flat has. Each is a spring-damper with stick-slip friction (a tangential spring that slips at mu times the normal force). Semi-implicit Euler, 4 sub-steps per 1 ms.
- **Actuators:** motors torque-limited down to zero at their no-load speed; brakes as friction clutches up to their torque, with optional pressure lag and dead time.
- **Controller (1 kHz):** the MuJoCo study's tumble, twist, corner balance and waddle controllers.

Checked against the MuJoCo study ([`BoxDroid/sim`](../BoxDroid/sim), [`doc/simulation-results.md`](../BoxDroid/doc/simulation-results.md)) by `build/boxsim_check -v`:

| | BoxSim | MuJoCo |
|---|---|---|
| Tumble threshold, 150 / 600 Nm brake | 2045 / 1771 rpm | 2055 / 1771 rpm |
| Twist at 1600 rpm, mu 0.9 / 0.3 | 41.6 / 160 deg | 43.2 / 138 deg |
| Six tumbles (3 forward, 3 left) | 1.03 / 1.03 m | 1.03 / 1.03 m |
| Corner balance with pushes, max tilt | 2.1 deg | 3.6 deg |
| Waddle, 3 cycles | 14.6 cm forward, 0.5 cm sideways, -1.8 deg | 21.4 cm, -4.2 cm, +1.1 deg |

Where they differ:
- **Twist at low friction:** MuJoCo's default friction cone is a pyramid, which gives only mu/sqrt(2) when the contacts slip diagonally, as in a twist; BoxSim's is round.
- **Waddle:** the study's controller doesn't do what it says. Its 0.1 s delay between the tilt wheel's brake and the yaw wheel's has no effect: `hold()` brakes the waiting wheel at full torque at once. BoxSim brakes both together as well (`waddle_delay` 0); with 0.1 s, the box lands before it yaws and slides about 5 cm sideways per cycle.
- **Wheels running between moves** (`idle_rpm`): their momentum h turns the box as it tumbles (gyroscopic torque, w x h, which the equations of motion include): at 800 rpm a tumble veers ~6 degrees, from 1500 rpm on it goes 20-40 degrees off or fails, and balancing on an edge falls. So a move spins the wheels it doesn't use down first (the motors, 1-3 s), then braked. With three single wheels this saves little: a tumble the way the idle spin already points takes 4.9 s instead of 7.2 (1500 rpm), the other way 9.1 s (the wheel must reverse), a twist 5.2 s instead of 3.3. Counter-rotating wheel pairs would cancel h and keep the gain.
- **Respin** (`respin`, on by default; not in the MuJoCo comparisons): once the box is past the top (`respin_angle`, 45 degrees), the tumble wheel spins up again the same way. Its axis is still along the tumble axis, so no gyroscopic torque, and after the tumble it's in place for the next one the same way, which then needs only the brake: 6 tumbles with the stick held take 33 s instead of 43 (5.7 instead of 4.3 m/min); stronger motors gain more (12 Nm: 6.1 m/min without respin). The reaction slows the fall: the landing force drops by about 20 %, but at 6 Nm the rock back onto the trailing edge stays (16 degrees); with 20 Nm motors starting at 20 degrees it's gone, and starting at 0 stops the tumble before the edge.
- **Landing force:** about 8.8 kN at the default contact stiffness, against MuJoCo's 2.9 kN; it scales with the stiffness, which MuJoCo's soft contacts keep much lower. It isn't measured on a real box yet.

## Checks

`make check` runs scripted inputs through the droids' cores and compares them with what the browser simulations' cores (copies in [`reference/`](reference/)) give for the same inputs: D-O on flat ground and over the obstacle course ([`test/expected.csv`](test/expected.csv), [`test/expected_course.csv`](test/expected_course.csv)), BB-8 on flat ground, in auto position with the input shaper, the shear limiter and an incline, and over the obstacle course (`test/expected_bb8*.csv`), and BB-8's robustness sweep line for line ([`test/expected_bb8_robustness.txt`](test/expected_bb8_robustness.txt)). BoxDroid's core against the MuJoCo study's results (`build/boxsim_check`, see above). It checks the plugins' parameter names, then lets Monaco Deck (headless) pair with and drive the simulator (headless) over loopback, as D-O, BB-8 and BoxDroid. `make reference` regenerates the expected files from `reference/*.js` (with jsc on macOS, or node).

These checks show that the C++ ports compute what the browser simulations compute. They don't show that either matches the firmware: both replicate its control loops. The next step for that is compiling the firmware's own controller code into the plugins.
