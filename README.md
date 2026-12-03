# BBRemotes Simulator

A simulated D-O that remotes and Monaco Deck pair with like with the real droid. It is a Monaco receiver with D-O's inputs, default mixes and parameters (as NewDODroid), driving its own physics model of D-O and a replica of the firmware's control loop, drawn with Monaco Deck's 3D view.

The simulation runs on its own thread in real time (1 ms physics steps, firmware at 100 Hz), independent of the drawing.

```
make                      # needs SDL3: brew install sdl3 / dnf install SDL3-devel
./bbr_simulator           # remotes on Wi-Fi (UDP on the LAN)
./bbr_simulator --ble     # remotes or a handheld on Bluetooth LE
./bbr_simulator --sat /dev/cu.usbmodem2101 --sat-bridge xbee --sat-channel 26   # through a Monaco remote as the bridge
./bbr_simulator --help    # all options (e.g. --tab droid opens the parameters)
```

Then search for **"DOSim"** from a remote or Monaco Deck and pair. The pairing and the mixes a remote sets are kept, per transport, in the app's settings folder (`--data-dir` for another one).

- **Driving:** while a remote sends, it drives (the panel says "Remote drives" with the packet rate); otherwise the keyboard: W/S drive, A/D turn, Q/E neck lean. Space pauses, R resets.
- **Panel:** drive on/off, drive mode (velocity, position, auto position), slow motion, camera follow; the droid's state (mode, speeds, pitch, neck servo, PWM, yaw rate, lateral acceleration) and a plot of the speed over the last 10 s.
- **Telemetry:** speed, pitch, heading and drive mode go back to the remote at 25 Hz, as from the droid.
- **Mappings:** Monaco Deck's Mappings tab (or a remote's mix editing) works on the simulator's mixes like on the droid's.
- **Droid parameters** (tab of the same name): the D-O firmware's parameters (NewDODroid's DOParams) -- speeds, controller gains, head animation (`fa_*`) -- in groups `drive`, `pid`, `head` and `fa`. A configurator sees and changes them over Monaco as on the droid (Monaco Deck's Parameters tab), and "Save on droid" keeps them (`params_<group>.par`). Names as in the firmware; the five longer than the registry's 17 characters are shortened (`heading_range`, `heading_offset`, `fa_head_pitch_sp`, `fa_heading_turn`, `fa_anneal_time` -- see their help texts), a proposal for when NewDODroid moves to the registry. Parameters the simulation doesn't model (servo offsets and ranges, aerials) are there too, greyed out, so the list matches the droid.
- **Physics** (tab): masses, inertias, friction, motor and servo figures, sensor signs and a few firmware constants. Private to the simulator: not visible over Monaco. "Save" keeps them in `physics.txt`.
- **Telemetry:** besides base telemetry, 26 extended telemetry channels (groups `base`, `body`, `drive`, `head`, `ctrl`; ROS REP-103: x forward, y left, z up, radians, metres) that a configurator queries and subscribes to -- Monaco Deck's Telemetry tab shows them. The simulator says it's a D-O type droid with the model `DO`.
- **Model:** the URDF model `DO` (`apps/models/DO`, a mock D-O of solid shapes), animated from the simulator's own telemetry channels through the model's bindings -- the same way Monaco Deck animates it from the stream. `--urdf <file>` loads another URDF model, `--simple-model` the older built-in shapes, `--model <file>` an OBJ or STL file (unarticulated).

## The simulation

The simulator doesn't use a physics engine such as MuJoCo, Bullet or ODE. Its core (`src/DOSim.cpp`, about 250 lines) is a model made for D-O: the equations of motion of a two-wheeled self-balancing droid, derived by hand and written out directly.

- **Pitch:** a planar model with 3 degrees of freedom: the wheel's position (rolling without slip), the chassis as a pendulum below the axle, and the neck with the head above it. The equations of motion are solved in closed form and integrated with RK4 at 1 ms.
- **Yaw:** one more degree of freedom, from the difference of the wheel torques, against scrub friction.
- **Actuators:** the drive motors with a linear torque-speed curve (stall torque, no-load speed, PWM deadband); the neck servo as a position controller limited by its torque-speed curve; the head servos (pitch, heading, roll) follow their goals with a bandwidth and a speed limit.
- **Ground:** rolling resistance with a viscous and a constant part (floors: smooth, office carpet, living-room carpet; Physics tab), and the slope along the droid's heading at the wheel's contact point.
- **Obstacle course** (`src/Course.cpp`; Drive tab, or `--course`): slalom, ramps at 5 / 10 / 12.5 / 15 % and a seesaw that tips under the droid's weight.
- **Firmware:** DODroid's control loop as on the droid: balancing, wheel speed PIDs, auto position, head animation, with LibBB's PID controller and filters and quantized encoders.

Masses and geometry come from the CAD (JamesB D-OEvo V3) where possible; inertias and friction are estimates (see `src/DOSim.h` and the Physics tab). They are the parameters that sim2real is meant to fit.

### Compared with a general physics engine (MuJoCo)

What the model leaves out:

- **It is D-O only.** The droid is in the equations, not in a model file: another droid (BB-8, R2-D2) needs its own equations. The URDF model is only drawn; the physics doesn't read masses or geometry from it, so the two can drift apart.
- **No contacts.** The wheel is always on the ground and never slips: no wheelspin when accelerating hard or on a steep ramp, no lifting off, no collisions with obstacles, walls or the floor. Tipping over sideways is computed as a limit (lateral acceleration against track width and centre of gravity), not simulated.
- **Pitch and yaw are separate.** There is no roll, turning doesn't feed back into balancing, and only the slope along the heading counts: the sideways slope is ignored.
- **One-way effects:** the head servos move the drawing but not the droid's centre of gravity, and don't push back on the body; the droid tips the seesaw, but the seesaw only acts on the droid through its slope.
- **Fixed-step explicit integration**, which is fine for this smooth model; stiff contacts, as in a general engine, would need an implicit integrator and a constraint solver, as MuJoCo has.

What it does better:

- **Small and transparent:** a handful of physically meaningful parameters, each in plain sight, which is what fitting the model to the real droid needs.
- **Fast and deterministic**, with no dependencies, and the same results on every machine (`make check` relies on that).
- **The firmware is in the loop:** the droid's own control code, timing and quantization, not an idealised controller.

For droids with more complicated contact, such as BB-8 (a ball with a drive inside) or R2-D2 (three legs, casters), a general engine like MuJoCo would pay off: the firmware replica and the Monaco side could stay, with the physics underneath swapped.

`make check` runs scripted inputs through the simulation and compares them with recorded runs (`test/expected.csv` on flat ground, `test/expected_course.csv` straight over the obstacle course), then lets Monaco Deck (headless) pair with and drive the simulator (headless) over loopback.
