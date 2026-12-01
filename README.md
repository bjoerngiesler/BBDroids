# BBRemotes Simulator

A simulated D-O that remotes and the Transmitter app pair with like with the real droid. It is a Monaco receiver with D-O's inputs and default mixes (as NewDODroid), driving a port of the browser simulation's physics and firmware replica, drawn with the Transmitter's 3D view.

Compared with the browser simulation plus `monaco_simbridge`, there is nothing in between: no second program, no WebSocket, no browser that pauses the page when its window is hidden. The simulation runs on its own thread in real time (1 ms physics steps, firmware at 100 Hz), independent of the drawing.

```
make                      # needs SDL3: brew install sdl3 / dnf install SDL3-devel
./bbr_simulator           # remotes on Wi-Fi (UDP on the LAN)
./bbr_simulator --ble     # remotes or a handheld on Bluetooth LE
./bbr_simulator --sat /dev/cu.usbmodem2101 --sat-bridge xbee --sat-channel 26   # through a Monaco remote as the bridge
./bbr_simulator --help    # all options (e.g. --tab droid opens the parameters)
```

Then search for **"DOSim"** from a remote or the Transmitter app and pair. The pairing and the mixes a remote sets are kept, per transport, in the app's settings folder (`--data-dir` for another one).

- **Driving:** while a remote sends, it drives (the panel says "Remote drives" with the packet rate); otherwise the keyboard: W/S drive, A/D turn, Q/E neck lean. Space pauses, R resets.
- **Panel:** drive on/off, drive mode (velocity, position, auto position), slow motion, camera follow; the droid's state (mode, speeds, pitch, neck servo, PWM, yaw rate, lateral acceleration) and a plot of the speed over the last 10 s.
- **Telemetry:** speed, pitch, heading and drive mode go back to the remote at 25 Hz, as from the droid.
- **Mappings:** the Transmitter's Mappings tab (or a remote's mix editing) works on the simulator's mixes like on the droid's.
- **Droid parameters** (tab of the same name): the D-O firmware's parameters (NewDODroid's DOParams) -- speeds, controller gains, head animation (`fa_*`) -- in groups `drive`, `pid`, `head` and `fa`. A configurator sees and changes them over Monaco as on the droid (the Transmitter's Parameters tab), and "Save on droid" keeps them (`params_<group>.par`). Names as in the firmware; the five longer than the registry's 17 characters are shortened (`heading_range`, `heading_offset`, `fa_head_pitch_sp`, `fa_heading_turn`, `fa_anneal_time` -- see their help texts), a proposal for when NewDODroid moves to the registry. Parameters the simulation doesn't model (servo offsets and ranges, aerials) are there too, greyed out, so the list matches the droid.
- **Physics** (tab): masses, inertias, friction, motor and servo figures, sensor signs and a few firmware constants. Private to the simulator: not visible over Monaco. "Save" keeps them in `physics.txt`.
- **Telemetry:** besides base telemetry, 26 extended telemetry channels (groups `base`, `body`, `drive`, `head`, `ctrl`; ROS REP-103: x forward, y left, z up, radians, metres) that a configurator queries and subscribes to -- the Transmitter's Telemetry tab shows them. The simulator says it's a D-O type droid with the model `DO`.
- **Model:** the URDF model `DO` (`apps/models/DO`, a mock D-O of solid shapes), animated from the simulator's own telemetry channels through the model's bindings -- the same way the Transmitter animates it from the stream. `--urdf <file>` loads another URDF model, `--simple-model` the older built-in shapes, `--model <file>` an OBJ or STL file (unarticulated).

## The simulation

`src/DOSim.cpp` is a 1:1 port of the browser simulation's core, kept here as `reference/dosim.js` (from BBDroids `Arduino/DODroid/sim`): planar pitch model with wheel, chassis pendulum and neck (RK4, 1 ms), yaw from the wheel torque difference, and DODroid's control loop (balance, wheel speed PIDs, auto position, head animation) as in the firmware. The obstacle course is ported too (`src/Course.cpp`, from BBDroids `Arduino/BB8Droid/sim/course.js`: slalom, ramps at 5 / 10 / 12.5 / 15 %, a seesaw that tips under the droid; checkbox in the Drive tab, or `--course`); the droid feels the slope along its heading, as in the browser version. Beyond the browser version: floors with constant rolling resistance (smooth floor, office or living-room carpet, from the BB-8 simulation; Physics tab) and a model of the head servos (speed limit and bandwidth -- the browser version shows the firmware's head goals directly).

`make check` runs scripted inputs through both versions and compares them (`test/expected.csv` on flat ground, `test/expected_course.csv` straight over the obstacle course; made with `make reference` from `reference/dosim.js` and `reference/course.js`), then lets the Transmitter (headless) pair with and drive the simulator (headless) over loopback. When the browser version changes, copy the new `dosim.js` to `reference/`, run `make reference`, and port the change until `make check` passes.
