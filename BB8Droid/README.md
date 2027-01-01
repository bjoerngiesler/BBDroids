# BB8Droid: Arduino Software for BB-8

**Work in progress, not tested on the droid yet.** This firmware is for our own BB-8 drive system, which isn't for
sale, so it's probably of little use to other builders for now.

- Runs on an Arduino MKR WiFi 1010 with encoder motors and Dynamixel servos, like [DODroid](../DODroid/README.md).
- Remote control with the Monaco Remotes from [BBRemotes](https://github.com/bjoerngiesler/BBRemotes), over XBee. Parameters can be changed from the remote and are stored on the droid.
- Two builds: `mkrwifi1010` (default) talks to the remotes over XBee, `mkrwifi1010_wifi` uses Monaco over UDP on the MKR's Wi-Fi instead. Both have a Wi-Fi console and firmware updates over Wi-Fi, so BB-8 can be worked on with the ball closed (see [doc/console.md](doc/console.md#wifi); not yet tested on BB-8).
- On an E-stop BB-8 freezes: drive and balance control off, motor braked, servos holding (console: `bb8 estop [reset]`).
- Autotune for the drive speed loop, the balance and the body roll controller (console `bb8 autotune`, [doc/console.md](doc/console.md#bb8)); the same code runs in the Simulator (BB-8, Autotune in the Drive panel). Not yet tested on BB-8.
- How the controllers work together, and what adds up to the dome's motion: [doc/control-concept.md](doc/control-concept.md).
- Console commands: [doc/console.md](doc/console.md).
- [sim/](sim/README.md) holds the drive simulation and controller tuning work, done entirely in simulation.

Building: like D-O's, see [Building and flashing](../DODroid/doc/building-and-flashing.md), but open the `BB8Droid`
folder. It needs its own `bbr_password.txt` next to `platformio.ini`. `../Utilities/patch_libs.py` trims two libraries before each build (see the script).
