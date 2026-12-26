# BB8Droid: Arduino Software for BB-8

**Work in progress, not tested on the droid yet.** This firmware is for our own BB-8 drive system, which isn't for
sale, so it's probably of little use to other builders for now.

- Runs on an Arduino MKR WiFi 1010 with encoder motors and Dynamixel servos, like [DODroid](../DODroid/README.md).
- Remote control with the Monaco Remotes from [BBRemotes](https://github.com/bjoerngiesler/BBRemotes), over XBee. Parameters can be changed from the remote and are stored on the droid.
- On an E-stop BB-8 freezes: drive and balance control off, motor braked, servos holding (console: `bb8 estop [reset]`).
- How the controllers work together, and what adds up to the dome's motion: [doc/control-concept.md](doc/control-concept.md).
- Console commands: [doc/console.md](doc/console.md).
- [sim/](sim/README.md) holds the drive simulation and controller tuning work, done entirely in simulation.

Building: like D-O's, see [Building and flashing](../DODroid/doc/building-and-flashing.md), but open the `BB8Droid`
folder. It needs its own `bbr_password.txt` next to `platformio.ini`.
