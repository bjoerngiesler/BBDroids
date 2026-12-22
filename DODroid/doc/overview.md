# D-Ov2Evo: overview

D-Ov2Evo is an evolution of [Michael Baddeley](https://www.patreon.com/c/mrbaddeley/posts)'s D-Ov2 design. It keeps
what makes D-Ov2 great:
* Eccentric Lazy Susan type printed drive wheels
* Rigid body-to-neck and neck-to-head linkage with direct servo coupling
* Lightweight head linkage and structure

...and adds:
* Fully software-controlled Dynamixel servos
* Encoder motors and a modern IMU for smooth, reliable driving
* Quick-change battery trays with 18650 cells
* Standardized electronics
* Software you can tune from the remote: every parameter can be changed live and saved on the droid

D-O stands on one wheel. Its body hangs below the axle, weighted like a roly-poly toy, so it stays upright even with
the motors off. The firmware keeps the body's pitch steady while it drives. How that works is in
[Control concept](control-concept.md).

## D-Ov2Evo is not a beginner project

**We mean it.**

D-O is small and cute but not an easy build, although we're trying to make it easier. You need at least:
* (A friend with) a well-calibrated printer that can print PLA+, PETG and TPU. A printer with an enclosure, so you can print ABS or ASA, is highly recommended.
* Some soldering skills. Our electronics come with the SMD parts soldered, but you solder the through-hole parts yourself. Problems from bad solder joints are very hard to debug remotely. [Adafruit has an excellent soldering tutorial.](https://learn.adafruit.com/adafruit-guide-excellent-soldering)
* Basic multimeter skills: checking connections ("buzzing through"), measuring voltage, resistance and current.
* Some experience flashing and testing Arduino code. We use [PlatformIO](https://platformio.org).
* Patience and frustration tolerance for testing and tuning your droid. The path is hard but the reward is great.

This project is run by two people with demanding day jobs, who sometimes like to tinker on non-D-O things. Tracking
down problems that come from missing skills takes time we then can't spend helping to tune your droid. So please
only take this on if you're confident about the skills above.

## Building

[Building the hardware](hardware-build.md) has the build order, where the print files are, and the decisions to make
before you print: movable aerials, head counterweight, head material.

## Parts list

The [D-O BOM](../../Documentation/D-O/D-O%20BOM.pdf) lists everything. Please tell us if a part is discontinued or
you know a better one. The [README](../README.md#hardware) lists the parts the firmware talks to.

## Where to find what

- The `Instructions.md` files in the print file folders: what to print, how, and the hardware for each step.
- The [video series](https://www.youtube.com/playlist?list=PLCz1VSq-ZZLTnMoo8uaHrsIGIxfJnvAiQ) on YouTube follows the build, the electronics and the tuning.
- These pages are the reference: background, drawings, connections. See the [DODroid README](../README.md#documentation).
- Questions: the [discussions](https://github.com/bjoerngiesler/BBDroids/discussions) here on GitHub, or the [Bavarian Builders' Discord](https://discord.gg/wAAEFpsfps). Please read the [FAQ](faq.md) first.
- Software bugs and feature requests (only those): [issues](https://github.com/bjoerngiesler/BBDroids/issues).
- If all else fails: bavarianbuilders@bavarianbuilders.net.

We're two people doing this in our rare spare time, so please cut us a bit of slack on reply times.

## Battery safety

D-Ov2Evo runs on four 18650 cells in two 2-cell packs (4S, 13 to 16.8 V). These are Li-ion cells with high energy
density, not LiPos. The packs have no protection circuit of their own; the droid's hardware and software protect them:

1. The power board has an INA219 voltage and current sensor. If the voltage stays below 13.0 V (3.25 V per cell) for one second, the firmware locks the droid until a restart: drive and head servos off, the neck servo keeps holding so the head doesn't drop. Every 5 seconds it says "Voltage too low". The radio keeps running, so the remote shows the battery error. Below 13.6 V the remote already shows the battery as degraded.
2. At start the self-test refuses to run the droid below 12 V or above 17 V.
3. 18650 cells are safe down to about 2.5 V per cell (10 V for the pack); this depends on the cell. The Arduino starts to brown out at about 12 V.
4. The fuse holder on the power board protects against overcurrent.
