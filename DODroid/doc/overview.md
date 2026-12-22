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

## Print files

D-Ov2Evo is a **delta build** on top of Michael Baddeley's D-Ov2. The original print files come with
[Michael's Patreon](https://www.patreon.com/c/mrbaddeley): you need at least the Dedicated Supporters tier, which
gives you the `EarlyBird` folder. The original files are in its `D-Ov2` folder.

Our changes are in [D-Ov2Evo-STL](https://github.com/bjoerngiesler/D-Ov2Evo-STL) on GitHub. Michael has allowed us
to publish them there as long as they don't contain the full model. The repository copies Michael's folder
structure (`MainFrame`, `LazySusans`, `HeadBox` and so on), and each folder has an `Instructions.md`. Read it before
each step of the build. It tells you:
* which files to take from Michael's folder ("original files") and which from ours ("modified files"),
* how to print them: supports, material, orientation,
* how to assemble the parts. Not every `Instructions.md` has this yet; each step only has a few parts, and they only fit together one way.

If you improve a part, please send us a pull request on that repository.

### Movable aerials or not?

The firmware can move the three aerials at the back of D-O's head: they pull in as D-O accelerates forward and push
out as it drives backwards, and remote buttons can twitch them. They add some life, but from convention
experience not a lot. They also add weight: about 50 g, which on the long lever of the neck is very noticeable in the
droid's motion unless you add a head counterweight. And they add cost. For a simple build we suggest static aerials,
which come entirely from Michael's original files.

Movable aerials need 1.5 g nano servos, the head board (a QT Py ESP32-S2) and a few other parts, all in the BOM. If
you build them, either fill the base with about 2.5 kg of ballast or also build the head counterweight.

### Head counterweight or not?

The head counterweight needs an updated main frame, main bar and electronics holder. It makes D-O's motion much
easier to tune, especially (but not only) with movable aerials. The print files and rudimentary instructions are in
[v3 Head Counterweight](https://github.com/bjoerngiesler/D-Ov2Evo-STL/tree/main/v3%20Head%20Counterweight).

If you build without it, set `HEAD_COUNTERWEIGHT` to `false` in [include/DOConfig.h](../include/DOConfig.h) (see
[Parameters](parameters.md#compile-time-settings)).

### What material for the head?

Head and head box need the right balance between weight and strength: print them in the lightest material you can.
Treat the head cone as a wear part and carry spares.

Without a head counterweight, head and head box pretty much have to be LW-PLA, and movable aerials are out. To make
up for a heavier head you would need so much body counterweight that the motors risk overheating.

With a head counterweight you're freer. We'd still use the lightest sturdy material, such as ASA-CF (1.02 g/cm³)
rather than plain PETG or PLA, but you don't need LW-PLA. Unless you want the fully decked-out head with LEDs,
movable aerials and a speaker: in our tests no head counterweight was heavy enough for that in anything but LW-PLA.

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
