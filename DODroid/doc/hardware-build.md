# D-Ov2Evo: building the hardware

This page is the build order for D-Ov2Evo and the decisions to make before you print. Read the
[overview](overview.md) first, especially "D-Ov2Evo is not a beginner project".

## Build order

1. **Decide** on movable aerials, the head counterweight and the head material (below). They change what you print.
2. **Get the parts:** the [D-O BOM](../../Documentation/D-O/D-O%20BOM.pdf) lists everything.
3. **Print and assemble** the mechanics, folder by folder, following each folder's `Instructions.md` (see
   [Print files](#print-files)).
4. **Build the electronics:** [Building the power and main boards](electronics-build.md), with the first software
   test. Wiring and pins are in the [electronics reference](electronics-reference.md).
5. **Set up the servos:** [Servo setup](servo-setup.md) gives each Dynamixel its ID and speed. Do this before you
   connect them in a chain.
6. **Prepare the SD card** for the sounds: [Sounds](sounds.md).
7. **Flash the firmware:** [Building and flashing the software](building-and-flashing.md), for the droid, the head
   board (with movable aerials) and the remotes.
8. **Calibrate the motors** if yours differ from ours: [Calibrating the drive motors](motor-calibration.md).
9. **First start:** read the [FAQ](faq.md), then [Usage](usage.md) for the self-test, pairing and the drive modes.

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

## Movable aerials or not?

The firmware can move the three aerials at the back of D-O's head: they pull in as D-O accelerates forward and push
out as it drives backwards, and remote buttons can twitch them. They add some life, but from convention
experience not a lot. They also add weight: about 50 g, which on the long lever of the neck is very noticeable in the
droid's motion unless you add a head counterweight. And they add cost. For a simple build we suggest static aerials,
which come entirely from Michael's original files.

Movable aerials need 1.5 g nano servos, the head board (a QT Py ESP32-S2) and a few other parts, all in the BOM. If
you build them, either fill the base with about 2.5 kg of ballast or also build the head counterweight.

## Head counterweight or not?

The head counterweight needs an updated main frame, main bar and electronics holder. It makes D-O's motion much
easier to tune, especially (but not only) with movable aerials. The print files and rudimentary instructions are in
[v3 Head Counterweight](https://github.com/bjoerngiesler/D-Ov2Evo-STL/tree/main/v3%20Head%20Counterweight).

If you build without it, set `HEAD_COUNTERWEIGHT` to `false` in [include/DOConfig.h](../include/DOConfig.h) (see
[Parameters](parameters.md#compile-time-settings)).

## What material for the head?

Head and head box need the right balance between weight and strength: print them in the lightest material you can.
Treat the head cone as a wear part and carry spares.

Without a head counterweight, head and head box pretty much have to be LW-PLA, and movable aerials are out. To make
up for a heavier head you would need so much body counterweight that the motors risk overheating.

With a head counterweight you're freer. We'd still use the lightest sturdy material, such as ASA-CF (1.02 g/cm³)
rather than plain PETG or PLA, but you don't need LW-PLA. Unless you want the fully decked-out head with LEDs,
movable aerials and a speaker: in our tests no head counterweight was heavy enough for that in anything but LW-PLA.
