# BBDroids

Code for BBDroids, the Bavarian Droid Builders' Droid Control System, currently for BB-8 and D-O. You can call this an "operating system" if you like. Please refer to [the Wiki](https://github.com/bjoerngiesler/BB8/wiki) for reference and documentation.

Hardware concept, layout and realization by Felix Beyer, software concept and realization by Björn Giesler.

*Please note that this is work in progress.*

You will find code of varying maturity here. Please refer to the following table.

| Code       | Maturity | Star Wars Droid | Comments |
|------------|----------|-----------------|----------|
| DODroid    | High     | D-O             | The D-O firmware (called NewDODroid for a while). Well tested and up to date. BOM and hardware available. Documentation in [DODroid/doc](DODroid/doc/README.md). |
| MouseDroid | High     | MSE-6           | This is a very simple droid: Throttle, steering, sound. Well tested and up to date. BOM available. |
| BB8Droid   | Low      | BB-8            | Current work in progress. Probably useless for others because at the moment specialized to our own drive system, which isn't for sale. |
| BoxDroid   | Concept  | (none)          | A cube that tumbles on flywheels and brakes (the Cubli principle): concept, MuJoCo studies, a simulation in Simulator. No hardware or firmware yet. |
| K2Droid    | Low      | K-2              | Scratch pad for ideas for a K-2 bust.                                                                                                  |
| Simulator  | Medium   | n/a             | [Monaco Simulator](Simulator/README.md): D-O, BB-8 and BoxDroid simulated, with their firmware's control loops; remotes and Monaco Deck pair with them like with the real droids. Builds against [BBRemotes](https://github.com/bjoerngiesler/BBRemotes). Packages: Actions, Simulator run, Artifacts. |
| Attic      | n/a      | n/a             | Retired code: the old D-O firmware `DODroid` (superseded by the current [DODroid](DODroid/README.md), see [Converting from the old DODroid firmware](DODroid/doc/converting-from-old-dodroid.md)) and the old remote firmware `Remote` (superseded by [BBRemotes](https://github.com/bjoerngiesler/BBRemotes)). |

*Work on BB-8 is on hold until D-O software is finished, at which point the improvements will be ported over.*

*If you want to base your own build off of BBDroids, I would suggest to hold off until work on D-O and BB-8 is (mostly) finished and some cleanup work has been done.*

*Watch this space for official releases!*

## Where to get support

* [Discord server](https://discord.gg/wAAEFpsfps)
* [Facebook group](https://fb.me/g/F03MIWsuE/jJoWm4zk) Please note that we are slowly phasing out Facebook usage.

## D-Ov2Evo Electronics Kit Info Collection

If you have just received your D-Ov2Evo electonics kit, these pages will help you get started.

* [Software: Install tools, build, upload](https://github.com/bjoerngiesler/BBDroids/wiki/01-General:-Building-and-installing-the-software)
* [Remotes: Build howto](https://github.com/bjoerngiesler/BBDroids/wiki/11-Remotes:-Building-the-Hardware)
* [D-Ov2Evo droid: Electronics build howto](https://github.com/bjoerngiesler/BBDroids/wiki/21-D%E2%80%90Ov2Evo:-Power-and-Main-PCBs-Build-Instructions)
* [D-Ov2Evo droid: Hardware build howto](https://github.com/bjoerngiesler/BBDroids/wiki/25-D%E2%80%90Ov2Evo:-Usage)

Please also refer to the documentation collection on the Wiki page: https://github.com/bjoerngiesler/BBDroids/wiki/91-Individual-Droid:-D%E2%80%90Ov2Evo

## About

The project started with the plan to build a RC BB-8 replica, and has since evolved to a general-purpose remote control, a slightly less general-purpose droid control board, and a very much general-purpose software system and architecture. It can be used to realize and control almost arbitrary droids, e.g. BB-8, R2-D2, B2EMO, and many others, although this repository currently contains complete applications for only D-O and BB-8.

From an end-user perspective, the most important aspect are the two remotes used to control the droid, now called the Monaco Control System and described here: https://github.com/bjoerngiesler/BBDroids/wiki/11-Monaco-Control-System

Electronically, the system is built on the basis of Arduinos. Currently, it is using ESP32s in the remotes and a MKR Wifi 1010 in the droid body. Communication between remotes and droid is done via XBee, although the remote hardware also supports ESPnow and the software will soon follow suit.

All three components (two remotes and mainboard) offer command line consoles for deep introspection into system health, setting parameters, stopping and restarting subsystems, etc. The consoles can be accessed via serial port (directly accessible on the remotes) or alternatively via a TCP connection. For this purpose all three components can join infrastructure networks or (default) open their own individual access points, which are identifiable via MAC addresses so they will not clash even in crowded convention situations.

## Droid Control Board

The droid control bord uses an Arduino MKR Wifi 1010 plus a Dynamixel shield for servo control. Connected peripherals are:

- an XBee module (slot on the board)
- a DFPlayer Mini (slot on the board)
- two connectors for H-bridge motor drivers and differential motor encoders
- two STEMMA/QWIIC standard connectors for i2c modules
- one connector for a Spektrum RC range extender (to be used as alternative to the XBee and remotes, not currently supported but will return in the future)
- two RGB status LEDs (Adafruit Neopixels)
- a Wifi module integrated on the MKR Wifi 1010.

The BB8 Arduino sketch expects the following external hardware:

- four Dynamixel servos with the following IDs: 1 (dome rotation), 2 (dome roll), 3 (dome pitch), 4 (body roll)
- one motor driver for the main drive, fitted with an encoder and connected to motor driver connector A
- one encoder fitted to the main motor drivier
- one motor driver for the spot-turn drive, connected to motor driver connector B (no encoder on this one)
- two voltage/current meters (Adafruit INA219) connected to i2c and hooked up to each of the two battery half-rings
- one 6DOF IMU (Adafruit ISM330DHCX) connected to i2c and mounted in the body center rigid to the droid body.

The D-O Arduino sketch expects the following external hardware:

- four Dynamixel servos with the following IDs: 1 (neck tilt), 2 (head pitch), 3 (head yaw), 4 (head roll)
- two motor drivers for the left and right main drives, fitted with encoders
- one voltage/current meter (Adafruit INA219) connected to i2c and hooked up to the batteries
- one 6DOF IMU (Adafruit ISM330DHCX) connected to i2c and mounted in the body center rigid to the droid body.

## Software

### How to Build

Most of the software does not use the Arduino IDE anymore (the exception being everything under the `Utilities` folder). We use VSCode and PlatformIO (https://platformio.org) instead, as it allows explicit library management, hierarchical build targets, incremental builds, and much more. If you cannot install PlatformIO please be in touch, and we will supply you with binaries.

### LibBB

The droids are built on LibBB, the Bavarian Builders library (subsystems, runloop, console, parameters, motors, servos, controllers). It has [its own repository](https://github.com/bjoerngiesler/LibBB) now; the droids' `platformio.ini` files get it from there. Remote control is [BBRemotes](https://github.com/bjoerngiesler/BBRemotes), which also holds the Monaco Remotes firmware.
