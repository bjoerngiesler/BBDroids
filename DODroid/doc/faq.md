# D-Ov2Evo: caveats and FAQ

**Read this before you operate your droid.**

## Caveat
**These Are Not Beginner Projects.**

**WE MEAN IT.**

D-O is small and cute but is not an easy build by any means, although we're trying to make it a lot easier. You need at least:

* (A friend with) A well calibrated printer capable of printing at least PLA+, PETG, and TPU, although a printer with an enclosure is highly recommended so you can print ABS or ASA.
* Some soldering skills. Our electronics come pre-soldered with the SMD parts but you will need to solder some through hole components. Issues caused by bad solder connections are very hard to debug remotely. [Adafruit has an excellent soldering tutorial.](https://learn.adafruit.com/adafruit-guide-excellent-soldering) If you are not confident soldering through-hole components and debugging cold solder joints on your own, please get practice building other things first.
* Basic skills with a multimeter, for checking connections ("buzzing through") and measuring voltages, resistance and currents.
* Some skills in flashing and testing Arduino code (BTW we use [PlatformIO](https://platformio.org/) for most of our development).
* A lot of patience and frustration tolerance testing and tuning your droid. The path is hard but the reward is great.
* The reason why we write the above is that this is a project run by two people, who both have demanding long hour day jobs and sometimes like to tinker on non-D-O things. We will often not be able to offer immediate support, and it is harder for us to support electric issues that cannot be diagnosed in software. So it's a good idea to try take things slow, be well prepared, and try to diagnose yourself as much as you can.

## Before asking for help, do this

Our software tries to diagnose everything itself, and reports it on the LEDs, through the loudspeaker (if it can), on
the remote and on the serial console. Please:
1. Update to the newest software, on the droid and on both remotes. If you come from the old DODroid firmware, follow [Converting from the old DODroid firmware](converting-from-old-dodroid.md).
2. Start the droid in the station, with USB connected and a serial console open (see [Console](usage.md#console)), and read what it prints.
3. Type `status`. `console`, `runloop`, `servos` and `d-o` should all be started and operational (`servos` only with battery power). If one isn't, type `servos start` or `d-o start` and read the output. `d-o status` shows more: radio packets, motors, IMU, battery.
4. If a part isn't found (servos, IMU, battery meter, motors), check its connections with a multimeter, and check the solder joints.
5. By now you should have a good idea where the problem is, and may have fixed it already. If not, ask in the [Bavarian Builders' Discord](https://discord.gg/wAAEFpsfps).

## Kit and Part Runs
### When is the next run coming?
Send us your email address and we'll put you on the list for a next run. This may take several months. Please be patient.
### Why are we selling the kit including remotes, and not the remotes separately and the droid electronics separately?
D-Ov2Evo is driven by our Monaco remotes (or Monaco Deck), and our remotes are made for droids running our software. (If you'd like to help with the open-source software, you're more than welcome: please get in touch.) Things being as they are, we are not ready to sell these separately: it would mean spending time supporting droids we've never seen, and that time would be missing for supporting yours.

## Droid driving
### The drive doesn't switch on!
The console says why. Common reasons:
* **The E-stop is latched.** Clear it in the droid's menu on the left remote (Clear E-Stop) or with `d-o estop reset`. See [E-stop](usage.md#e-stop).
* **The battery is too low,** and D-O locked itself. Charge the batteries and restart. See [Low battery](usage.md#low-battery).
* **The IMU doesn't answer.** `d-o status` shows its failed reads; check the I2C cable.
* **The stick isn't centered.** After an E-stop or a lost link, D-O waits for a centered stick before it takes speed and turn commands again.

### My droid rocks back and forth while driving!
Usually `Drive → wheel_ki` is too high: the wheel controllers swing together with the body, at about 3 Hz. See
[Tuning the wheel speed controller](parameters.md#tuning-the-wheel-speed-controller).

### My droid is accelerating off in a straight line and can't be stopped!
Your motors **OR** encoders are **BOTH** reversed, so as the speed controllers try to accelerate in one direction, what they see is the encoders running in the other direction, so they accelerate faster and faster. This is usually caught by the selftest, so you likely ran it in the station instead of on the floor (see [The self-test](usage.md#the-self-test)). Please check [the Electronics Reference](electronics-reference.md) on which wires to reverse. Reverse **ONLY** the motors **OR** the encoders, not both! To determine which to reverse, observe if the wheels drive forward or backwards in the selftest routine. They should drive forwards (to determine the front of the droid, note that the neck connects to the left). If they do, reverse the encoders. If they don't, reverse the motors.

### My droid rocks forwards and backwards more and more extremely and can't be stopped!
Your motors **AND** encoders are **BOTH** reversed, so as the droid tries to balance driving in one direction, it's actually moving in the direction where the off-balance gets worse, causing more and more violent swinging. This is usually caught by the selftest, so you likely ran it in the station instead of on the floor (see [The self-test](usage.md#the-self-test)). Please check [the Electronics Reference](electronics-reference.md) on which wires to reverse. Reverse **BOTH** the motors **AND** the encoders!

### My droid drives backwards when I press forward on the remote!
This is a very weird issue that can really only be caused by both motors and encoders being reversed _and the IMU turned 180°_. The selftest cannot detect this unfortunately because with a rotated IMU it thinks that forwards is backwards. With our electronics, you can't really mount the IMU in the wrong way, but we have actually seen at least one IMU that had the actual chip reversed (don't you love AliExpress). Here your only options are buying a different IMU or changing the line `imu_.setRotationAroundZ(bb::IMU::ROTATE_90);` in [src/DODroid.cpp](../src/DODroid.cpp) to `imu_.setRotationAroundZ(bb::IMU::ROTATE_270);` You also need to reverse both motors and encoders.

## Remote and pairing
### The remote doesn't find my droid!
* Is D-O switched on and past its self-test?
* Is the small switch next to the XBee on D-O's main board set towards the XBee's diagonal end?
* Do D-O and the remote use the same password? D-O's comes from `bbr_password.txt` at build time. If they differ, the remote says "Droid uses another password" and asks for D-O's.

### The head doesn't follow the remote!
Put the action Head/Move on a button (Actions... > On buttons... on the left remote) and hold that button while
you turn the remote. See [Default remote mapping](usage.md#default-remote-mapping).

### My parameters are gone after an update!
Uploading new firmware resets all parameters to the defaults in [include/DOConfig.h](../include/DOConfig.h), and
erases the pairing. Write your parameters down before you update, and pair again afterwards (D-O usually asks the
remote to pair again by itself).

## Sound
### I don't get any sound in the selftest routine!
* Make sure all connections between Arduino and DFPlayer, DFPlayer and amp, and amp and speakers are good. 
* Make sure the amp has power.
* Make sure you are using a brand name SD card, it is firmly inserted, and the [Sounds ZIP file](../../Documentation/D-O/D-Ov2Evo%20Sounds.zip) (see [Sounds](sounds.md)) is unpacked in the root folder of the SD card. 
* If you're on Mac, make sure you have removed all dot files from the SD card.

### What's that whine / noise?
Chances are you mean the whine from the PWM signal. This is caused by the way DC motors are controlled from typical microcontrollers. Lacking enough analog outputs, these output a pulse-width modulated signal with varying duty cycle, that gets transferred to the motor. When the voltage is too low for the motor to break the gearbox and wheel friction and start moving, the PWM signal's on phase causes the motor brushes to pull on its permanent magnets, and in the off phase that pull is released, resulting in vibrations in the motor that are amplified by the droid body. Since we don't control the motor directly, but by PID controller, it's pretty tricky to simply switch the motor off while the droid isn't moving. The droid offers a deadband setting (`Drive → deadband`) that you can experiment with, but mostly the noise is a fact of life that you need to accept... 

One way to make the noise less annoying is to play with its frequency, which is given by the timer setup on the microcontroller. The MKR Wifi 1010 we use in D-Ov2Evo uses a 732Hz PWM signal by default, which is super annoying. We have tried to drive the signal so high that it's out of audible range (i.e. 20kHz+), but this causes the microcontroller to crash, likely due to some timer interaction with one of the libraries we use. We have taken the other direction instead and driven it down to 200Hz-500Hz. This gives more of a mechanical hum that is much less annoying but still audible. Don't worry, there is nothing broken with your droid.

## Servos
### My head/neck servos are not moving!
* Make sure the droid has battery power (or >12V supplied by a bench supply).
* The servos have a LED status light that should light up for 1s when power is applied, then turn off. If the LED status light does not light up upon power on, the servo is not getting power. If it blinks, there is some other error (likely undervoltage, overvoltage, or being blocked when torque was on.
* If the servos have power, enter `servos status` in the serial console. If the servo subsystem is stopped, enter `servos start` and see which servos, if any, it finds. There may be a configuration problem (baud rate, servo ID, see [Servo setup](servo-setup.md)) or a connection problem.
* The head servos follow the remote only while Head/Move is held; see the next question.

### My neck is tilted forward or backward!
* Likely you have inserted the neck axis at an offset angle from the servo's center point.
* If you can, remove the head, start the software, take the neck axis off and reinsert it at the correct angle.
* It is a really good idea to mark the zero position on the neck servo gear.
* As a stopgap, set `Servos → neck_offset` (see [Parameters](parameters.md#servos)).

# Caveats

* Catch the head when you switch the droid off. The servo gearboxes are not strong enough to catch it themselves.
* NEVER plug/unplug the neck or any neck components while the droid is switched on / has power. I have fried multiple MKR1010s doing this until I realized.

# System Safety Considerations

A droid is a robot, and more often than not it is one that is running in the middle of crowds of people, so it constitutes a hazard. Without diving into in-depth methods like Automotive Safety Integrity levels, we can try for a very simple ontology: A droid should not run into things or people (including running off ledges or cliffs), it should not electrocute things or people, and it should not set things or people on fire.

## Safety From Running Into Things

### Under Remote Control

Under remote control, we assume that the droid operator is benevolent and able to control the droid. While there have been previous attempts to build a droid that you can't crash into things (using ultrasound sensors), we do not consider them here. So the failures to guard against are the remote control not working well, or the droid not noticing. D-O switches its drive off when no packets arrive from the primary remote for 0.5 s, and freezes on an [E-stop](usage.md#e-stop). The remotes' side is described in BBRemotes' [Safety](https://github.com/bjoerngiesler/BBRemotes/blob/main/doc/Safety.md).

### Under Autonomous Control

This is currently sci fi.
