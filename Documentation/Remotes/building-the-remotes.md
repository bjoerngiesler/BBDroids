# Building the Monaco remotes

This page shows how to solder and assemble the two Monaco remotes from the kit. The remote firmware and its manual
are in [BBRemotes](https://github.com/bjoerngiesler/BBRemotes) ([Monaco Remotes guide](https://github.com/bjoerngiesler/BBRemotes/blob/main/apps/MonacoRemotes/README.md)).

Each remote has a bottom board (ESP32, XBee, joystick, buttons, power switch) and a top board (on the left remote
the display, on the right one two potentiometers), connected by a 4-pin and a 6-pin header. The battery sits
between them.

<center>
<img src="RemoteBoards.jpeg" width="350" />
</center>

The boards, bottom boards at the top. The PCB colors differ between kit runs; below, "yellow" means the left
remote's boards and "blue" the right one's.

## Parts

Please check that you have all the parts.

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Overview.jpeg"/>
</center>

You should have:
**Right Top Board (blue PCB)**
* The PCB itself
* Two potentiometers
* One 6-pin male pin header
* One 4-pin male pin header


**Right Bottom Board (blue PCB)**
* The PCB itself
* One joystick
* Five push buttons (we only need four, one is spare)
* One On/Off Switch
* One 6-pin female pin header
* One 4-pin female pin header
* One antenna (connected to the XBee board on the PCB)


**Left Top Board (yellow PCB)**
* The PCB itself
* One display module
* One 6-pin male pin header
* One 4-pin male pin header


**Left Bottom Board (yellow PCB)**
* The PCB itself
* One joystick
* Five push buttons (we only need four, one is spare)
* One On/Off Switch
* One 6-pin female pin header
* One 4-pin female pin header
* One antenna (connected to the XBee board on the PCB)

## Preparation

Carefully remove the antennas from the XBee modules. **Do not pull the connector straight up**, it's best to gently angle it up on the side and lever it off. Be careful!

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Remove-Antenna.jpeg" width="300" />
</center>

On the boards that have them, break off the wings. These are used for boards that have SMD soldered parts on both sides, not just on one. They should snap off easily. If you find a lot of resistance, use a pair of needle-nose pliers but grasp the wings, not the main board with it!

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Break-Off-Wings.JPG" width="300" />
</center>

## Bottom Board - Left Remote (Yellow PCB)

Turn the board so that the XBee and ESP32 are facing down, and the USB port faces towards you. The side of the board you are looking at is the "up" side, and gets all the components. Please refer to the picture below showing where the parts go.

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Solder-Order.jpeg" width="500" />
</center>

It is a good idea to solder the parts in the order of their height - you will likely lay the board facedown on the table with a component in place, then tack it by soldering one of its pins, and that is easiest if you start with the lowest components. 

1. On/Off Switch
2. Push Buttons
3. 4-Pin and 6-Pin Female Headers (Picture shows Male, that is a mistake!!!)
4. Joystick

**Note:** Make sure all components sit flush with the PCB and are straight. It is a good idea to tack on parts by soldering only one pin, then holding them down to straighten them out while re-heating the solder tack, and only then soldering the other pins. The push buttons and joystick have corrugated pins to take away mechanical strain from the solder joints. These tend to be a bit hard to push in, and it's easy to bend the more delicate connection pins if they are not sitting in their holes correctly. This is especially true for the joystick, which has ten connection pins. Make sure that all of them are seated properly before you solder any of them! Here is a picture with a correct and a bad example. Can you spot the connection pin sticking out on the side, when it should really be sticking down into its hole?

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Button-Flush.jpeg" width="400" />
</center>

## Bottom Board - Right Remote (Blue PCB)

The right remote bottom board gets exactly the same solder job as the left bottom board, but the parts are mirrored (4-pin female header left, 6-pin female header right, two buttons on left instead of right side, power switch on right instead of left side). You'll figure it out :-D 

## Top Board - Left Remote (Yellow PCB)

The left remote top board has wings. Break them off carefully! 
<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Left-Top-Board.jpeg" width="400" />
</center>

The side with the SMD soldered push buttons is the top side. This gets the display, which is soldered on from the bottom. The male pin headers will stick out the bottom, so they are soldered on top.

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Left-Top-Parts.jpeg" width="400" />
</center>

Take care with orientation of the display - it has a MicroSD card reader on one side with a metal SD card holder (that we don't use), that part is going to the bottom of the board. Please refer to the following picture taken from the underside of the board.

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Left-Top-Done.jpeg" width="400" />
</center>

## Top Board - Right Remote (Blue PCB)

The right remote top board only gets two potentiometers (on the top of the board) and two pin headers (on the bottom). This should be an easy solder.

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Right-Top-Parts.jpeg" width="400" />
</center>

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Right-Top-Done.jpeg" width="400" />
</center>


## Test

Test both remotes before you add the battery. We start with the left remote.

* **Don't connect the battery yet!**
* Plug the top board into the bottom board with the 4-pin and 6-pin headers.
* Connect the remote to your computer with a USB-C cable. The display should light up. If it doesn't, disconnect at once and check all solder joints.
* Flash the firmware: see [Build and upload the remote firmware](../../DODroid/doc/building-and-flashing.md#build-and-upload-the-remote-firmware). The display comes pre-flashed and needs nothing.
* Open a serial console at 115200 baud (in VS Code: the plug icon in the bottom bar). The remote prints its start messages; if you see nothing, press the reset button or type Return.
* Type `status`. The subsystems `console`, `runloop`, `rss` and `left` should be started and operational.
* Watch the start messages for errors (for example "IMU" or "XBee"). Then try the menu with the three buttons on the top board and the knob: the display should react.
* If there are errors, check all connections. If everything looks right, ask on the [Bavarian Builders' Discord](https://discord.gg/wAAEFpsfps), and include the full console output.
* Do the same with the right remote. It has no display, so rely on the console: its subsystem is called `right` instead of `left`.

## Adding the battery

* Cut all pins sticking out of the bottom of the top boards (display on the left, potentiometers on the right) **very flush**. We don't want anything sticking into the LiPo we'll be adding.
* If you want, you can add a bit of Kapton tape covering the pins.
* Make absolutely sure that your battery plug has the correct polarity. See the picture below, and look at the trace. The switch switches the "+" connection (red cable on battery) on both remotes.
* If your cable is the other way around, switch the pins on the connector. You can use a very small screwdriver to push in the metal tab of the individual connection and pull it out. **DO NOT SHORT CIRCUIT UNDER ANY CIRCUMSTANCES**, this is a fire hazard! Of course you need to pull out both to switch them, so they will have bare metal pins for some time. If you want to be totally sure, pull out the first one, wrap it in tape, pull out the second one and re-seat it on the other side of the connector, then remove the tape from the first one and re-seat that.

<center>
<img src="../Build%20Pictures/Remotes/Build-Remotes-Battery.jpeg" width="400" />
</center>

* The picture also shows how the battery should nestle between the top/bottom connection pins, and how the cable can be routed. This may be different based on your battery size and length of cable.
* Switch off the remotes before plugging them in. Buzz through the switch pins to make sure.
* With the remotes switched off, plug the battery in, then switch on and check that the LEDs are coming on.
* With the remotes switched on, plug them into USB until fully charged (all green boxes in display green). This can take several hours, the charging circuits are not that strong.

## Putting it all together

<center>
<img src="LRemoteOpenCAD.jpeg" width="450" />
</center>

The left remote in its case (CAD view, top half of the case removed).


* Add the knurled knob to the left top board's endless pot. It fits on top and gets a very small self-tapping screw on the bottom.
* Put both top boards into the top halves of the cases and screw them in with short M2 screws.
* Reconnect the antennas to the XBees (the smaller SMD daughter boards, not the ESP32s!) on both bottom boards. If you want you can stick the antennas into the bottom halves of the cases, they are self-adhesive, but that's not a must.
* Put both bottom boards into the bottom halves and screw them in with short M2 screws.
* Add the batteries, seating them in carefully.
* Assemble the top and bottom halves of both cases, making sure you don't pinch batteries or cables.
* Secure top and bottom halves with long M2.5 screws.

Congratulations, you've got yourself a pair of remotes! Next: set the password and pair them, as described in the [Monaco Remotes guide](https://github.com/bjoerngiesler/BBRemotes/blob/main/apps/MonacoRemotes/README.md). The [video manual](https://youtu.be/f3NaBqXZa9g) shows the remotes in use (with the older firmware).
