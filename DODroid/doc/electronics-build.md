# D-Ov2Evo: building the power and main boards

D-O's electronics are two boards: the **main board** carries the Arduino MKR WiFi 1010, the Dynamixel shield, the
XBee, the DFPlayer and the motor connectors; the **power board** distributes the battery power, holds the fuse and
the IMU. How everything is wired is in the [Electronics reference](electronics-reference.md).

<center>
<img src="../../Documentation/D-O/DroidBoards.jpeg" width="350" />
</center>

Main board (top) and power board (bottom), before soldering.

## Preface
* **NEVER** work on your droid's electronics while it is switched on or the batteries (or shore power) are plugged in.
* **ALWAYS** check everything conceivable for polarity and shorts.

## Power PCB
### Parts & Build

This is a fairly easy build. You need (top to bottom in the picture, colors subject to change):

**UPDATE:** In more recent builds, we have replaced the male/female screw terminal connection pair for the main input by another pair of XT30 connectors, and have also added silk-screen print to the PCB that shows the orientation of the connectors clearly. The screw terminal connection was the only thing that didn't have a defined VCC/GND pin assignment, with the expected potential for trouble.

* One connector pair (male / female, green in the picture) for the main input. 
* Two 2-pin JST male connectors (white) for the motor cooling fans.
* Four XT30 female connectors (yellow) for everything that needs battery power.
* One fuse holder and 10A fuse.
* Two standoffs and screws for the IMU.
* One 9-pin female pin header connector, also for the IMU.

<center>
<img src="../../Documentation/Build%20Pictures/Power%20Board/Build-Power-Parts.jpeg" width=500 />
</center>

Solder all components onto the board, taking care of polarity:

* The screw-down connector is agnostic to polarity at solder time, but be careful connecting + to the right hand side and - to the left hand side, marked by the V_IN symbols underneath the logo. It is not agnostic to mounting position - solder it so that the flathead screws to screw down the wires point towards the fuse holder. **UPDATE:** If you have the newer version with the XT30 connector as input, you can ignore this point... 😄 
* The JST connectors for the cooling fans have an opening that should point to the left in the picture.
* The XT30 connectors go in with the blocky end to the bottom, towards the "+" sign marked next to the bottom left connector in the picture. **UPDATE:** The new version has orientations indicated as prints on the board, please follow those guides.

### Test 

Once everything is soldered, and before you apply power, insert the fuse and test the board with your multimeter following the guides in the following picture.

<center>
<img src="../../Documentation/Build%20Pictures/Power%20Board/Build-Power-Test.jpeg" width=300 />
</center>

Everything marked with a blue dot should be connected:
* All top poles (rounded shape) of the XT30 connectors
* The two top poles of the fan connectors
* The left pole of the screw down connector
* The 3rd pin from the left of the 9-pin IMU connector.

Everything marked with a red dot should be connected:
* All bottom poles (blocky shape) of the XT30 connectors
* The right pole of the screw down connector

Make sure there is no short between any two points marked in red and blue respectively.

Once you've made sure you have no shorts, and everything is connected properly, apply power (anything between 12V and 16V) to the screw-down connector. Power should come from a bench supply for testing, and should be limited to <1A. If you don't have a bench supply, testing with a battery is OK too, but be careful!

There are no LEDs on the board, so use your multimeter to measure. Every XT30 connector should have exactly the voltage you put in. The 12V fan connectors at the top should have less than what you put in, but without load it can be more than the 12V specified. On my test board, I'm measuring 14.5V when I input 16V, and exactly 12V when I input exactly 12V.

### Mount in droid

Insert the board into the printed Top Frame with the two "wings" (in the picture on top) pointing towards the hole for the on/off switch on the droid's right side. Use the standoffs at the bottom of the board (left & right next to the female pin header) to fasten the board. The holes left for the standoffs should be self-tapping but you can tap them for M2.5 if you like. Use the two provided M2 mounting screws to fasten the board's "wings" left and right next to the hole for the power switch.

## Main PCB

This is a straightforward one to build, but because it carries all of the expensive and fragile components it is recommended to take your time with testing.

The main board gets components on the top and on the bottom. Let's start with the top components, adding them one by one:
* The XT30 power connector for the servo board. Take care of polarity here! Connector's blocky end is +.
* The dual 14pin female headers for the Arduino MKR Wifi 1010.
* The dual 10pin female headers (2mm pitch) for the XBee.
* The dual 8pin female headers for the DFPlayer mini.
* The 4pin male headers and 5pin male header for the amp connections.

**UPDATE 1:** Newer versions of the board add a self-soldered voltage regulator. It takes the place of the surface mounted voltage regulator on the top right in the below picture, next to the "5V" print. Please follow the print on the board on how to mount it; the soldering pins are off-center so there is only one way for the pins to go in and the component to fit the print. This voltage regulator was added because it is much more efficient, and runs much colder, than the original one, and it's also easy to replace in the unlikely case of shorts.

**UPDATE 2:** The newer set of kits also skips the amp headers, and we connect the amp directly to the top or bottom pair of pins labeled SPK1 and SPK2 respectively.

<center>
<img src="../../Documentation/Build%20Pictures/Main%20Board/Build-Main-Headers.jpeg" width=500 />
</center>

Please make sure you don't have any shorts anywhere, especially not between the two pins of the 12V connector, and that the polarity of the connector is correct.

Time for a first test. Please use a bench supply if you have one, set it to 12V and low current (300mA or so), and connect it directly to the top 12V connector. The picture shows the MKR Wifi already in place, but it's actually a good idea to test without the MKR Wifi first. The board has two red LEDs marked "12V" and "5V", these should both turn on.

<center>
<img src="../../Documentation/Build%20Pictures/Main%20Board/Build-Main-Power.jpeg" width=500 />
</center>

Once you've made sure this works, it's time to populate the lower side of the board. Add the lower XT30 connector, again making sure you've got the polarity right, and the 3pin/4pin motor connector combinations. Every line of 7 holes for the pin headers gets a 4pin connector towards the board edge, and a 3-pin connector towards the board center. There is a small line printed on the board showing the separation.

<center>
<img src="../../Documentation/Build%20Pictures/Main%20Board/Build-Main-Motor-Conn-1.jpeg" width=500 />
</center>

The orientation of the pin headers is not that important; here I've used the colors of the cables to guide me. The 4-pin cable I used has red and black as pin 1 and pin 2, and if you review [the electronics reference](electronics-reference.md#cable-connections-and-colors), you find that pin 1 of the connector is VCC and pin 2 is GND going to the motor encoders, so that connector was turned to match those cable colors. The 3-pin connector has ENable, PWM_A and PWM_B, and I wanted PWM_A and PWM_B red and black respectively, so that connector was turned to match those cable colors. This resulted in the rotated connectors you see here.

Please do not be confused by the different wire colors. The motor has 6 colored wires (4 for the encoder, 2 for the actual motor), and we supply one 4-wire and one 3-wire extension cable to go into the board. The colors of the extension wire do not match the color of the motor cables. The important thing is that the connections end up being correct from the pins on the board to the colored wires on the motor. The picture shows the appropriate colored wires you should connect the extensions to.

<center>
<img src="../../Documentation/Build%20Pictures/Main%20Board/Build-Main-Motor-Conn-2.jpeg" width=800 />
</center>

### Mount in Droid 

* Add the Arduino (USB port on the edge of the board), the Dynamixel shield (Dynamixel connectors over the USB port), the XBee (diagonal part aligned with the two diagonal lines on the board) and the MP3 player (SD card slot pointing outward).
* Add an XT30 connector to the input side of a 12V BEC and connect it to the upward pointing XT30 connector on the main board. The other side goes into the screw terminals of the Dynamixel shield.
* Make sure the jumper on top of the Dynamixel shield is set to "VIN".
* Make sure the small switch next to the XBee is switched to the side pointing towards the diagonal end of the XBee.
* Add an antenna to the XBee.
* Connect the Power and Main Boards with an XT30 power cable (male-male) and an I2C cable. Note that all the I2C outlets are interconnected, so it doesn't matter where you plug it in - there are two sockets on the main board and a total of four on the power board and IMU.
* Mount the board in the droid.

## Initial software test

Flash the D-O firmware first: see [Building and flashing](building-and-flashing.md), or [Converting from the old DODroid firmware](converting-from-old-dodroid.md) if your droid ran the old firmware.

Don't connect the batteries yet. Connect only the MKR WiFi 1010's USB port to your computer, and open a serial
console (see [Console](usage.md#console)). The droid starts, finds no battery and runs on USB power only: the status
LED turns blue. Type `status`. You should see something like:

```
console (Console interaction facility): started, operational
runloop (Main runloop): started, operational
servos (Dynamixel subsystem): stopped
d-o (D-O Main System): started, operational, batt: 0.29V -0.30mA, servos not started, motors: L Err 0, R Err 0, IMU OK
```

`servos` is stopped because the servos need battery power. The motors show errors for the same reason: the self-test
couldn't run them. That's expected.

Look at the `d-o` line:
* `batt` should show a voltage and a current. If it says `batt: not available`, or you see `IMU Error`, see "I2C troubleshooting" below.
* `IMU OK` should be there.

`d-o status` shows more: the IMU's pitch and roll, the battery, and the packets received from the remotes.

### Radio troubleshooting

The XBee is set up by the firmware itself; there's nothing to configure. Make sure the small switch on the main
board next to the XBee points towards the XBee's diagonal end, and that the XBee has an antenna.

Once your remotes are flashed and paired with the droid (see the
[Monaco Remotes guide](https://github.com/bjoerngiesler/BBRemotes/blob/main/apps/MonacoRemotes/README.md)),
`d-o status` should show about 25 control packets per second from the primary remote, and the droid's COMM LED
flashes white. If the remote's search doesn't find the droid, power everything off and check the XBee's connections
with a multimeter:

<center>
<img src="../../Documentation/Build%20Pictures/Main%20Board/Test-MKRWifi-XBee.jpg" width="600" />
</center>

### I2C troubleshooting

If the battery meter and the IMU don't respond, check that the I2C cable is plugged in correctly and works. If the
LED on the IMU board is on, at least power gets through. Type `scan_i2c`. The output should look like this:

```
> scan_i2c
Found device at 0x40
Found device at 0x60
Found device at 0x6a
Found device at 0x6b
```

`0x40` is the battery meter (INA219) and `0x6a` the IMU; `0x60` and `0x6b` are chips on the MKR WiFi 1010 itself.
With the head connected you also see the head board at `0x17`.
