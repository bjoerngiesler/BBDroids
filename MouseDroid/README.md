# MouseDroid: Arduino Software for the MSE-6 mouse droid

A very simple droid: throttle, steering and sound. It's the example droid for programming with
[BBRemotes](https://github.com/bjoerngiesler/BBRemotes).

- Seeed XIAO ESP32-S3, a steering servo and a drive servo (or speed controller) on the ESP32's PWM, a DFPlayer Mini for sounds.
- Remote control with the Monaco Remotes or Monaco Deck over ESP-NOW. Inputs for speed and turn; actions Sound1..Sound14 (tracks 1..14) and Siren (track 15, repeated while held) in the group "Sounds", a toggle Lights (the board's LED) in the group "Mouse"; parameter Sound/volume; pairing, mixes and parameters are kept across restarts.
- Console commands: [doc/console.md](doc/console.md).
- The pins are in [include/Config.h](include/Config.h). If the mouse drives backwards or steers the wrong way, flip the directions in [src/Mouse.cpp](src/Mouse.cpp).

Building: open the `MouseDroid` folder in VS Code with PlatformIO, put your password in a `bbr_password.txt` next to
`platformio.ini`, and upload. See [Building and flashing](../DODroid/doc/building-and-flashing.md) for the tools.

The same droid as a standalone Arduino IDE sketch, without LibBB, is in BBRemotes:
[examples/MouseDroid](https://github.com/bjoerngiesler/BBRemotes/tree/main/examples/MouseDroid).
