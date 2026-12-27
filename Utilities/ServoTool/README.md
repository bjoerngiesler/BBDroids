# ServoTool

Sets up and tests serial bus servos (Feetech, as sold by WaveShare: ST3215, ST3215-HS, SC09 and others)
through LibBB's generic servo classes (`BBFeetechServos.h`, `BBServoBusSetup.h`). The droids use the same
classes, so a servo that works here works there.

Build and upload with PlatformIO, then open the serial monitor at 115200 baud and type `help`.

| Environment | Board | Servo bus |
|---|---|---|
| `waveshare_esp32` | WaveShare Servo Driver with ESP32 (the board with the display) | on board, GPIO 18 / 19 |
| `esp32s3` | any ESP32-S3 with the WaveShare bus servo adapter | `SERVO_RX` / `SERVO_TX` in `platformio.ini` (18 / 17) |
| `mkrwifi1010` | Arduino MKR with the bus servo adapter | Serial1 (pins 13 / 14) |

## A new servo

Servos come with ID 1 and usually 1 Mbaud. Connect one at a time when changing IDs:

```
scan                    finds it at whatever baud rate it has
setbaud 1 1000000       if it isn't at 1 Mbaud yet (then: bus 1000000)
setid 1 7               refused if another servo has ID 7
move 7 30 90 360        30 deg from the centre at 90 deg/s, 360 deg/s^2
info 7                  position, load, current, voltage, temperature
centre 7                ST only: the present position becomes the centre
```

## Commands

`bus`, `scan`, `ping`, `info`, `watch`, `move`, `torque`, `limit` (torque limit, ST only), `setid`, `setbaud`,
`centre`, `limits` (angle limits stored in the servo), `reg` / `regw` (raw registers). `help` explains them.

Positions are degrees from the servo's centre (ST: 4096 steps per turn, centre 2048; SC: 1024 steps over 300 deg,
centre 512). The units of speed, acceleration and current come from Feetech's documentation and are still to be
checked on real servos.
