# NewRemote handoff notes (updated 2026-11-30)

Open items only. Delete this file once they are resolved.

## Display link: no flow control for most commands

Only `Display::text()` (and the logo command) wait for the display's acknowledgement; rect/line/circle etc. are sent without waiting. Big bursts (full redraws) can therefore lose commands. Mitigated by waiting in `text()` (stale acks are dropped first). If parts of the screen still go missing, let filled `Display::rect()` wait for its ack too.

(The receive problem from 2026-11-27 is solved: Arduino core 3.3.x connects only TX when `setPins()` is called before the first `begin()`. The UARTs are now started with their pins in `begin()` in `main.cpp`. Diagnostic firmware: `pio run -e uartdiag -t upload`.)

## Later: running XBee and ESP-NOW in the same remote

For now, one radio per remote: XBee or ESP-NOW, for both the interremote link and the droid link.

Measured 2026-11-30, both remotes on the desk: with the left remote sending ESP-NOW at 25 Hz (Wi-Fi channel 1), its own XBee (channel 18) lost most of the right remote's packets. The XBee loss depends on the ESP32's TX power (`wifi.txPower`, `rss wifi txpower <dBm>`):

| ESP-NOW TX power | XBee loss from the right remote |
|---|---|
| 20 dBm (default) | 68.6 % (6.6 of 25 packets/s) |
| 11 dBm | 1.7 % |
| 5 dBm, 2 dBm | 0.0 % |
| ESP-NOW off | 0.0 % |

The channels don't overlap: the ESP32 transmitter, a few centimeters from the XBee, overloads its receiver.

To do:
- **Long-range tests at a convention**, with lots of other 2.4 GHz traffic:
  - ESP-NOW and XBee at reduced ESP32 power;
  - range remote ↔ droid;
  - loss with `rss linkstats`;
  - spectrum with Node Network > Channel...
- **Then decide** between:
  - a lower default `wifi.txPower` when both radios run;
  - coordinating the transmit times of the two radios;
  - staying with one radio per link.
- **Wi-Fi/UDP in the same remote** probably has the same effect (13 % XBee loss with UDP active, measured 2026-11-29).
- **XBee MAC acknowledgements** (BBRemotes `TASK-xbee-acks.md`) will hide part of this loss through retries. Measure with and without them.

## Incremental translation: second hardware test pending

The first run (2026-11-29) failed: the gyro bias came from the moment of pressing the button, when the thumb jolts the remote. That is fixed (bias from rest phases, calibration window without the last ~80 ms), but not yet tested on the remote.

Test: put the remote on the table for 2–3 s first, then 10 gestures of 30 cm each along two horizontal directions and up, with a fast double press between gestures. Record the console: each gesture prints a "Gesture ..." line. The button is configured with the parameter `remote.incrPosBtn`. `rss incpos` shows the state.

## Boot log

- `Wire.endTransmission() returns error 2 while detecting IMU at 0x6a`: the IMU is then found at its other address. Probably harmless.

## Known design issues, fix with care

- **IMU pitch/roll swap:** LibBB `IMU::getFilteredPRH()` swaps pitch and roll on purpose. NewRemote sends roll on axis 2 and pitch on axis 3, and NewDODroid's default mixes swap them back. The droids use the same function in their balance and drive controllers, so fixing it means auditing every caller and changing the remote, the droid mixes and stored mixes together.
  - Head heading and head roll are also reversed relative to the D-O head; fixed only in SimBridge's mixes so far.
  - Gimbal lock comes from sending Euler angles. Preferred fix: quaternions on the remote, Euler angles on the wire, singularity-compensated.
- **Wi-Fi and ESP-NOW:** once Monaco/UDP has brought Wi-Fi up, the radio channel is fixed until reboot, so an ESP-NOW protocol in the same session may not reach droids on another channel.
- **BB-8 isn't on BBRemotes yet:** it uses the old XBee `ControlPacket` code. Its axis signs differ from D-O's, see `BB8Droid/sim/README.md`.

## Where things are

- BBRemotes (library): `../../../BBRemotes`, symlinked via `platformio.ini`. Host build and UDP examples in `examples/HostUDP`, SimBridge in `examples/SimBridge`.
- Sims: `../DODroid/sim`, `../BB8Droid/sim`. Both have "Connect remote" (Web Serial to SimBridge) and "Network remote" (WebSocket to `udp_simbridge`).
- Goal: a sim2real loop. Drive the sim from a network remote, then the sim and the real droid together, then fit sim parameters and tune controllers in sim.
