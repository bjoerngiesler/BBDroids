# NewRemote handoff notes (updated 2026-11-28)

Open items only. Delete this file once they are resolved.

## Display link: no flow control for most commands

Only `Display::text()` (and the logo command) wait for the display's acknowledgement; rect/line/circle etc. are sent without waiting. Big bursts (full redraws) can therefore lose commands. Mitigated by waiting in `text()` (stale acks are dropped first) and by repainting the top/bottom bars every 2 s (`UI::drawGUI()`). If parts of the screen still go missing, let filled `Display::rect()` wait for its ack too.

(The receive problem from 2026-11-27 is solved: Arduino core 3.3.x connects only TX when `setPins()` is called before the first `begin()`. The UARTs are now started with their pins in `begin()` in `main.cpp`. Diagnostic firmware: `pio run -e uartdiag -t upload`.)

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
