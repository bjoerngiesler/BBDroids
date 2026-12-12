# EKF-SLAM with D-O

A classroom demo of EKF-SLAM (Thrun, Burgard, Fox: *Probabilistic Robotics*, ch. 10) on a real droid: D-O
drives through a room with printed ArUco markers on the walls. A camera in its head measures range and bearing
to the markers, and its wheel odometry comes in over the Monaco remote. The filter runs on a laptop and draws
the robot's path and the map with its uncertainty, live.

![simulation](doc/sim.png)

What the plots show:
- **Map (left):** the EKF path (blue) against dead reckoning (grey, dashed); landmarks with their 2-sigma
  ellipses, red while seen. In the simulation the truth is drawn in green.
- **Correlation (top right, simulation):** the state's correlation matrix. Through the robot, every landmark
  becomes correlated with every other one, which is why EKF-SLAM is O(n^2).
- **Position sigma (bottom right):** grows while driving, drops when a known landmark is seen again (loop
  closure).

The landmarks have IDs, so the data association is known. That's the textbook case "EKF-SLAM with known
correspondences"; say so in the lecture.

## Files

| File | Purpose |
|------|---------|
| `ekf.py` | The filter: prediction from odometry increments, range/bearing update, landmark initialisation |
| `sources.py` | Simulation, telemetry from the remote, camera with marker detection, recording and replay |
| `slam.py` | The demo program with the plots |
| `markers.py` | Printable markers (PDF, one per A4 page) |
| `calibrate.py` | Camera calibration with a chessboard |

## Setup

```
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python slam.py sim                 # works without hardware
```

## The real droid

**Telemetry.** D-O's odometry (`base.x`, `base.y`, `base.yaw`) comes from the left Monaco remote's USB console:
the remote firmware has `rss telem dump <Hz> [channels]` (BBRemotes 1.1.2 and later), and `slam.py` sends it
by itself. Connect the left remote by USB, pair it with D-O as usual, and pass its port with `--port`. 20 Hz of
the `base` group is two packets per frame on XBee.

**Camera.** An ESP32-CAM with the Arduino example *CameraWebServer*, in the head box, looking straight ahead.
Set it to access point mode (or put it on a phone/laptop hotspot; it can't join eduroam), resolution VGA
(640x480), and open `http://<ip>:81/stream` in a browser to check. Use the same resolution for calibration and
the demo.

**Where the camera goes.** The filter assumes the camera is fixed to the body. The headbox is: the neck's
parallel linkage keeps it parallel to the chassis, so it only pitches with the body (balancing) and moves a
little with the neck, which hardly changes the bearings. If the camera goes into the head instead, switch off
the head animation for the demo (`FreeAnim.head_heading_turn`, `FreeAnim.head_roll_turn`,
`FreeAnim.head_pitch_spd_sp` = 0) and don't move the head with the sticks.

**Markers.** `python markers.py` writes 8 markers of 15 cm. Print at 100 %, measure the black square, and mount
them flat at head height around the room, 1 to 2 m apart. The camera sees about 60 degrees, so put enough on
each wall that D-O sees one or two most of the time.

**Calibration.** `python calibrate.py --cam http://<ip>:81/stream` with a printed chessboard; it writes
`calib.npz`. Without it the ranges are only a guess.

**Run:**
```
python slam.py live --port /dev/cu.usbmodem1101 --cam http://192.168.4.1:81/stream --record run1.jsonl --video run1.mp4
python slam.py live --cam 0                   # laptop webcam, no odometry: to test the markers at home
python slam.py replay run1.jsonl              # the recorded run again (the fallback for the lecture)
```
Drive slowly (the camera stream is 100 to 300 ms behind) and drive a loop, so D-O sees the first markers again.

## Tuning

The noise is set in `EKFSLAM(...)` in `ekf.py`. `motion_noise` was tuned in the simulation so the filter is
consistent (mean NEES about 3). Real odometry may need more: if many observations are rejected (the count is in
the title) the filter is overconfident, so raise `motion_noise`; `--no-gate` switches the outlier gate off.
