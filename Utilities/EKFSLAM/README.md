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
| `timebase.py` | One time base for camera and telemetry: clock mapping, MJPEG reader with time stamps, reordering |
| `kinematics.py` | Camera to ground through D-O's body pitch, roll, neck and headbox (for `--kinematics`) |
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

**Camera.** A XIAO ESP32S3 Sense with the [HeadCam](../HeadCam) firmware in the headbox, looking straight ahead:
it stamps the images with the droid's clock (see Timing). Any ESP32 camera with the Arduino example
*CameraWebServer* works too, with the camera's own time stamps.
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

## Timing

An observation must meet the pose the droid had when the image was taken, not when it arrived: at 0.3 m/s
and 150 ms of camera delay that is 4.5 cm, and while turning a few degrees. So every event gets the time it
happened, on the laptop's clock, and the events are put in that order before they reach the filter (they wait
`--hold` seconds, default 0.3, for late ones).

- **Telemetry**: each `$TF` line carries the droid's clock. The smallest observed difference between arrival and
  droid time is the clock offset plus the shortest delay; mapping by it takes the varying delay (XBee, USB)
  out. A sliding window follows the drift of the two quartz clocks.
- **Camera**, three cases, chosen per image (the title of the map and the camera image show which):
  - `droid`: the HeadCam firmware (`Utilities/HeadCam`) stamps each image with the droid's clock, synchronised
    over I2C (`X-Droid-Time`). Images and telemetry then share one clock: no latency to guess.
  - `cam`: the camera's own clock (`X-Timestamp`, also sent by the ESP32 CameraWebServer example), mapped like
    the telemetry. What remains is the difference of the shortest delays (`--latency`, default 30 ms).
  - `arrival`: no time stamp (a webcam, an MJPEG stream without them): the arrival time minus `--latency`
    (default 150 ms), as before.

In a test with jittered delays (images 30 to 150 ms, telemetry 5 to 40 ms) the image times came out 100 ms
late with 34 ms of scatter by arrival, 7 ms with 5 ms scatter with `X-Timestamp`, and with the droid's clock
exactly aligned with the telemetry.

## The kinematic chain (`--kinematics`)

By default the camera counts as fixed to the droid standing upright. Really it sits on the headbox, which the
neck's parallel linkage keeps parallel to the chassis: it pitches with the body while D-O balances, and the
neck carries it forward and back (157 mm above the axle, so +-20 degrees of neck are +-5 cm). In 2D that gives
range errors of a few centimetres (5 to 10 cm at 10 degrees of pitch, more for markers well above or below the
camera); the bearings, which matter most, change by less than a degree.

With `--kinematics` each observation is computed again from the marker's 3D position in the camera frame,
through the chain in `kinematics.py`, with `body.pitch`, `base.roll` and `body.neck_rel` from the telemetry,
interpolated to the moment the image was taken (see Timing). With a wrong image time the correction uses the
pitch from the wrong moment of the wobble and helps little. The recording keeps the raw positions, so
`replay --kinematics --latency ...` tries other latencies afterwards.

The mount: `--cam-x`/`--cam-z` from the headbox pivot (the neck's upper axis), `--cam-pitch` if the camera
looks down, `--neck-length` if your neck differs from the model's.

`slam.py sim --body` simulates the body (balancing wobble, swinging neck, markers at 10 to 60 cm, 150 ms
latency). The correction is exact there: without measurement noise it takes the range error from 3 to 5 cm
RMS to zero. With the simulation's noise (sigma_r = 3 cm + 4 % of the range, about 13 cm RMS) the filter
hardly notices it: the chain matters once the camera measures better than its own mounting moves. That's
worth a minute in the lecture (model error against noise model).

## Tuning

The noise is set in `EKFSLAM(...)` in `ekf.py`. `motion_noise` was tuned in the simulation so the filter is
consistent (mean NEES about 3). Real odometry may need more: if many observations are rejected (the count is in
the title) the filter is overconfident, so raise `motion_noise`; `--no-gate` switches the outlier gate off.
