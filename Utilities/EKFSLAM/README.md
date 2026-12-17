# EKF-SLAM with D-O

A classroom demo of EKF-SLAM (Thrun, Burgard, Fox: *Probabilistic Robotics*, ch. 10) on a real droid: D-O
drives through a room with printed ArUco markers on the walls. A camera in its head measures range and bearing
to the markers, and its wheel odometry comes in over the Monaco remote. The filter runs on a laptop and draws
the robot's path and the map with its uncertainty, live.

![simulation](doc/sim.png)

What the plots show:
- **Map (left):** the EKF path (blue) against dead reckoning (grey, dashed); landmarks with their 2-sigma
  ellipses, red while seen. In the simulation the truth is drawn in green.
- **Correlation (top right, simulation and replay; live shows the camera):** the state's correlation matrix.
  Through the robot, every landmark becomes correlated with every other one, which is why EKF-SLAM is O(n^2).
- **Σ (middle right):** the covariance matrix itself, log10 |Σij| from 1e-6 to 1. The white lines separate the
  robot block (x, y, θ, and p if the heading estimates the sensor error) from the 2×2 blocks of the
  landmarks, labelled with their marker IDs. p is in rad/s or a ratio, so its row is usually dark.
- **Position sigma (middle right):** grows while driving, drops when a known landmark is seen again (loop
  closure).
- **trace(Σ) (bottom right):** the total uncertainty, split into the robot part and the landmark part. It
  jumps up when a landmark enters the state (dotted lines) and comes down as landmarks are seen again. It mixes
  m² and rad², so read it as a trend, not a physical size.

The landmarks have IDs, so the data association is known. That's the textbook case "EKF-SLAM with known
correspondences"; say so in the lecture.

## Files

| File | Purpose |
|------|---------|
| `ekf.py` | The filter: prediction from odometry increments, range/bearing update, landmark initialisation |
| `heading.py` | Odometry increments by heading source; the wheels' sign and effective track width |
| `timebase.py` | One time base for camera and telemetry: clock mapping, MJPEG reader with time stamps, reordering |
| `kinematics.py` | Camera to ground through D-O's body pitch, roll, neck and headbox (for `--kinematics`) |
| `sources.py` | Simulation, telemetry from the remote, camera with marker detection, recording and replay |
| `slam.py` | The demo program with the plots |
| `markers.py` | Printable markers (PDF, one per A4 page) |
| `calibrate.py` | Camera calibration with a chessboard |
| `lens.py` | The fisheye lens model, without OpenCV's angle limit |

## Setup

```
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python slam.py sim                 # works without hardware
```

## The real droid

**Telemetry.** D-O's odometry (`base.x`, `base.y`, `base.yaw`), attitude (`body`) and wheel angles (`drive`) come from the left Monaco remote's USB console:
the remote firmware has `rss telem dump <Hz> [channels]` (BBRemotes 1.1.2 and later), and `slam.py` sends it
by itself. Connect the left remote by USB, pair it with D-O as usual, and pass its port with `--port`. The droid
streams all its 26 channels whatever the selection (5 packets per frame, 100 packets/s at 20 Hz on XBee); if
the link suffers, lower `--rate`.

**Camera.** A XIAO ESP32S3 Sense with the [HeadCam](../HeadCam) firmware in the headbox, looking straight ahead:
it stamps the images with the droid's clock (see Timing). Any ESP32 camera with the Arduino example
*CameraWebServer* works too, with the camera's own time stamps.
Set it to access point mode (or put it on a phone/laptop hotspot; it can't join eduroam), resolution SVGA
(800x600; HeadCam's default), and open `http://<ip>:81/stream` in a browser to check. Use the same resolution for calibration and
the demo.

**Where the camera goes.** The filter assumes the camera is fixed to the body. On D-O the HeadCam sits in the
headbox, behind the engraved ring on its front face. The headbox only pitches: it is fixed to the neck, and its
own servo pitches it back to horizontal as the neck pitches in the body (from the droid's parameters, without an
IMU of its own). The head's yaw and roll servos sit above it and don't move it, so the head animation can stay
on. `kinematics.py` models the headbox as parallel to the chassis; where the servo doesn't quite cancel the
neck's angle, the camera pitches a little, which changes the ranges a little and the bearings hardly at all.
The mount (lens about 4.3 cm in front of and 5.1 cm above the headbox's pitch axis, on the centre line):
`--cam-x 0.043 --cam-z 0.051`.

**Markers.** `python markers.py` writes 8 markers of 15 cm on A4. Print at 100 %, measure the black square, and
mount them flat at head height around the room, 1 to 2 m apart. The HeadCam's lens sees about 117 degrees across
(sold as 160 degrees), so one or two markers per wall are enough; but it makes them small in the image: at
800x600 a 15 cm marker is found reliably up to about 2.5 m, 18 cm (the most on A4) up to about 3 m, and 25 cm
(`--paper a3 --size 0.25`) up to about 4 m. Those numbers come from rendered images of a 150 degree lens; the
real one has about 10 % fewer pixels per degree straight ahead and more towards the sides, and a real room is
harder than a rendering. At 640x480 about 20 % less. Fewer, bigger markers are better.

**Calibration.** `python calibrate.py --cam http://<ip>:81/stream --fisheye` with a printed chessboard; it
writes `calib.npz`, and slam.py takes the lens model from it (run it from the same folder, or pass `--calib`).
`--fisheye` is for the HeadCam's wide lens (117 degrees across, 138 diagonal) and other strongly distorting
lenses. Take views all over the image, right into the corners, at different angles; then `u` shows the image
with the distortion taken out: straight edges must look straight. The RMS error should be below 1 px (the
HeadCam's: 0.23 px). Without a calibration the ranges are only a guess (`--fisheye --fov 120` for a guess with
this lens). The markers are found in the raw fisheye image; only their corners are undistorted, with
[lens.py](lens.py): OpenCV's own function for that stops at a fixed angle and is wrong by up to 3 degrees in the
image corners of this lens. On rendered images with the HeadCam's calibration, the bearings came out within
0.1 degrees across the whole image, corners included, and the ranges within 1 to 3 %.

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

## Heading (`--heading`)

The distance driven always comes from the wheel encoders. The heading change can come from the IMU or from the
encoders, and both drift, differently:

- **IMU** (`imu`): the integrated gyro. It drifts with time, by the gyro's bias, also while D-O stands still.
- **Wheels** (`wheels`): (right wheel - left wheel) / track width. It drifts with turning and slip. D-O's track
  is only 95 mm, and the tyres are wide compared to it, so the effective track width (where they really touch
  the floor) is uncertain: every few percent of error there is the same percentage of every turn. The balancing
  pitch cancels in the difference, though.

Each source's systematic error can be a state of the filter, which the landmarks make observable:
`imu+bias` estimates the gyro bias, `wheels+scale` the heading's scale error, i.e. the effective
track width. The title shows the estimate; for the wheels also the track width that makes them agree with the
IMU. Both encoders count positive forward, as in the droid's odometry and drive controller; after a quarter turn
a warning says so if the wheels turn the other way than the IMU (an encoder wired the wrong way round).

In the simulation (gyro bias 0.26 deg/s, effective track width 8 % wider than nominal and a 3 % distance error,
a 15 s stop per lap, 5 minutes):

| `--heading` | NEES | mean position error | mean heading error | estimated |
|---|---|---|---|---|
| `imu` | 2.1 | 7.4 cm | 1.9 deg | |
| `imu+bias` | 2.1 | 7.2 cm | 1.1 deg | bias 0.29 +- 0.10 deg/s |
| `wheels` | 68 | 72 cm | 29 deg | (diverges: a systematic error isn't noise) |
| `wheels+scale` | 4.0 | 9.2 cm | 2.0 deg | scale -0.101 +- 0.008 (true -0.101) |

(The `wheels` row is with the wheels' earlier, smaller rotation noise, `a_rot` 0.12 and `b_rot` 0.1.)

Recordings keep the raw values (IMU heading, wheel turns, time steps), so `replay --heading ...` compares the
sources on the same real run. The numbers above depend on the simulation's errors; the real droid decides, and
on D-O it decided for **`wheels`, the default**. Five recorded runs on a real floor (2026-12-13, 86 to 212 s,
8 to 19 m), replayed with `--kinematics`; rejected = observations the gate threw away, spread = how far each
marker's observations scatter around it, seen from the filter's pose (median over the markers):

| `--heading` | rejected (mean of the runs) | rejected (worst run) | spread (mean of the runs) |
|---|---|---|---|
| `imu+bias` | 50 % | 53 % | 0.34 m |
| `imu` | 38 % | 48 % | 0.32 m |
| `wheels`, earlier noise (0.12 / 0.1) | 17 % | 31 % | 0.20 m |
| `wheels` | 8 % | 21 % | 0.18 m |

D-O's IMU heading turns about 15 % less than the wheels, the same at every turn rate (not clipping; which of the
two is off isn't settled yet), and its noise model expects 2 %: the filter grows overconfident in turns, and the
gate then throws away exactly the markers that would correct it. With the wheels' earlier noise the same
happened, less often.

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

The mount: `--cam-x`/`--cam-y`/`--cam-z` from the headbox pivot (the neck's upper axis; y + = left of the
centre line), `--cam-pitch` if the camera looks down, `--neck-length` if your neck differs from the model's.

`slam.py sim --body` simulates the body (balancing wobble, swinging neck, markers at 10 to 60 cm, 150 ms
latency). The correction is exact there: without measurement noise it takes the range error from 3 to 5 cm
RMS to zero. With the simulation's noise (sigma_r = 3 cm + 4 % of the range, about 13 cm RMS) the filter
hardly notices it: the chain matters once the camera measures better than its own mounting moves. That's
worth a minute in the lecture (model error against noise model).

## Tuning

The noise is set per heading source in `NOISE` in `ekf.py`, tuned in the simulation so the filter is consistent
(mean NEES about 2 to 4). Real odometry may need more: if many observations are rejected (the count is in
the title) the filter is overconfident, so raise `motion_noise`; `--no-gate` switches the outlier gate off.
