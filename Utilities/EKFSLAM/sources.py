"""Where the data comes from: a simulation, the real droid (telemetry + camera), or a recording.

Every source delivers events, (t, kind, data) tuples with t in seconds:
    ('odom',  {'ds': m, 'dt': s,                           distance driven (encoders) in dt seconds;
               'dth_imu': rad,                              the IMU's heading change;
               'dphi': (left, right) | None,                the wheels' turns (rad, encoders), for 'wheels';
               'pose': (x, y, yaw),                         the droid's own odometry pose (dead reckoning);
               'att': (pitch, roll, neck)})                 attitude and neck angle, for the camera kinematics
    ('obs',   {'z': [(id, r, b), ...],                      markers seen in one camera frame: range and bearing
               'raw': [(id, X, Y, Z), ...],                 for a fixed camera, and the markers' positions in
               'stamp': 'droid'|'cam'|'arrival',            the camera frame (for slam.py --kinematics); where
               'lat': s})                                   the time came from and the latency taken off it
The time t of an event is when it happened (an image: when it was taken), on the laptop's clock
(time.monotonic()), as far as the time stamps allow (timebase.py). Sources hand the events out in that order.
    ('truth', {'pose': (x, y, yaw), 'landmarks': {...}})    simulation only
and, for display only, `frame()` returns the latest annotated camera image (or None).
"""

import json
import math
import queue
import threading
import time

import numpy as np

from ekf import wrap
from kinematics import AttitudeHistory, CameraMount
from lens import fisheye_undistort
from timebase import ClockMap, MJPEGReader, ReorderBuffer, Unwrap

# How much older an image is than its time says, by where the time came from (slam.py --latency overrides):
#   droid    X-Droid-Time from the HeadCam firmware, synchronised with the droid over I2C: same clock as telemetry
#   cam      X-Timestamp, the camera's own clock mapped by minimum delay: the rest is the difference between the
#            shortest delays of an image (Wi-Fi, ~30 KB) and of a telemetry frame
#   arrival  no time stamp: when the image arrived
DEFAULT_LATENCY = {'droid': 0.0, 'cam': 0.03, 'arrival': 0.15}

WHEEL_RADIUS = 0.115            # m, D-O (WHEEL_CIRCUMFERENCE 722.566 mm): the axle's height above the floor
TRACK_WIDTH = 0.095             # m, D-O (WHEEL_DISTANCE): between the wheels' contact points, nominally


class OrderedEvents:
    """ReorderBuffer plus the droid's attitude: an observation leaves the buffer with 'att', the attitude
    interpolated to the moment the image was taken -- from telemetry that may have arrived after the image."""

    def __init__(self, hold):
        self.buffer = ReorderBuffer(hold)
        self.attitude = AttitudeHistory(keep=30.0)

    def push(self, events):
        for t, kind, data in events:
            if kind == 'odom' and 'att' in data:
                self.attitude.add(t, *data['att'])
        self.buffer.push(events)

    def pop(self, now):
        out = self.buffer.pop(now)
        for t, kind, data in out:
            if kind == 'obs':
                att = self.attitude.at(t)
                if att is not None:
                    data['att'] = att
        return out

    @property
    def late(self):
        return self.buffer.late


def attach_attitude(events):
    """The same for a whole recording (sorted by time)."""
    hist = AttitudeHistory(keep=float('inf'))
    for t, kind, data in events:
        if kind == 'odom' and 'att' in data:
            hist.add(t, *data['att'])
    for t, kind, data in events:
        if kind == 'obs':
            att = hist.at(t)
            if att is not None:
                data['att'] = att
            else:
                data.pop('att', None)


# ---------------------------------------------------------------------------------------------------------------
# Simulation
# ---------------------------------------------------------------------------------------------------------------
class SimSource:
    """A droid driving laps through a room with markers on the walls.

    Each lap it stops for `stop_s` seconds. The odometry has the errors of the real sensors: the encoders' distance
    a scale error, the IMU's heading a gyro bias (it drifts with time, also while standing), the wheels' heading
    a wrong effective track width and slip (it drifts with turning). The camera has a limited field of view,
    range noise and dropouts.
    """

    def __init__(self, speed=1.0, seed=1, room=(6.0, 4.0), n_markers=8, fov_deg=60, max_range=4.0,
                 scale_err=0.03, gyro_bias_deg_s=0.3, track_err=0.08, slip=0.05, stop_s=15.0,
                 obs_rate=10, odom_rate=20, v=0.3, body=False, mount=None, latency=0.15):
        """body: simulate D-O's body as well -- balancing pitch oscillation, the neck swinging, the markers at
        different heights and a camera `latency` (s) -- so a fixed-camera model is wrong and --kinematics helps."""
        self.rng = np.random.default_rng(seed)
        self.body = body
        self.mount = mount or CameraMount()
        self.latency = latency if body else 0.0
        self.history = []                                              # (t, pose, attitude), for the latency
        self.buffer = OrderedEvents(hold=self.latency + 0.1)
        self.speed = speed
        w, h = room
        # markers spread along the walls (id: position)
        per = 2 * (w + h)
        self.landmarks = {}
        for i in range(n_markers):
            s = (i + 0.5) * per / n_markers
            if s < w:            p = (s, 0)
            elif s < w + h:      p = (w, s - w)
            elif s < 2 * w + h:  p = (2 * w + h - s, h)
            else:                p = (0, per - s)
            self.landmarks[i] = (p[0] - w / 2, p[1] - h / 2)          # room centred on the origin
        # marker heights above the axle: 10 to 60 cm above the floor when the body is simulated
        self.heights = {i: (self.rng.uniform(0.10, 0.60) - WHEEL_RADIUS if body else
                            self.mount.neck_length + self.mount.z) for i in self.landmarks}
        # a rounded rectangle inside the room, driven anticlockwise
        mx, my = w / 2 - 1.0, h / 2 - 1.0
        self.waypoints = [(mx, -my), (mx, my), (-mx, my), (-mx, -my)]
        self.wp = 0
        self.pose = np.array([-mx, -my, 0.0])                         # true pose
        self.odom = self.pose.copy()                                   # what the droid's odometry says
        self.v = v
        self.fov = math.radians(fov_deg)
        self.max_range = max_range
        self.scale = 1 + scale_err
        self.bias = math.radians(gyro_bias_deg_s)                     # changes slowly (random walk)
        self.track = TRACK_WIDTH * (1 + track_err)                     # the real effective track width
        self.slip = slip
        self.stop_s = stop_s
        self.stop_until = None
        self.dt_odom = 1 / odom_rate
        self.dt_obs = 1 / obs_rate
        self.t = 0.0
        self.next_obs = 0.0
        self.t0 = time.monotonic()
        self.r_noise = (0.03, 0.04)
        self.b_noise = math.radians(2.0)

    def _control(self):
        if self.stop_until is not None:
            if self.t < self.stop_until:
                return 0.0, 0.0
            self.stop_until = None
        gx, gy = self.waypoints[self.wp]
        x, y, th = self.pose
        if math.hypot(gx - x, gy - y) < 0.3:
            self.wp = (self.wp + 1) % len(self.waypoints)
            gx, gy = self.waypoints[self.wp]
            if self.wp == 1 and self.stop_s > 0:                      # a pause on each lap
                self.stop_until = self.t + self.stop_s
                return 0.0, 0.0
        err = wrap(math.atan2(gy - y, gx - x) - th)
        return self.v * max(0.0, math.cos(err)), max(-1.0, min(1.0, 2.0 * err))

    def poll(self):
        """Events up to the current (scaled) wall-clock time."""
        events = []
        now = (time.monotonic() - self.t0) * self.speed
        while self.t + self.dt_odom <= now:
            self.t += self.dt_odom
            v, w = self._control()
            dt = self.dt_odom
            # truth
            th = self.pose[2]
            self.pose += [v * dt * math.cos(th), v * dt * math.sin(th), w * dt]
            self.pose[2] = wrap(self.pose[2])
            # encoders: each wheel's distance with a scale error, noise, and slip when turning; the wheels'
            # heading change is the difference over the nominal track width, while the real one is wider
            ns = self.rng.normal(0, 0.02)
            sl = (v * dt - w * dt * self.track / 2) * self.scale * (1 + ns)
            sr = (v * dt + w * dt * self.track / 2) * self.scale * (1 + ns)
            scrub = self.slip * abs(w * dt) * self.track / 2
            sl += self.rng.normal(0, scrub + 0.0002 * (v > 0))
            sr += self.rng.normal(0, scrub + 0.0002 * (v > 0))
            ds = (sl + sr) / 2
            dphi = (sl / WHEEL_RADIUS, sr / WHEEL_RADIUS)
            # IMU: true turn plus the gyro's bias and noise
            self.bias += self.rng.normal(0, math.radians(0.002)) * math.sqrt(dt)
            dth_imu = w * dt + self.bias * dt + self.rng.normal(0, 0.001 * math.sqrt(dt))
            # the droid's own odometry: encoder distance along the IMU heading
            oth = self.odom[2] + dth_imu / 2
            self.odom += [ds * math.cos(oth), ds * math.sin(oth), dth_imu]
            self.odom[2] = wrap(self.odom[2])
            att = self._attitude(self.t)
            events.append((self.t, 'odom', {'ds': ds, 'dt': dt, 'dth_imu': dth_imu, 'dphi': dphi,
                                            'pose': tuple(self.odom), 'att': att}))
            events.append((self.t, 'truth', {'pose': tuple(self.pose)}))
            self.history.append((self.t, self.pose.copy(), att))
            if len(self.history) > 100:
                self.history.pop(0)
            if self.t >= self.next_obs and self.t - self.latency >= self.history[0][0]:   # none from before the start
                self.next_obs = self.t + self.dt_obs
                obs = self._observe()
                if obs:
                    # arrives `latency` after it was taken, with the time it was taken (as HeadCam stamps it)
                    events.append((self.t - self.latency, 'obs', {**obs, 'stamp': 'droid', 'lat': 0.0}))
        self.buffer.push(events)
        return self.buffer.pop(now)

    def _attitude(self, t):
        """Balancing wobble (a few degrees at about 1.3 Hz) and a slowly swinging neck (up to 15 degrees)."""
        if not self.body:
            return (0.0, 0.0, 0.0)
        pitch = math.radians(3.0) * math.sin(2 * math.pi * 1.3 * t) + math.radians(1.5) * math.sin(2 * math.pi * 0.31 * t)
        roll = math.radians(1.0) * math.sin(2 * math.pi * 0.7 * t)
        neck = math.radians(15.0) * math.sin(2 * math.pi * 0.08 * t)
        return (pitch, roll, neck)

    def _observe(self):
        # the image was taken `latency` ago: pose and attitude from then
        tc = self.t - self.latency
        _, pose, att = min(self.history, key=lambda h: abs(h[0] - tc))
        x, y, th = pose
        z, raw = [], []
        for mid, (mx, my) in self.landmarks.items():
            r = math.hypot(mx - x, my - y)
            b = wrap(math.atan2(my - y, mx - x) - th)
            if r > self.max_range or abs(b) > self.fov / 2 or self.rng.random() < 0.2:
                continue
            # noisy range and bearing as the camera would see them, then the marker in the camera frame
            r += self.rng.normal(0, self.r_noise[0] + self.r_noise[1] * r)
            b += self.rng.normal(0, self.b_noise)
            tvec = self.mount.to_camera((r * math.cos(b), r * math.sin(b), self.heights[mid]), *att)
            raw.append((mid, *(float(v) for v in tvec)))
            z.append((mid, *self.mount.range_bearing(tvec)))           # what a fixed camera makes of it
        return {'z': z, 'raw': raw} if z else None

    def frame(self):
        return None

    def close(self):
        pass


# ---------------------------------------------------------------------------------------------------------------
# The real droid: telemetry over the left Monaco remote's USB console
# ---------------------------------------------------------------------------------------------------------------
class TelemetryReader(threading.Thread):
    """Reads "$TH"/"$TF" lines from the remote (firmware with "rss telem dump") and turns the droid's odometry
    pose (base.x, base.y, base.yaw) into increments in the robot frame.

    Differences of consecutive poses don't accumulate the 1 cm quantisation of base.x/base.y, and a lost frame
    only makes one increment bigger.
    """

    def __init__(self, port, out_queue, rate=20, baud=921600):
        super().__init__(daemon=True)
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.q = out_queue
        self.rate = rate
        self.cols = None
        self.prev = None
        self.running = True
        self.frames = 0
        self.lost = 0
        self.last_status = ''
        self.clock = ClockMap()             # the droid's clock -> the laptop's
        self.unwrap = Unwrap(65536)         # "$TF" carries the droid's milliseconds in 16 bits
        self.last_ms = None                 # the last frame's droid time, unwrapped (ms)

    def droid_to_local(self, droid_ms):
        """A time on the droid's clock (ms, full width, e.g. HeadCam's X-Droid-Time) -> laptop time (s), or None
        before the first telemetry frame."""
        if self.last_ms is None or self.clock.offset is None:
            return None
        return self.clock.to_local(self.unwrap.near(droid_ms, self.last_ms) / 1000.0)

    def run(self):
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.ser.write(f'rss telem dump {self.rate} base body drive\n'.encode())
        buf = b''
        while self.running:
            buf += self.ser.read(self.ser.in_waiting or 1)
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                self._line(line.decode(errors='replace').strip(), time.monotonic())

    def _line(self, line, t):
        i = line.find('$T')
        if i < 0:
            if line and not line.startswith('>'):
                self.last_status = line
            return
        f = line[i:].split(',')
        if f[0] == '$TH':
            self.cols = {name: k for k, name in enumerate(f[1:])}
            self.prev = None
        elif f[0] == '$TF' and self.cols is not None:
            try:
                ms = self.unwrap(int(f[2]))
            except (ValueError, IndexError):
                return
            self.last_ms = ms
            self.clock.add(ms / 1000.0, t)
            t = self.clock.to_local(ms / 1000.0)      # when the droid sent it, on the laptop's clock
            vals = f[5:]
            try:
                x, y, yaw = (float(vals[self.cols[c]]) for c in ('base.x', 'base.y', 'base.yaw'))
            except (ValueError, IndexError, KeyError):
                self.lost += 1                         # the packet with these channels was lost
                return
            self.frames += 1
            wheels = None
            try:
                wheels = (float(vals[self.cols['drive.wheelL_ang']]), float(vals[self.cols['drive.wheelR_ang']]))
            except (ValueError, IndexError, KeyError):
                pass                                   # drive packet lost or channels missing
            if self.prev is not None:
                pms, px, py, pyaw, pwheels = self.prev
                dth = wrap(yaw - pyaw)
                mid = pyaw + dth / 2
                wx, wy = x - px, y - py
                ds = math.cos(mid) * wx + math.sin(mid) * wy   # the distance along the heading (encoders)
                if abs(ds) < 0.5:                      # more is a reset of the droid's odometry, not motion
                    ev = {'ds': ds, 'dt': (ms - pms) / 1000.0, 'dth_imu': dth, 'pose': (x, y, yaw), 'dphi': None}
                    if wheels is not None and pwheels is not None:
                        ev['dphi'] = (wrap(wheels[0] - pwheels[0]), wrap(wheels[1] - pwheels[1]))
                    try:
                        ev['att'] = tuple(float(vals[self.cols[c]]) for c in ('body.pitch', 'base.roll', 'body.neck_rel'))
                    except (ValueError, IndexError, KeyError):
                        pass                           # body packet lost: this increment comes without attitude
                    self.q.put((t, 'odom', ev))
            self.prev = (ms, x, y, yaw, wheels)
        elif f[0] == '$TW':
            self.last_status = line[i:]

    def stop(self):
        self.running = False
        try:
            self.ser.write(b'rss telem stop\n')
            time.sleep(0.1)
            self.ser.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------------------------------------------
# The real droid: ESP32-CAM (or any camera OpenCV opens) + ArUco markers
# ---------------------------------------------------------------------------------------------------------------
class MarkerDetector:
    """Finds ArUco markers in an image and measures range and bearing to each in the robot frame.

    Camera frame (OpenCV): X right, Y down, Z forward. Robot frame (REP-103): x forward, y left.
    mount: where the camera sits (kinematics.CameraMount); range and bearing are for the droid standing upright
    with the neck straight -- slam.py --kinematics recomputes them from the raw positions with the real attitude.
    The lens model comes from the calibration file (calibrate.py, ordinary or --fisheye). Without one the focal
    length is guessed from fov (horizontal, degrees), for an ordinary lens or, with fisheye, an equidistant one.
    A fisheye image is not undistorted as a whole: the markers are found in the raw image, and only their corners
    are undistorted, then the pose is solved on those.
    """

    def __init__(self, marker_size=0.15, calib='calib.npz', dictionary='DICT_4X4_50', mount=None, max_range=5.0,
                 fov=None, fisheye=False):
        import cv2
        self.cv2 = cv2
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX    # small, distorted markers: every px counts
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)),
                                                params)
        s = marker_size / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)
        self.K, self.dist, model = load_calibration(calib) if calib else (None, None, None)
        self.fisheye = (model == 'fisheye') if model else fisheye
        self.fov = fov if fov else (120.0 if self.fisheye else 60.0)
        self.mount = mount or CameraMount()
        self.max_range = max_range

    def guess_intrinsics(self, w, h):
        half = math.radians(self.fov) / 2
        if self.fisheye:
            f = (w / 2) / half                     # equidistant: r = f * angle
            self.dist = np.zeros(4)
        else:
            f = (w / 2) / math.tan(half)
            self.dist = np.zeros(5)
        self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
        print(f'No calibration: assuming f = {f:.0f} px for {w}x{h} ({"fisheye, " if self.fisheye else ""}'
              f'{self.fov:.0f} deg). Run calibrate.py for real ranges.')

    def solve(self, c):
        """(ok, rvec, tvec) of a marker from its 4 image corners."""
        cv2 = self.cv2
        if self.fisheye:
            und = fisheye_undistort(c.reshape(4, 2), self.K, self.dist)     # lens.py: no limit at 90 degrees
            return cv2.solvePnP(self.obj, und, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        return cv2.solvePnP(self.obj, c.reshape(4, 2), self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)

    def draw_axes(self, img, rvec, tvec, length=0.05):
        cv2 = self.cv2
        if not self.fisheye:
            cv2.drawFrameAxes(img, self.K, self.dist, rvec, tvec, length)
            return
        pts = np.array([[[0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length]]], dtype=np.float64)
        p, _ = cv2.fisheye.projectPoints(pts, rvec, tvec, self.K, self.dist)
        p = p.reshape(-1, 2).astype(int)
        for end, colour in ((1, (0, 0, 255)), (2, (0, 255, 0)), (3, (255, 0, 0))):
            cv2.line(img, tuple(int(v) for v in p[0]), tuple(int(v) for v in p[end]), colour, 2)

    def measure(self, img, annotate=True):
        """([(id, r, b), ...], [(id, X, Y, Z), ...]) for the markers in img (BGR); draws them in if annotate."""
        cv2 = self.cv2
        if self.K is None:
            h, w = img.shape[:2]
            self.guess_intrinsics(w, h)
        corners, ids, _ = self.detector.detectMarkers(img)
        z, raw = [], []
        if ids is None:
            return z, raw
        if annotate:
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
        for c, mid in zip(corners, ids.flatten()):
            ok, rvec, tvec = self.solve(c)
            if not ok:
                continue
            t3 = [float(v) for v in tvec.flatten()]
            r, b = self.mount.range_bearing(t3)
            if r > self.max_range:
                continue
            z.append((int(mid), r, b))
            raw.append((int(mid), *t3))
            if annotate:
                self.draw_axes(img, rvec, tvec)
                p = c.reshape(4, 2).mean(axis=0).astype(int)
                cv2.putText(img, f'{r:.2f} m {math.degrees(b):+.0f} deg', (int(p[0]) - 40, int(p[1]) + 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        return z, raw


class MarkerCamera(threading.Thread):
    """Reads images as fast as they come (no backlog of old images), measures the markers and queues an 'obs'
    event per image with markers, timed as well as the stream allows:

    - an http:// MJPEG stream is read with MJPEGReader: X-Droid-Time (HeadCam firmware with the droid's clock
      over I2C) or X-Timestamp (the camera's clock; ESP32 CameraWebServer) give the time the image was taken;
    - anything else (a webcam, a stream without stamps) is timed by arrival, as before.
    """

    def __init__(self, url, out_queue, writer=None, telemetry=None, latency=None, **detector_args):
        super().__init__(daemon=True)
        import cv2
        self.cv2 = cv2
        self.url = int(url) if str(url).isdigit() else url
        self.q = out_queue
        self.telemetry = telemetry
        self.latency = latency
        self.mjpeg = isinstance(self.url, str) and self.url.startswith('http')
        if self.mjpeg:
            self.reader = MJPEGReader(self.url)
        else:
            self.cap = cv2.VideoCapture(self.url)
            if not self.cap.isOpened():
                raise RuntimeError(f'Cannot open camera {url}')
        self.clock = ClockMap()
        self.detector = MarkerDetector(**detector_args)
        self.latest = None
        self.lock = threading.Lock()
        self.running = True
        self.fps = 0.0
        self.stamp = 'arrival'
        self.writer = writer

    def _frames(self):
        if self.mjpeg:
            for data, headers, arrival in self.reader:
                img = self.cv2.imdecode(np.frombuffer(data, np.uint8), self.cv2.IMREAD_COLOR)
                if img is not None:
                    yield img, headers, arrival
                if not self.running:
                    return
        else:
            while self.running:
                ok, img = self.cap.read()
                if ok:
                    yield img, {}, time.monotonic()
                else:
                    time.sleep(0.05)

    def timestamp(self, headers, arrival):
        """(time the image was taken on the laptop's clock, where that came from, latency taken off)."""
        t, kind = arrival, 'arrival'
        if 'x-droid-time' in headers and self.telemetry is not None:
            try:
                local = self.telemetry.droid_to_local(float(headers['x-droid-time']))
            except ValueError:
                local = None
            if local is not None:
                t, kind = local, 'droid'
        if kind == 'arrival' and 'x-timestamp' in headers:
            try:
                stamp = float(headers['x-timestamp'])
                self.clock.add(stamp, arrival)
                t, kind = self.clock.to_local(stamp), 'cam'
            except ValueError:
                pass
        lat = DEFAULT_LATENCY[kind] if self.latency is None else self.latency
        return t - lat, kind, lat

    def run(self):
        cv2 = self.cv2
        n, t_fps = 0, time.monotonic()
        for img, headers, arrival in self._frames():
            t, self.stamp, lat = self.timestamp(headers, arrival)
            z, raw = self.detector.measure(img)
            if z:
                self.q.put((t, 'obs', {'z': z, 'raw': raw, 'stamp': self.stamp, 'lat': lat}))
            n += 1
            if arrival - t_fps > 1:
                self.fps, n, t_fps = n / (arrival - t_fps), 0, arrival
            cv2.putText(img, f'{self.fps:.1f} fps, time: {self.stamp}', (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0), 1)
            if self.writer is not None:
                self.writer.write(img)
            with self.lock:
                self.latest = img

    def frame(self):
        with self.lock:
            return self.latest

    def stop(self):
        self.running = False
        if self.mjpeg:
            self.reader.close()
        self.join(timeout=1)
        if not self.mjpeg:
            self.cap.release()
        if self.writer is not None:
            self.writer.close()


def load_calibration(path):
    """(K, dist, model) from calibrate.py's file; model is 'pinhole' or 'fisheye' (files without one: pinhole)."""
    try:
        c = np.load(path)
        model = str(c['model']) if 'model' in c.files else 'pinhole'
        return c['K'], c['dist'], model
    except (OSError, KeyError):
        return None, None, None


class LiveSource:
    """Telemetry and camera together; either may be missing (camera only = SLAM without odometry)."""

    def __init__(self, port=None, cam=None, rate=20, hold=0.3, **cam_args):
        """hold: how long events wait to be put in order (s): longer than the camera's delay."""
        self.q = queue.Queue()
        self.buffer = OrderedEvents(hold)
        self.telem = TelemetryReader(port, self.q, rate) if port else None
        self.cam = MarkerCamera(cam, self.q, telemetry=self.telem, **cam_args) if cam is not None else None
        for th in (self.telem, self.cam):
            if th:
                th.start()

    def poll(self):
        events = []
        while True:
            try:
                events.append(self.q.get_nowait())
            except queue.Empty:
                break
        self.buffer.push(events)
        return self.buffer.pop(time.monotonic())

    def frame(self):
        return self.cam.frame() if self.cam else None

    def status(self):
        s = []
        if self.telem:
            s.append(f'telemetry {self.telem.frames} frames, {self.telem.lost} lost {self.telem.last_status}')
        if self.cam:
            s.append(f'camera {self.cam.fps:.1f} fps, time {self.cam.stamp}')
        if self.buffer.late:
            s.append(f'{self.buffer.late} late')
        return ' | '.join(s)

    def close(self):
        for th in (self.telem, self.cam):
            if th:
                th.stop()


# ---------------------------------------------------------------------------------------------------------------
# Recording and replay
# ---------------------------------------------------------------------------------------------------------------
class Recorder:
    """Writes the events as JSON lines; with replay, a run can be shown again exactly as it happened."""

    def __init__(self, path):
        self.f = open(path, 'w', buffering=1)    # line-buffered: a crash keeps what was recorded
        self.t0 = None

    def write(self, events):
        for t, kind, data in events:
            if self.t0 is None:
                self.t0 = t
            self.f.write(json.dumps({'t': round(t - self.t0, 4), 'kind': kind, **data}) + '\n')

    def close(self):
        self.f.close()


class ReplaySource:
    def __init__(self, path, speed=1.0, latency=None):
        """latency: take this instead of the recorded latency off the observations' times."""
        with open(path) as f:
            rows = [json.loads(l) for l in f if l.strip()]
        self.events = []
        for r in rows:
            t, kind = r.pop('t'), r.pop('kind')
            if kind == 'obs':
                r['z'] = [tuple(z) for z in r['z']]
                if 'raw' in r:
                    r['raw'] = [tuple(z) for z in r['raw']]
            if 'att' in r:
                r['att'] = tuple(r['att'])
            if kind == 'odom' and 'd' in r and 'ds' not in r:     # a recording from before the heading sources
                dx, dy, dth = r.pop('d')
                r.update(ds=math.copysign(math.hypot(dx, dy), dx), dth_imu=dth, dphi=None, dt=None)
            if kind == 'odom' and r.get('dphi') is not None:
                r['dphi'] = tuple(r['dphi'])
            if kind == 'obs' and latency is not None:
                t += r.get('lat', 0.0) - latency
                r['lat'] = latency
            self.events.append((t, kind, r))
        self.events.sort(key=lambda e: e[0])
        attach_attitude(self.events)
        self.i = 0
        self.speed = speed
        self.t0 = time.monotonic()

    def poll(self):
        now = (time.monotonic() - self.t0) * self.speed
        out = []
        while self.i < len(self.events) and self.events[self.i][0] <= now:
            out.append(self.events[self.i])
            self.i += 1
        return out

    def done(self):
        return self.i >= len(self.events)

    def frame(self):
        return None

    def close(self):
        pass
