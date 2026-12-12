"""Where the data comes from: a simulation, the real droid (telemetry + camera), or a recording.

Every source delivers events, (t, kind, data) tuples with t in seconds:
    ('odom',  {'d': (dx, dy, dth), 'pose': (x, y, yaw),    increment in the robot frame; the droid's own
               'att': (pitch, roll, neck)})                 odometry pose, to plot dead reckoning; its attitude
                                                             and neck angle (if known), for the camera kinematics
    ('obs',   {'z': [(id, r, b), ...],                      markers seen in one camera frame: range and bearing
               'raw': [(id, X, Y, Z), ...]})                for a fixed camera, and the markers' positions in
                                                             the camera frame (for slam.py --kinematics)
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
from kinematics import CameraMount

WHEEL_RADIUS = 0.115            # m, D-O (WHEEL_CIRCUMFERENCE 722.566 mm): the axle's height above the floor


# ---------------------------------------------------------------------------------------------------------------
# Simulation
# ---------------------------------------------------------------------------------------------------------------
class SimSource:
    """A droid driving laps through a room with markers on the walls.

    The odometry has a scale error and heading drift, the camera a limited field of view, range noise and
    dropouts: enough that dead reckoning visibly drifts and the map visibly converges.
    """

    def __init__(self, speed=1.0, seed=1, room=(6.0, 4.0), n_markers=8, fov_deg=60, max_range=4.0,
                 odom_scale_err=0.04, yaw_drift_deg_s=0.2, obs_rate=10, odom_rate=20, v=0.3, body=False,
                 mount=None, latency=0.15):
        """body: simulate D-O's body as well -- balancing pitch oscillation, the neck swinging, the markers at
        different heights and a camera `latency` (s) -- so a fixed-camera model is wrong and --kinematics helps."""
        self.rng = np.random.default_rng(seed)
        self.body = body
        self.mount = mount or CameraMount()
        self.latency = latency if body else 0.0
        self.history = []                                              # (t, pose, attitude), for the latency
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
        self.scale = 1 + odom_scale_err
        self.drift = math.radians(yaw_drift_deg_s)
        self.dt_odom = 1 / odom_rate
        self.dt_obs = 1 / obs_rate
        self.t = 0.0
        self.next_obs = 0.0
        self.t0 = time.monotonic()
        self.r_noise = (0.03, 0.04)
        self.b_noise = math.radians(2.0)

    def _control(self):
        gx, gy = self.waypoints[self.wp]
        x, y, th = self.pose
        if math.hypot(gx - x, gy - y) < 0.3:
            self.wp = (self.wp + 1) % len(self.waypoints)
            gx, gy = self.waypoints[self.wp]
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
            # odometry: distance off by a scale factor plus noise, heading with drift plus noise
            d = v * dt * self.scale * (1 + self.rng.normal(0, 0.02))
            dth = w * dt + self.drift * dt + self.rng.normal(0, 0.002)
            oth = self.odom[2]
            self.odom += [d * math.cos(oth), d * math.sin(oth), dth]
            self.odom[2] = wrap(self.odom[2])
            att = self._attitude(self.t)
            events.append((self.t, 'odom', {'d': (d, 0.0, dth), 'pose': tuple(self.odom), 'att': att}))
            events.append((self.t, 'truth', {'pose': tuple(self.pose)}))
            self.history.append((self.t, self.pose.copy(), att))
            if len(self.history) > 100:
                self.history.pop(0)
            if self.t >= self.next_obs:
                self.next_obs = self.t + self.dt_obs
                obs = self._observe()
                if obs:
                    events.append((self.t, 'obs', obs))
        return events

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

    def run(self):
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.ser.write(f'rss telem dump {self.rate} base body\n'.encode())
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
            vals = f[5:]
            try:
                x, y, yaw = (float(vals[self.cols[c]]) for c in ('base.x', 'base.y', 'base.yaw'))
            except (ValueError, IndexError, KeyError):
                self.lost += 1                         # the packet with these channels was lost
                return
            self.frames += 1
            if self.prev is not None:
                px, py, pyaw = self.prev
                c, s = math.cos(pyaw), math.sin(pyaw)
                wx, wy = x - px, y - py
                d = (c * wx + s * wy, -s * wx + c * wy, wrap(yaw - pyaw))
                if math.hypot(d[0], d[1]) < 0.5:       # more is a reset of the droid's odometry, not motion
                    ev = {'d': d, 'pose': (x, y, yaw)}
                    try:
                        ev['att'] = tuple(float(vals[self.cols[c]]) for c in ('body.pitch', 'base.roll', 'body.neck_rel'))
                    except (ValueError, IndexError, KeyError):
                        pass                           # body packet lost: this increment comes without attitude
                    self.q.put((t, 'odom', ev))
            self.prev = (x, y, yaw)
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
    Without a calibration file the focal length is guessed from a 60 degree horizontal field of view.
    """

    def __init__(self, marker_size=0.15, calib='calib.npz', dictionary='DICT_4X4_50', mount=None, max_range=5.0):
        import cv2
        self.cv2 = cv2
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)),
                                                cv2.aruco.DetectorParameters())
        s = marker_size / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)
        self.K, self.dist = load_calibration(calib) if calib else (None, None)
        self.mount = mount or CameraMount()
        self.max_range = max_range

    def measure(self, img, annotate=True):
        """([(id, r, b), ...], [(id, X, Y, Z), ...]) for the markers in img (BGR); draws them in if annotate."""
        cv2 = self.cv2
        if self.K is None:
            h, w = img.shape[:2]
            f = (w / 2) / math.tan(math.radians(30))
            self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
            self.dist = np.zeros(5)
            print(f'No calibration: assuming f = {f:.0f} px for {w}x{h}. Run calibrate.py for real ranges.')
        corners, ids, _ = self.detector.detectMarkers(img)
        z, raw = [], []
        if ids is None:
            return z, raw
        if annotate:
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
        for c, mid in zip(corners, ids.flatten()):
            ok, rvec, tvec = cv2.solvePnP(self.obj, c.reshape(4, 2), self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            t3 = [float(v) for v in tvec.flatten()]
            r, b = self.mount.range_bearing(t3)
            if r > self.max_range:
                continue
            z.append((int(mid), r, b))
            raw.append((int(mid), *t3))
            if annotate:
                cv2.drawFrameAxes(img, self.K, self.dist, rvec, tvec, 0.05)
                p = c.reshape(4, 2).mean(axis=0).astype(int)
                cv2.putText(img, f'{r:.2f} m {math.degrees(b):+.0f} deg', (int(p[0]) - 40, int(p[1]) + 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        return z, raw


class MarkerCamera(threading.Thread):
    """Reads frames as fast as they come (so there's never a backlog: OpenCV would otherwise hand out old
    buffered frames), measures the markers and queues an 'obs' event per frame with markers."""

    def __init__(self, url, out_queue, writer=None, **detector_args):
        super().__init__(daemon=True)
        import cv2
        self.cv2 = cv2
        self.url = int(url) if str(url).isdigit() else url
        self.q = out_queue
        self.cap = cv2.VideoCapture(self.url)
        if not self.cap.isOpened():
            raise RuntimeError(f'Cannot open camera {url}')
        self.detector = MarkerDetector(**detector_args)
        self.latest = None
        self.lock = threading.Lock()
        self.running = True
        self.fps = 0.0
        self.writer = writer

    def run(self):
        cv2 = self.cv2
        n, t_fps = 0, time.monotonic()
        while self.running:
            ok, img = self.cap.read()
            t = time.monotonic()
            if not ok:
                time.sleep(0.05)
                continue
            z, raw = self.detector.measure(img)
            if z:
                self.q.put((t, 'obs', {'z': z, 'raw': raw}))
            n += 1
            if t - t_fps > 1:
                self.fps, n, t_fps = n / (t - t_fps), 0, t
            cv2.putText(img, f'{self.fps:.1f} fps', (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            if self.writer is not None:
                self.writer.write(img)
            with self.lock:
                self.latest = img

    def frame(self):
        with self.lock:
            return self.latest

    def stop(self):
        self.running = False
        self.join(timeout=1)
        self.cap.release()
        if self.writer is not None:
            self.writer.close()


def load_calibration(path):
    try:
        c = np.load(path)
        return c['K'], c['dist']
    except (OSError, KeyError):
        return None, None


class LiveSource:
    """Telemetry and camera together; either may be missing (camera only = SLAM without odometry)."""

    def __init__(self, port=None, cam=None, rate=20, **cam_args):
        self.q = queue.Queue()
        self.telem = TelemetryReader(port, self.q, rate) if port else None
        self.cam = MarkerCamera(cam, self.q, **cam_args) if cam is not None else None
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
        events.sort(key=lambda e: e[0])
        return events

    def frame(self):
        return self.cam.frame() if self.cam else None

    def status(self):
        s = []
        if self.telem:
            s.append(f'telemetry {self.telem.frames} frames, {self.telem.lost} lost {self.telem.last_status}')
        if self.cam:
            s.append(f'camera {self.cam.fps:.1f} fps')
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
    def __init__(self, path, speed=1.0):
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
            self.events.append((t, kind, r))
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
