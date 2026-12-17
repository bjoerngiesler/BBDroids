#!/usr/bin/env python3
"""EKF-SLAM demo: D-O with a camera in its head, ArUco markers as landmarks.

    python slam.py sim                                    simulated droid and room (no hardware)
    python slam.py live --port /dev/cu.usbmodem1101 --cam http://192.168.4.1:81/stream --record run.jsonl
    python slam.py live --cam 0                           laptop webcam, no odometry (to test the markers)
    python slam.py replay run.jsonl                       a recorded run again
    python slam.py sim --body                             with D-O's pitch, neck and camera latency simulated
    python slam.py replay run.jsonl --heading wheels+scale       heading from the encoders, track width estimated
    python slam.py replay run.jsonl --kinematics --latency 0.05  ... corrected through the kinematic chain

Keys in the window: space = pause, r = restart the filter, q = quit.
"""

import argparse
import math
import time

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Ellipse

from ekf import HEADINGS, EKFSLAM, wrap
from heading import Increments
from kinematics import CameraMount
from sources import LiveSource, Recorder, ReplaySource, SimSource


def cov_ellipse(mean, cov, n_sigma=2.0, **kw):
    vals, vecs = np.linalg.eigh(cov)
    vals = np.maximum(vals, 1e-12)
    angle = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
    return Ellipse(mean, 2 * n_sigma * math.sqrt(vals[1]), 2 * n_sigma * math.sqrt(vals[0]), angle=angle, **kw)


def compose(a, b):
    """Pose a followed by pose b (both (x, y, theta))."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class Demo:
    def __init__(self, source, ekf_args, recorder=None, start_pose=(0.0, 0.0, 0.0), truth_landmarks=None,
                 mount=None, kinematics=False, track=None):
        """kinematics: recompute each observation from the marker's position in the camera frame with the droid's
        pitch, roll and neck angle when the image was taken (see kinematics.py)."""
        self.mount = mount or CameraMount()
        self.kinematics = kinematics
        self.track = track
        self.stamp = None
        self.source = source
        self.recorder = recorder
        self.ekf_args = ekf_args
        self.start_pose = start_pose
        self.truth_landmarks = truth_landmarks
        self.paused = False
        self.quit = False
        self.reset()
        self._setup_plot()

    def reset(self):
        self.ekf = EKFSLAM(**self.ekf_args)
        self.ekf.mu[:3] = self.start_pose
        self.increments = Increments(self.ekf.heading, **({'track': self.track} if self.track else {}))
        self.ekf_path, self.odom_path, self.true_path = [], [], []
        self.odom0 = None                  # first odometry pose: the droid's odometry is drawn from start_pose
        self.sigma_t, self.sigma_v = [], []
        self.trace_t, self.trace_all, self.trace_robot, self.trace_map = [], [], [], []
        self.new_lm_t = []                 # times a landmark entered the state (the trace jumps up)
        self.t0 = None
        self.n_obs = self.n_new = self.n_rej = 0
        self.last_seen = {}
        self.n_kin = self.n_nokin = 0      # observations corrected through the chain / without attitude data

    # --- data ----------------------------------------------------------------------------------------------------
    def handle(self, events):
        if self.recorder:
            self.recorder.write([e for e in events if e[1] in ('odom', 'obs')])
        for t, kind, data in events:
            if self.t0 is None:
                self.t0 = t
            if kind == 'odom':
                self.ekf.predict(*self.increments(t, data))
                p = data['pose']
                if self.odom0 is None:
                    self.odom0 = inverse(p)
                self.odom_path.append(compose(self.start_pose, compose(self.odom0, p))[:2])
                self.ekf_path.append(self.ekf.mu[:2].copy())
                S = self.ekf.Sigma[:2, :2]
                self.sigma_t.append(t - self.t0)
                self.sigma_v.append(math.sqrt(max(np.trace(S), 0)))
                self._record_trace(t)
            elif kind == 'obs':
                for mid, r, b in self._measurements(t, data):
                    res = self.ekf.observe(mid, r, b)
                    self.n_obs += 1
                    self.n_new += res == 'new'
                    self.n_rej += res == 'rejected'
                    self.last_seen[mid] = t
                    if res == 'new':
                        self.new_lm_t.append(t - self.t0)
                self._record_trace(t)
                self.now = t
            elif kind == 'truth':
                self.true_path.append(data['pose'][:2])
            self.now = t

    def _record_trace(self, t):
        d = np.diag(self.ekf.Sigma)
        nr = self.ekf.nr
        self.trace_t.append(t - self.t0)
        self.trace_all.append(d.sum())
        self.trace_robot.append(d[:nr].sum())
        self.trace_map.append(d[nr:].sum())

    def _measurements(self, t, data):
        if data.get('stamp'):
            self.stamp = (data['stamp'], data.get('lat') or 0.0)
        if not self.kinematics or 'raw' not in data:
            return data['z']
        att = data.get('att')              # interpolated by the source, from telemetry around the image's time
        if att is None:                    # no telemetry around then: the fixed-camera values
            self.n_nokin += len(data['z'])
            return data['z']
        self.n_kin += len(data['raw'])
        return [(mid, *self.mount.range_bearing((X, Y, Z), *att)) for mid, X, Y, Z in data['raw']]

    # --- display -------------------------------------------------------------------------------------------------
    def _setup_plot(self):
        has_cam = isinstance(self.source, LiveSource) and self.source.cam is not None
        self.fig = plt.figure(figsize=(16, 9.5))
        gs = self.fig.add_gridspec(3, 3, width_ratios=[3.2, 1, 1], height_ratios=[1.2, 1, 1])
        self.ax = self.fig.add_subplot(gs[:, 0])
        self.ax_cam = self.fig.add_subplot(gs[0, 1:]) if has_cam else None
        self.ax_corr = self.fig.add_subplot(gs[0, 1:]) if not has_cam else None
        self.ax_cov = self.fig.add_subplot(gs[1, 1])
        self.ax_sig = self.fig.add_subplot(gs[1, 2])
        self.ax_tr = self.fig.add_subplot(gs[2, 1:])
        for ax in (self.ax, self.ax_cam or self.ax_corr, self.ax_cov, self.ax_sig):
            ax.set_title('x\nx' if ax is self.ax else 'x')   # reserve room for the titles drawn later
        self.cam_img = None
        self.fig.canvas.mpl_connect('key_press_event', self._key)
        self.fig.canvas.mpl_connect('close_event', lambda e: setattr(self, 'quit', True))
        self.fig.tight_layout()

    def _key(self, e):
        if e.key == ' ':
            self.paused = not self.paused
        elif e.key == 'r':
            self.reset()
        elif e.key == 'q':
            self.quit = True

    def draw(self):
        ax = self.ax
        ax.clear()
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
        if self.truth_landmarks:
            for mid, (x, y) in self.truth_landmarks.items():
                ax.plot(x, y, 's', color='green', ms=9, mfc='none')
        if self.true_path:
            p = np.array(self.true_path)
            ax.plot(p[:, 0], p[:, 1], '-', color='green', lw=1, label='truth')
        if self.odom_path:
            p = np.array(self.odom_path)
            ax.plot(p[:, 0], p[:, 1], '--', color='grey', lw=1, label='odometry only')
        if self.ekf_path:
            p = np.array(self.ekf_path)
            ax.plot(p[:, 0], p[:, 1], '-', color='tab:blue', lw=1.5, label='EKF-SLAM')

        now = getattr(self, 'now', 0)
        for mid in self.ekf.ids:
            m, S = self.ekf.landmark(mid)
            seen = now - self.last_seen.get(mid, -1e9) < 0.5
            col = 'tab:red' if seen else 'tab:orange'
            ax.add_patch(cov_ellipse(m, S, fill=False, color=col, lw=1.5))
            ax.plot(*m, '+', color=col, ms=10)
            ax.annotate(str(mid), m, textcoords='offset points', xytext=(6, 6), color=col, fontsize=10)
            if seen:
                ax.plot([self.ekf.mu[0], m[0]], [self.ekf.mu[1], m[1]], ':', color='tab:red', lw=1)

        x, y, th = self.ekf.mu[:3]
        ax.add_patch(cov_ellipse((x, y), self.ekf.Sigma[:2, :2], fill=True, alpha=0.25, color='tab:blue'))
        ax.plot([x, x + 0.35 * math.cos(th)], [y, y + 0.35 * math.sin(th)], '-', color='navy', lw=3)
        ax.plot(x, y, 'o', color='navy', ms=8)
        st = math.degrees(math.sqrt(max(self.ekf.Sigma[2, 2], 0)))
        ax.set_title(f'{self.ekf.n_landmarks} landmarks   {self.n_obs} observations ({self.n_rej} rejected)   '
                     f'heading sigma {st:.1f} deg\nheading: {self.ekf.heading}' + self._heading_info() +
                     (f'\nkinematics on ({self.n_nokin} without attitude)' if self.kinematics else '') +
                     (f'   image time: {self.stamp[0]} - {self.stamp[1] * 1000:.0f} ms' if self.stamp and self.stamp[0] else '') +
                     ('   PAUSED' if self.paused else ''))
        ax.legend(loc='upper right', fontsize=9)
        self._limits(ax)

        if self.ax_corr is not None:
            a = self.ax_corr
            a.clear()
            a.imshow(np.abs(self.ekf.correlation()), vmin=0, vmax=1, cmap='viridis', interpolation='nearest')
            a.set_title('|correlation| of the state  (x, y, theta, (sensor error,) landmarks)')
            a.set_xticks([])
            a.set_yticks([])
        if self.ax_cam is not None:
            img = self.source.frame()
            if img is not None:
                rgb = img[:, :, ::-1]
                if self.cam_img is None:
                    self.cam_img = self.ax_cam.imshow(rgb)
                    self.ax_cam.set_xticks([])
                    self.ax_cam.set_yticks([])
                else:
                    self.cam_img.set_data(rgb)
            self.ax_cam.set_title(self.source.status(), fontsize=8)

        self._draw_cov()

        a = self.ax_sig
        a.clear()
        a.plot(self.sigma_t, self.sigma_v, color='tab:blue')
        a.set_ylabel('position sigma (m)', fontsize=8)
        a.set_title('robot position uncertainty over t (s)', fontsize=9)
        a.tick_params(labelsize=7)
        a.grid(True, alpha=0.3)

        a = self.ax_tr
        a.clear()
        if self.trace_t:
            a.semilogy(self.trace_t, np.maximum(self.trace_all, 1e-9), color='black', lw=1.5, label='trace(Σ)')
            a.semilogy(self.trace_t, np.maximum(self.trace_robot, 1e-9), color='tab:blue', lw=1,
                       label='robot part' + (' (x, y, θ, p)' if self.ekf.nr == 4 else ' (x, y, θ)'))
            if any(self.trace_map):
                tm = np.array(self.trace_map, dtype=float)
                tm[tm <= 0] = np.nan
                a.semilogy(self.trace_t, tm, color='tab:orange', lw=1, label='landmark part')
            for tn in self.new_lm_t:
                a.axvline(tn, color='tab:orange', lw=0.6, ls=':', alpha=0.7)
            pos = [v for v in self.trace_all[len(self.trace_all) // 50:] if v > 0]
            if pos:                        # the first moments (Σ starts at 0) would stretch the log axis
                a.set_ylim(bottom=0.5 * min(pos))
            a.legend(loc="upper left", fontsize=7, ncol=3)
            a.text(0.99, 0.95, f'trace(Σ) = {self.trace_all[-1]:.4g}', transform=a.transAxes, ha='right', va='top',
                   fontsize=11, weight='bold')
            a.text(0.99, 0.03, 'm² for positions, rad² for θ;  dotted: new landmark', transform=a.transAxes,
                   ha='right', va='bottom', fontsize=7, color='dimgrey')
        a.set_xlabel('t (s)', fontsize=8)
        a.tick_params(labelsize=7)
        a.grid(True, which='both', alpha=0.25)

    COV_LOG_RANGE = (-6, 0)                # colour scale of the Σ panel: log10 |Σij| from 1e-6 to 1

    def _draw_cov(self):
        a = self.ax_cov
        a.clear()
        S = self.ekf.Sigma
        nr, n = self.ekf.nr, len(S)
        lo, hi = self.COV_LOG_RANGE
        a.imshow(np.log10(np.abs(S) + 10.0 ** (lo - 1)), vmin=lo, vmax=hi, cmap='magma', interpolation='nearest')
        for k in range(nr, n, 2):          # block borders: robot | landmark | landmark ...
            a.axhline(k - 0.5, color='white', lw=0.8 if k == nr else 0.3)
            a.axvline(k - 0.5, color='white', lw=0.8 if k == nr else 0.3)
        names = ['x', 'y', 'θ', 'p'][:nr]
        by_index = sorted(self.ekf.ids, key=self.ekf.ids.get)
        ticks = list(range(nr)) + [nr + 2 * i + 0.5 for i in range(len(by_index))]
        labels = names + [str(m) for m in by_index]
        if len(ticks) > 24:                # many landmarks: label the robot part only
            ticks, labels = ticks[:nr], names
        a.set_xticks(ticks)
        a.set_yticks(ticks)
        a.set_xticklabels(labels, fontsize=6)
        a.set_yticklabels(labels, fontsize=6)
        a.tick_params(length=0)
        a.set_title(f'Σ  ({n}×{n}), log10 |Σij| from {lo} to {hi}', fontsize=9)

    def _heading_info(self):
        s = ''
        p = self.ekf.param()
        if p is not None and self.ekf.heading == 'imu+bias':
            s += f', gyro bias {math.degrees(p[0]):+.2f} +- {math.degrees(p[1]):.2f} deg/s'
        elif p is not None:
            s += f', track width by the map {self.increments.track / (1 + p[0]) * 1000:.0f} mm'
        if self.increments.disagree:
            s += ', WHEELS AND IMU DISAGREE'
        tr = self.increments.effective_track()
        if tr is not None:
            s += f', by the IMU {tr * 1000:.0f} mm'
        return s

    def _limits(self, ax):
        pts = [self.ekf.mu[:2]]
        pts += [self.ekf.landmark(m)[0] for m in self.ekf.ids]
        if self.truth_landmarks:
            pts += [np.array(p) for p in self.truth_landmarks.values()]
        if self.odom_path:
            pts += [np.array(self.odom_path[-1])]
        p = np.array(pts)
        lo, hi = p.min(axis=0) - 1.0, p.max(axis=0) + 1.0
        lo, hi = np.minimum(lo, -2), np.maximum(hi, 2)
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])

    def run(self, fps=10):
        plt.ion()
        plt.show(block=False)
        try:
            while not self.quit:
                t = time.monotonic()
                events = self.source.poll()
                if not self.paused:
                    self.handle(events)
                self.draw()
                self.fig.canvas.draw_idle()
                plt.pause(max(0.001, 1 / fps - (time.monotonic() - t)))
                if isinstance(self.source, ReplaySource) and self.source.done() and not self.paused:
                    self.paused = True
        finally:
            self.source.close()
            if self.recorder:
                self.recorder.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['sim', 'live', 'replay'])
    ap.add_argument('file', nargs='?', help='replay: the recording')
    ap.add_argument('--port', help='live: serial port of the left Monaco remote (telemetry)')
    ap.add_argument('--cam', help='live: camera, e.g. http://192.168.4.1:81/stream or 0 for a webcam')
    ap.add_argument('--rate', type=int, default=20, help='telemetry rate in Hz (default 20)')
    ap.add_argument('--marker-size', type=float, default=0.15, help='printed marker side length in m (black square)')
    ap.add_argument('--calib', default='calib.npz', help='camera calibration from calibrate.py')
    ap.add_argument('--fov', type=float, default=None,
                    help='without calibration: horizontal field of view to assume (deg; default 60, fisheye 120)')
    ap.add_argument('--fisheye', action='store_true',
                    help='without calibration: assume a fisheye lens (a calibration file says its own model)')
    ap.add_argument('--cam-x', type=float, default=0.0, help='camera in front of the headbox pivot (m)')
    ap.add_argument('--cam-y', type=float, default=0.0, help='camera left of the centre line (m)')
    ap.add_argument('--cam-z', type=float, default=0.0, help='camera above the headbox pivot (m)')
    ap.add_argument('--cam-yaw', type=float, default=0.0, help='camera yaw (deg, + = looking left)')
    ap.add_argument('--cam-pitch', type=float, default=0.0, help='camera pitch in the headbox (deg, + = looking down)')
    ap.add_argument('--neck-length', type=float, default=0.157, help='wheel axle to the headbox pivot (m)')
    ap.add_argument('--kinematics', action='store_true',
                    help='correct the observations for body pitch, roll and neck angle (from telemetry)')
    ap.add_argument('--latency', type=float, default=None,
                    help='how much older an image is than its time says (s); default by the time source: '
                         '0 with HeadCam\'s droid time, 0.03 with X-Timestamp, 0.15 by arrival')
    ap.add_argument('--hold', type=float, default=0.3, help='live: how long events wait to be put in order (s)')
    ap.add_argument('--body', action='store_true', help='sim: simulate pitch, neck, marker heights and latency')
    ap.add_argument('--record', help='write the run to this file (JSON lines) for replay')
    ap.add_argument('--video', help='live: also write the annotated camera images to this video (.mp4)')
    ap.add_argument('--speed', type=float, default=1.0, help='sim/replay: time factor')
    ap.add_argument('--seed', type=int, default=1, help='sim: random seed')
    ap.add_argument('--no-gate', action='store_true', help='accept every observation (no outlier gate)')
    ap.add_argument('--heading', choices=HEADINGS, default='wheels',
                    help='heading source: IMU or wheel encoders, alone or with their systematic error estimated '
                         '(gyro bias, track width); default wheels (on the real D-O the most stable, see README)')
    ap.add_argument('--track', type=float, default=None, help='track width for --heading wheels (m, default 0.095)')
    a = ap.parse_args()

    ekf_args = {'gate': None if a.no_gate else 9.21, 'heading': a.heading}
    mount = CameraMount(neck_length=a.neck_length, x=a.cam_x, y=a.cam_y, z=a.cam_z, yaw=math.radians(a.cam_yaw),
                        pitch=math.radians(a.cam_pitch))
    start, truth = (0.0, 0.0, 0.0), None
    if a.mode == 'sim':
        src = SimSource(speed=a.speed, seed=a.seed, body=a.body, mount=mount)
        start, truth = tuple(src.pose), src.landmarks
    elif a.mode == 'replay':
        if not a.file:
            ap.error('replay needs a file')
        src = ReplaySource(a.file, speed=a.speed, latency=a.latency)
    else:
        if not a.port and a.cam is None:
            ap.error('live needs --port and/or --cam')
        writer = None
        if a.video:
            writer = _LazyWriter(a.video)
        src = LiveSource(a.port, a.cam, a.rate, hold=a.hold, latency=a.latency, marker_size=a.marker_size,
                         calib=a.calib, fov=a.fov, fisheye=a.fisheye, mount=mount, writer=writer)
    rec = Recorder(a.record) if a.record else None
    Demo(src, ekf_args, rec, start, truth, mount, a.kinematics, a.track).run()


class _LazyWriter:
    """cv2.VideoWriter opened with the first frame's size."""

    def __init__(self, path, fps=10):
        self.path, self.fps, self.w = path, fps, None

    def write(self, img):
        import cv2
        if self.w is None:
            h, w = img.shape[:2]
            self.w = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (w, h))
        self.w.write(img)

    def close(self):
        if self.w is not None:
            self.w.release()


if __name__ == '__main__':
    main()
