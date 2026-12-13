"""EKF-SLAM with known correspondences (Thrun, Burgard, Fox: Probabilistic Robotics, ch. 10).

State:  mu = [x, y, theta, (p,) m1x, m1y, m2x, m2y, ...]   (world frame, metres, radians)
Motion: distance driven (wheel encoders) and heading change, from one of four sources:
          'imu'           the IMU's heading (integrated gyro): drifts with time, by the gyro's bias
          'imu+bias'      the same with the gyro bias p (rad/s) as a state
          'wheels'        the difference of the wheel encoders over the track width: drifts with turning (the
                          effective track width, where the tyres touch the floor) and with slip
          'wheels+scale'  the same with the heading's scale error p (= nominal / effective track width - 1) as a
                          state
        Each sensor's systematic error becomes a state of its own; the landmarks make it observable, so the map
        estimates and removes the sensor's drift.
Sensor: range and bearing to landmarks with known IDs (ArUco markers), in the robot frame

Landmarks are added the first time they are seen, so the state grows during the run.
"""

import numpy as np


def wrap(a):
    """Angle to (-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


# Motion noise by heading source. Translation: a_trans * |ds| + b_trans (m, per increment, along and
# sideways). Heading: a_rot * |dth|
# (scale error) + b_rot * |ds| (rad/m: slip) + arw * sqrt(dt) (rad/sqrt(s): gyro noise and, for 'imu', its
# unmodelled bias). The extra state p: p_sigma0 at the start, p_rw per sqrt(s) random walk.
NOISE = {
    'imu':          dict(a_trans=0.15, b_trans=0.003, a_rot=0.02, b_rot=0.0, arw=0.02),
    'imu+bias':     dict(a_trans=0.15, b_trans=0.003, a_rot=0.02, b_rot=0.0, arw=0.003, p_sigma0=0.02, p_rw=0.0005),
    # a_rot/b_rot from D-O runs on a real floor (2026-12-13, runs 2-6): 0.12/0.1 made the filter overconfident in
    # turns, the gate then threw away the markers that would have corrected it (17 % rejected, 31 % on a 19 m run);
    # 0.25/0.3: 8 % (21 %), markers as tight or tighter.
    'wheels':       dict(a_trans=0.15, b_trans=0.003, a_rot=0.25, b_rot=0.3, arw=0.0),
    'wheels+scale': dict(a_trans=0.15, b_trans=0.003, a_rot=0.03, b_rot=0.1, arw=0.0, p_sigma0=0.15, p_rw=0.001),
}
HEADINGS = tuple(NOISE)


class EKFSLAM:
    def __init__(self, heading='imu+bias', noise=None, range_noise=(0.03, 0.04), bearing_noise_deg=2.0, gate=9.21):
        """
        heading:      'imu', 'imu+bias', 'wheels' or 'wheels+scale' (see above)
        noise:        overrides for NOISE[heading]
        range_noise:  (sigma_0, k): sigma_r = sigma_0 + k * r (m); farther markers are measured worse
        gate:         Mahalanobis gate on the innovation (9.21 = 99 % for 2 degrees of freedom); None = off
        """
        self.heading = heading
        self.noise = dict(NOISE[heading], **(noise or {}))
        self.nr = 4 if '+' in heading else 3     # robot part of the state: x, y, theta (, p)
        self.mu = np.zeros(self.nr)
        self.Sigma = np.zeros((self.nr, self.nr))
        if self.nr == 4:
            self.Sigma[3, 3] = self.noise['p_sigma0'] ** 2
        self.ids = {}                   # marker id -> landmark index (0, 1, ...)
        self.range_noise = range_noise
        self.bearing_sigma = np.radians(bearing_noise_deg)
        self.gate = gate
        self.last_nis = None            # normalised innovation squared of the last update (for plotting)

    # --- bookkeeping -------------------------------------------------------------------------------------------
    @property
    def n_landmarks(self):
        return (len(self.mu) - self.nr) // 2

    def pose(self):
        return self.mu[:3].copy()

    def param(self):
        """(estimate, sigma) of the sensor's error p (gyro bias in rad/s, or heading scale error), or None."""
        if self.nr < 4:
            return None
        return self.mu[3], np.sqrt(max(self.Sigma[3, 3], 0))

    def landmark(self, marker_id):
        """(mean (2,), covariance (2, 2)) of a landmark, or None."""
        if marker_id not in self.ids:
            return None
        j = self.nr + 2 * self.ids[marker_id]
        return self.mu[j:j + 2].copy(), self.Sigma[j:j + 2, j:j + 2].copy()

    def R(self, r):
        sr = self.range_noise[0] + self.range_noise[1] * r
        return np.diag([sr ** 2, self.bearing_sigma ** 2])

    # --- prediction ----------------------------------------------------------------------------------------------
    def predict(self, ds, dth, dt):
        """Drive ds metres while the heading source says the heading changed by dth radians, in dt seconds.

        The robot moves along the arc's chord (heading at the middle of the increment). The true heading change
        is dth - p * dt with 'imu+bias', dth * (1 + p) with 'wheels+scale'. Only the robot's rows and columns of Sigma
        change: the landmarks don't move, which makes the prediction O(n) instead of O(n^2).
        """
        nr = self.nr
        x, y, th = self.mu[:3]
        if self.heading == 'imu+bias':
            turn, dturn_dp = dth - self.mu[3] * dt, -dt
        elif self.heading == 'wheels+scale':
            turn, dturn_dp = dth * (1 + self.mu[3]), dth
        else:
            turn, dturn_dp = dth, 0.0
        a = th + turn / 2
        c, s = np.cos(a), np.sin(a)
        self.mu[0] = x + ds * c
        self.mu[1] = y + ds * s
        self.mu[2] = wrap(th + turn)

        # Jacobian of the motion with respect to the robot state (x, y, theta, p) ...
        G = np.eye(nr)
        G[0, 2] = -ds * s
        G[1, 2] = ds * c
        if nr == 4:
            G[0, 3] = -ds * s / 2 * dturn_dp
            G[1, 3] = ds * c / 2 * dturn_dp
            G[2, 3] = dturn_dp
        # ... and with respect to the increment (ds, sideways slip, dth), to map its noise into the state
        V = np.zeros((nr, 3))
        V[0] = [c, -s, -ds * s / 2]
        V[1] = [s, c, ds * c / 2]
        V[2] = [0, 0, 1]
        n = self.noise
        moving = ds != 0 or dth != 0
        st = n['a_trans'] * abs(ds) + n['b_trans'] * moving
        sth2 = (n['a_rot'] * abs(dth) + n['b_rot'] * abs(ds)) ** 2 + n['arw'] ** 2 * dt
        M = np.diag([st ** 2, st ** 2, sth2])
        Q = np.zeros((nr, nr))
        if nr == 4:
            Q[3, 3] = n['p_rw'] ** 2 * dt

        S = self.Sigma
        S[:nr, :nr] = G @ S[:nr, :nr] @ G.T + V @ M @ V.T + Q
        S[:nr, nr:] = G @ S[:nr, nr:]
        S[nr:, :nr] = S[:nr, nr:].T

    # --- correction ----------------------------------------------------------------------------------------------
    def observe(self, marker_id, r, b):
        """Range r (m) and bearing b (rad, counter-clockwise from straight ahead) to a marker.

        Returns 'new' (landmark added), 'update', or 'rejected' (failed the gate).
        """
        if marker_id not in self.ids:
            self._add_landmark(marker_id, r, b)
            return 'new'

        j = self.nr + 2 * self.ids[marker_id]
        x, y, th = self.mu[:3]
        mx, my = self.mu[j:j + 2]
        ddx, ddy = mx - x, my - y
        q = ddx ** 2 + ddy ** 2
        sq = np.sqrt(q)
        z_hat = np.array([sq, wrap(np.arctan2(ddy, ddx) - th)])

        # H is zero except for x, y, theta and this landmark's 2 columns (the bias isn't measured directly)
        n = len(self.mu)
        H = np.zeros((2, n))
        H[:, :3] = np.array([[-ddx / sq, -ddy / sq,  0],
                             [ ddy / q,  -ddx / q,  -1]])
        H[:, j:j + 2] = np.array([[ ddx / sq, ddy / sq],
                                  [-ddy / q,  ddx / q]])

        nu = np.array([r - z_hat[0], wrap(b - z_hat[1])])     # innovation
        Sinn = H @ self.Sigma @ H.T + self.R(r)
        Sinv = np.linalg.inv(Sinn)
        nis = float(nu @ Sinv @ nu)
        self.last_nis = nis
        if self.gate is not None and nis > self.gate:
            return 'rejected'

        K = self.Sigma @ H.T @ Sinv
        self.mu = self.mu + K @ nu
        self.mu[2] = wrap(self.mu[2])
        IKH = np.eye(n) - K @ H
        # Joseph form: stays symmetric and positive definite with float rounding
        self.Sigma = IKH @ self.Sigma @ IKH.T + K @ self.R(r) @ K.T
        return 'update'

    def _add_landmark(self, marker_id, r, b):
        x, y, th = self.mu[:3]
        a = th + b
        m = np.array([x + r * np.cos(a), y + r * np.sin(a)])
        # Jacobians of the landmark's position w.r.t. the robot pose and the measurement
        Gr = np.array([[1, 0, -r * np.sin(a)],
                       [0, 1,  r * np.cos(a)]])
        Gz = np.array([[np.cos(a), -r * np.sin(a)],
                       [np.sin(a),  r * np.cos(a)]])
        n = len(self.mu)
        S = np.zeros((n + 2, n + 2))
        S[:n, :n] = self.Sigma
        S[n:, n:] = Gr @ self.Sigma[:3, :3] @ Gr.T + Gz @ self.R(r) @ Gz.T
        S[n:, :n] = Gr @ self.Sigma[:3, :]
        S[:n, n:] = S[n:, :n].T
        self.Sigma = S
        self.mu = np.concatenate([self.mu, m])
        self.ids[marker_id] = len(self.ids)

    def correlation(self):
        """Correlation matrix of the state: shows how the map becomes correlated through the robot."""
        d = np.sqrt(np.maximum(np.diag(self.Sigma), 1e-12))
        return self.Sigma / np.outer(d, d)
