"""EKF-SLAM with known correspondences (Thrun, Burgard, Fox: Probabilistic Robotics, ch. 10).

State:  mu = [x, y, theta, m1x, m1y, m2x, m2y, ...]   (world frame, metres and radians)
Motion: odometry increments (dx, dy, dtheta) in the robot frame, from the droid's wheel encoders and IMU
Sensor: range and bearing to landmarks with known IDs (ArUco markers), in the robot frame

Landmarks are added the first time they are seen, so the state grows during the run.
"""

import numpy as np


def wrap(a):
    """Angle to (-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


class EKFSLAM:
    def __init__(self, motion_noise=(0.15, 0.003, 0.1, 0.1), range_noise=(0.03, 0.04), bearing_noise_deg=2.0,
                 gate=9.21):
        """
        motion_noise: (a_trans, b_trans, a_rot, b_rot): the standard deviations of an increment are
                      a_trans * |translation| + b_trans (m) along each axis, and
                      a_rot * |rotation| + b_rot * |translation| (rad) for the heading.
        range_noise:  (sigma_0, k): sigma_r = sigma_0 + k * r (m); farther markers are measured worse
        gate:         Mahalanobis gate on the innovation (9.21 = 99 % for 2 degrees of freedom); None = off
        """
        self.mu = np.zeros(3)
        self.Sigma = np.zeros((3, 3))
        self.ids = {}                   # marker id -> landmark index (0, 1, ...)
        self.motion_noise = motion_noise
        self.range_noise = range_noise
        self.bearing_sigma = np.radians(bearing_noise_deg)
        self.gate = gate
        self.last_nis = None            # normalised innovation squared of the last update (for plotting)

    # --- bookkeeping -------------------------------------------------------------------------------------------
    @property
    def n_landmarks(self):
        return (len(self.mu) - 3) // 2

    def pose(self):
        return self.mu[:3].copy()

    def landmark(self, marker_id):
        """(mean (2,), covariance (2, 2)) of a landmark, or None."""
        if marker_id not in self.ids:
            return None
        j = 3 + 2 * self.ids[marker_id]
        return self.mu[j:j + 2].copy(), self.Sigma[j:j + 2, j:j + 2].copy()

    def R(self, r):
        sr = self.range_noise[0] + self.range_noise[1] * r
        return np.diag([sr ** 2, self.bearing_sigma ** 2])

    # --- prediction ----------------------------------------------------------------------------------------------
    def predict(self, dx, dy, dth):
        """Move by (dx, dy) metres in the robot frame and turn by dth radians.

        Only the robot's rows and columns of Sigma change: the landmarks don't move. That makes the prediction
        O(n) instead of O(n^2).
        """
        x, y, th = self.mu[:3]
        c, s = np.cos(th), np.sin(th)
        self.mu[0] = x + c * dx - s * dy
        self.mu[1] = y + s * dx + c * dy
        self.mu[2] = wrap(th + dth)

        # Jacobian of the motion with respect to the robot state ...
        G = np.array([[1, 0, -s * dx - c * dy],
                      [0, 1,  c * dx - s * dy],
                      [0, 0,  1]])
        # ... and with respect to the increment (to map its noise into the world frame)
        V = np.array([[c, -s, 0],
                      [s,  c, 0],
                      [0,  0, 1]])
        at, bt, ar, br = self.motion_noise
        d = np.hypot(dx, dy)
        st = at * d + bt * (d > 0 or dth != 0)       # no noise when standing still
        sth = ar * abs(dth) + br * d
        M = np.diag([st ** 2, st ** 2, sth ** 2])

        S = self.Sigma
        S[:3, :3] = G @ S[:3, :3] @ G.T + V @ M @ V.T
        S[:3, 3:] = G @ S[:3, 3:]
        S[3:, :3] = S[:3, 3:].T

    # --- correction ----------------------------------------------------------------------------------------------
    def observe(self, marker_id, r, b):
        """Range r (m) and bearing b (rad, counter-clockwise from straight ahead) to a marker.

        Returns 'new' (landmark added), 'update', or 'rejected' (failed the gate).
        """
        if marker_id not in self.ids:
            self._add_landmark(marker_id, r, b)
            return 'new'

        j = 3 + 2 * self.ids[marker_id]
        x, y, th = self.mu[:3]
        mx, my = self.mu[j:j + 2]
        ddx, ddy = mx - x, my - y
        q = ddx ** 2 + ddy ** 2
        sq = np.sqrt(q)
        z_hat = np.array([sq, wrap(np.arctan2(ddy, ddx) - th)])

        # H is zero except for the robot's 3 columns and this landmark's 2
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
