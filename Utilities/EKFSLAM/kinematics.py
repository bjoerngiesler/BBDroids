"""From a marker's position in the camera frame to range and bearing on the ground, through D-O's kinematics.

The chain (as in the D-O model, BBRemotes apps/models/DO/model.urdf; ROS REP-103: x forward, y left, z up):

    level frame  --Ry(pitch) Rx(roll)-->  chassis (origin: wheel axle; IMU attitude, pitch + = nose down)
    chassis      --Ry(neck)-->            neck, pivoting about the axle (neck_rel, + = forward)
    neck         --(0, 0, L)-->           headbox pivot, L above the axle
    headbox      --Ry(-neck)-->           the parallel linkage keeps the headbox parallel to the chassis
    headbox      --(mount)-->             camera: offset (x, z) from the headbox pivot, yaw and pitch of the mount

The robot's 2D pose is the axle's position on the ground, so range and bearing are measured from the point
below the axle, in the level frame. Without attitude (pitch = roll = neck = 0) this is a camera fixed `x` in
front of the axle.
"""

import math
from dataclasses import dataclass

import numpy as np


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# OpenCV's camera frame (X right, Y down, Z forward) in a forward-looking body frame (x forward, y left, z up)
R_OPT = np.array([[0, 0, 1],
                  [-1, 0, 0],
                  [0, -1, 0]], dtype=float)


@dataclass
class CameraMount:
    neck_length: float = 0.157   # m, axle to the headbox pivot (D-O model)
    x: float = 0.0               # m, camera in front of the headbox pivot
    y: float = 0.0               # m, camera left of the droid's centre line
    z: float = 0.0               # m, camera above the headbox pivot
    yaw: float = 0.0             # rad, + = looking left
    pitch: float = 0.0           # rad, + = looking down

    def camera_pose(self, pitch=0.0, roll=0.0, neck=0.0):
        """(position, rotation) of the camera in the level frame at the axle."""
        R_body = Ry(pitch) @ Rx(roll)
        p_body = Ry(neck) @ np.array([0, 0, self.neck_length]) + np.array([self.x, self.y, self.z])
        R_cam = R_body @ Rz(self.yaw) @ Ry(self.pitch) @ R_OPT
        return R_body @ p_body, R_cam

    def range_bearing(self, tvec, pitch=0.0, roll=0.0, neck=0.0):
        """Marker at tvec (camera frame, m) -> (range, bearing) on the ground from below the axle."""
        p, R = self.camera_pose(pitch, roll, neck)
        m = p + R @ np.asarray(tvec, dtype=float)
        return math.hypot(m[0], m[1]), math.atan2(m[1], m[0])

    def to_camera(self, marker, pitch=0.0, roll=0.0, neck=0.0):
        """Inverse: a point in the level frame -> camera frame (for tests and the simulation)."""
        p, R = self.camera_pose(pitch, roll, neck)
        return R.T @ (np.asarray(marker, dtype=float) - p)


class AttitudeHistory:
    """The droid's pitch, roll and neck angle over time, from telemetry, interpolated to a camera frame's time."""

    def __init__(self, keep=3.0):
        self.t, self.v = [], []
        self.keep = keep

    def add(self, t, pitch, roll, neck):
        if self.t and t < self.t[-1]:
            return                         # out of order: keep the history sorted
        self.t.append(t)
        self.v.append((pitch, roll, neck))
        while self.t and self.t[0] < t - self.keep:
            self.t.pop(0)
            self.v.pop(0)

    def at(self, t):
        """(pitch, roll, neck) at time t, or None without data near t."""
        if not self.t or t < self.t[0] - 0.2 or t > self.t[-1] + 0.2:
            return None
        i = np.searchsorted(self.t, t)
        if i == 0:
            return self.v[0]
        if i >= len(self.t):
            return self.v[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return tuple((1 - a) * u + a * w for u, w in zip(self.v[i - 1], self.v[i]))
