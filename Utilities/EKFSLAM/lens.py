"""Fisheye lens model (OpenCV's: theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)), without
the limit cv2.fisheye.undistortPoints() has: it clamps theta_d to pi/2, so on a lens whose image corners lie
beyond that (the HeadCam's OV2640 lens: corners at theta_d ~1.86) the corners come out at the wrong angle.
"""
import numpy as np


def fisheye_angles(pts, K, D, iterations=30):
    """Image points (N x 2, px) -> (theta, phi): angle from the optical axis and direction around it (rad)."""
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    k1, k2, k3, k4 = np.asarray(D, dtype=np.float64).ravel()[:4]
    x = (pts[:, 0] - K[0, 2]) / K[0, 0]
    y = (pts[:, 1] - K[1, 2]) / K[1, 1]
    theta_d = np.hypot(x, y)
    theta = theta_d.copy()
    for _ in range(iterations):           # Newton on theta (1 + k1 t^2 + ...) = theta_d, from theta = theta_d
        t2 = theta * theta
        f = theta * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)))) - theta_d
        df = 1 + t2 * (3 * k1 + t2 * (5 * k2 + t2 * (7 * k3 + t2 * 9 * k4)))
        theta = theta - f / np.where(np.abs(df) < 1e-9, 1e-9, df)
    return theta, np.arctan2(y, x)


def fisheye_rays(pts, K, D):
    """Image points (N x 2, px) -> unit rays in the camera frame (N x 3; also beyond 90 degrees)."""
    theta, phi = fisheye_angles(pts, K, D)
    s = np.sin(theta)
    return np.stack([s * np.cos(phi), s * np.sin(phi), np.cos(theta)], axis=1)


def fisheye_undistort(pts, K, D):
    """Image points (N x 2, px) -> normalized pinhole coordinates (N x 2), for solvePnP with K = I. Only for
    points less than 90 degrees off the axis."""
    r = fisheye_rays(pts, K, D)
    return r[:, :2] / r[:, 2:3]
