#!/usr/bin/env python3
"""Camera calibration with a chessboard, for correct ranges to the markers.

    python calibrate.py --cam http://192.168.4.1:81/stream --fisheye
    python calibrate.py --cam 0 --cols 9 --rows 6 --square 0.025

Print a chessboard (e.g. https://markhedleyjones.com/projects/calibration-checkerboard-collection), glue it
flat on cardboard and measure a square. Count the INNER corners (a 10 x 7 board of squares has 9 x 6).
Hold it in front of the camera at different distances, angles and image positions. Keys: space = take this
view (only if the corners are found), c = calibrate and save (needs 10+ views), u = show the image with the
distortion taken out (after c: straight edges must look straight), q = quit.
Use the resolution you will use in the demo: the calibration is only valid for it.

--fisheye: for wide-angle lenses (the HeadCam's "160 degree" lens, measured: 117 degrees across, 138 diagonal),
OpenCV's fisheye model. The ordinary model fits strongly distorting wide lenses poorly. With a fisheye, take views right into the corners and
edges of the image too: the distortion there is what the calibration has to learn.
"""
import argparse

import cv2
import numpy as np

from lens import fisheye_rays


def find_corners(gray, pattern, fisheye=False):
    """Inner chessboard corners (N x 1 x 2, float32) or None. The sector-based detector copes with the curved
    rows of a fisheye image; the classic one (plus sub-pixel refinement) is kept for ordinary lenses."""
    if fisheye:
        found, corners = cv2.findChessboardCornersSB(gray, pattern, cv2.CALIB_CB_NORMALIZE_IMAGE)
        return corners.reshape(-1, 1, 2).astype(np.float32) if found else None
    found, corners = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK)
    if not found:
        return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)


def calibrate(obj_pts, img_pts, size, fisheye=False):
    """(rms, K, dist) from the views. obj_pts: N x 3 board points per view; img_pts: N x 1 x 2 per view."""
    if not fisheye:
        rms, K, dist, _, _ = cv2.calibrateCamera([o.astype(np.float32) for o in obj_pts], img_pts, size, None, None)
        return rms, K, dist
    obj = [o.reshape(1, -1, 3).astype(np.float64) for o in obj_pts]
    img = [i.reshape(1, -1, 2).astype(np.float64) for i in img_pts]
    crit = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 100, 1e-7)
    base = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
    for flags in (base | cv2.fisheye.CALIB_CHECK_COND, base):   # the condition check refuses some view sets
        try:
            rms, K, D, _, _ = cv2.fisheye.calibrate(obj, img, size, None, None, flags=flags, criteria=crit)
            return rms, K, D
        except cv2.error as e:
            err = e
    raise err


def field_of_view(K, dist, size, fisheye=False):
    """(horizontal, diagonal) field of view in degrees, through the distortion model."""
    w, h = size
    pts = np.array([[0, K[1, 2]], [w, K[1, 2]], [0, 0], [w, h]], dtype=np.float64)
    if fisheye:
        rays = fisheye_rays(pts, K, dist)          # lens.py: cv2.fisheye.undistortPoints() stops at 90 degrees
    else:
        und = cv2.undistortPoints(pts.reshape(1, -1, 2), K, dist)
        rays = np.concatenate([und.reshape(-1, 2), np.ones((4, 1))], axis=1)
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    angle = lambda a, b: np.degrees(np.arccos(np.clip(rays[a] @ rays[b], -1, 1)))
    return angle(0, 1), angle(2, 3)


def undistorter(K, dist, size, fisheye=False):
    """A function that takes the distortion out of an image (for checking the calibration by eye)."""
    if fisheye:
        Knew = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(K, dist, size, np.eye(3), balance=0.3)
        maps = cv2.fisheye.initUndistortRectifyMap(K, dist, np.eye(3), Knew, size, cv2.CV_16SC2)
    else:
        Knew, _ = cv2.getOptimalNewCameraMatrix(K, dist, size, 0.3)
        maps = cv2.initUndistortRectifyMap(K, dist, None, Knew, size, cv2.CV_16SC2)
    return lambda img: cv2.remap(img, *maps, cv2.INTER_LINEAR)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cam', required=True)
    ap.add_argument('--cols', type=int, default=9, help='inner corners per row')
    ap.add_argument('--rows', type=int, default=6, help='inner corners per column')
    ap.add_argument('--square', type=float, default=0.025, help='square size in m')
    ap.add_argument('--fisheye', action='store_true', help='fisheye lens model (wide-angle lenses, over ~120 deg)')
    ap.add_argument('--out', default='calib.npz')
    a = ap.parse_args()
    cap = cv2.VideoCapture(int(a.cam) if a.cam.isdigit() else a.cam)
    pattern = (a.cols, a.rows)
    objp = np.zeros((a.cols * a.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
    obj_pts, img_pts, size = [], [], None
    undistort, show_undistorted = None, False
    while True:
        ok, img = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        corners = find_corners(gray, pattern, a.fisheye)
        show = img.copy()
        if corners is not None:
            cv2.drawChessboardCorners(show, pattern, corners, True)
        for p in img_pts:                  # where the views so far were: cover the whole image, corners too
            cv2.circle(show, tuple(int(v) for v in p.reshape(-1, 2).mean(axis=0)), 4, (255, 128, 0), -1)
        if show_undistorted and undistort:
            show = undistort(img)
        keys = 'space: take, c: calibrate, ' + ('u: undistorted, ' if undistort else '') + 'q: quit'
        cv2.putText(show, f'{len(obj_pts)} views  ({keys})', (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imshow('calibrate', show)
        k = cv2.waitKey(1) & 0xff
        if k == ord(' ') and corners is not None:
            obj_pts.append(objp)
            img_pts.append(corners)
        elif k == ord('c') and len(obj_pts) >= 10:
            try:
                err, K, dist = calibrate(obj_pts, img_pts, size, a.fisheye)
            except cv2.error as e:
                print(f'Calibration failed ({e.err}). Take more views, at different angles, and try again.')
                continue
            model = 'fisheye' if a.fisheye else 'pinhole'
            np.savez(a.out, K=K, dist=dist, size=size, model=model)
            hfov, dfov = field_of_view(K, dist, size, a.fisheye)
            print(f'RMS reprojection error {err:.2f} px (below 1 is good). {a.out}: {model}, size {size}\nK =\n{K}\n'
                  f'dist = {dist.ravel()}\nfield of view {hfov:.0f} deg horizontal, {dfov:.0f} deg diagonal')
            undistort = undistorter(K, dist, size, a.fisheye)
        elif k == ord('u') and undistort:
            show_undistorted = not show_undistorted
        elif k == ord('q'):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
