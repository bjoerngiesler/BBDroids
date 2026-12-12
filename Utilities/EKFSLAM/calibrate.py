#!/usr/bin/env python3
"""Camera calibration with a chessboard, for correct ranges to the markers.

    python calibrate.py --cam http://192.168.4.1:81/stream
    python calibrate.py --cam 0 --cols 9 --rows 6 --square 0.025

Print a chessboard (e.g. https://markhedleyjones.com/projects/calibration-checkerboard-collection), glue it
flat on cardboard and measure a square. Count the INNER corners (a 10 x 7 board of squares has 9 x 6).
Hold it in front of the camera at different distances, angles and image positions. Keys: space = take this
view (only if the corners are found), c = calibrate and save (needs 10+ views), q = quit.
Use the resolution you will use in the demo: the calibration is only valid for it.
"""
import argparse

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cam', required=True)
    ap.add_argument('--cols', type=int, default=9, help='inner corners per row')
    ap.add_argument('--rows', type=int, default=6, help='inner corners per column')
    ap.add_argument('--square', type=float, default=0.025, help='square size in m')
    ap.add_argument('--out', default='calib.npz')
    a = ap.parse_args()
    cap = cv2.VideoCapture(int(a.cam) if a.cam.isdigit() else a.cam)
    pattern = (a.cols, a.rows)
    objp = np.zeros((a.cols * a.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
    obj_pts, img_pts, size = [], [], None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    while True:
        ok, img = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK)
        show = img.copy()
        if found:
            cv2.drawChessboardCorners(show, pattern, corners, found)
        cv2.putText(show, f'{len(obj_pts)} views  (space: take, c: calibrate, q: quit)', (5, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imshow('calibrate', show)
        k = cv2.waitKey(1) & 0xff
        if k == ord(' ') and found:
            obj_pts.append(objp)
            img_pts.append(cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit))
        elif k == ord('c') and len(obj_pts) >= 10:
            err, K, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
            np.savez(a.out, K=K, dist=dist, size=size)
            print(f'RMS reprojection error {err:.2f} px (below 1 is good). {a.out}: size {size}\nK =\n{K}\ndist = {dist.ravel()}')
            fov = 2 * np.degrees(np.arctan(size[0] / 2 / K[0, 0]))
            print(f'horizontal field of view {fov:.0f} deg')
        elif k == ord('q'):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
