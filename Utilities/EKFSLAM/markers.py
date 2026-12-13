#!/usr/bin/env python3
"""Printable ArUco markers, one per page (PDF, A4 or A3), at an exact size.

    python markers.py                       markers 0-7, 15 cm, markers.pdf
    python markers.py --ids 0-11 --size 0.12
    python markers.py --paper a3 --size 0.25   bigger markers, seen from farther away (the HeadCam's fisheye)

Print at 100 % ("actual size", not "fit to page") and measure the black square: that is --marker-size for
slam.py. Mount them flat on the walls at about the height of D-O's head, upright, not on curved surfaces.
"""
import argparse

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages


def parse_ids(s):
    out = []
    for part in s.split(','):
        a, _, b = part.partition('-')
        out += list(range(int(a), int(b or a) + 1))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ids', default='0-7')
    ap.add_argument('--size', type=float, default=0.15, help='side of the black square in m (max 0.18 on A4, 0.26 on A3)')
    ap.add_argument('--paper', choices=['a4', 'a3'], default='a4')
    ap.add_argument('--dict', default='DICT_4X4_50')
    ap.add_argument('--out', default='markers.pdf')
    a = ap.parse_args()
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dict))
    W, H = (0.210, 0.297) if a.paper == 'a4' else (0.297, 0.420)
    with PdfPages(a.out) as pdf:
        for i in parse_ids(a.ids):
            img = cv2.aruco.generateImageMarker(d, i, 600)
            fig = plt.figure(figsize=(W / 0.0254, H / 0.0254))
            s = a.size
            ax = fig.add_axes([(W - s) / 2 / W, (H - s) / 2 / H, s / W, s / H])
            ax.imshow(img, cmap='gray', interpolation='nearest')
            ax.axis('off')
            fig.text(0.5, 0.12, f'ID {i}   ({a.dict}, {s * 100:.1f} cm)', ha='center', fontsize=14)
            pdf.savefig(fig)
            plt.close(fig)
    print(f'{a.out}: {len(parse_ids(a.ids))} markers of {a.size * 100:.1f} cm on {a.paper.upper()}')


if __name__ == '__main__':
    main()
