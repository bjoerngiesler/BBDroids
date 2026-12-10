"""Side-by-side video writer (outside view + x-ray view) with a text HUD. Needs ffmpeg on PATH."""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
import subprocess
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

VW, VH = 640, 480
_FONT_PATHS = ["/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/Library/Fonts/Arial.ttf",
               "/System/Library/Fonts/Supplemental/Arial.ttf", "C:/Windows/Fonts/arial.ttf"]
_fonts = {}


def _font(sz):
    if sz not in _fonts:
        for p in _FONT_PATHS:
            if os.path.exists(p):
                _fonts[sz] = ImageFont.truetype(p, sz); break
        else:
            _fonts[sz] = ImageFont.load_default()
    return _fonts[sz]


def text(img, s, xy, sz=18, col=(255, 255, 255)):
    pil = Image.fromarray(img)
    ImageDraw.Draw(pil).text((xy[0], xy[1] - sz), s, font=_font(sz), fill=col, stroke_width=2, stroke_fill=(0, 0, 0))
    img[:] = np.asarray(pil)


class Video:
    def __init__(self, m, path, fps=30):
        self.r = mujoco.Renderer(m, VH, VW)
        self.cam = m.camera("track").id
        self.outside = mujoco.MjvOption(); self.outside.geomgroup[:] = [1, 1, 0, 0, 0, 0]
        self.xray = mujoco.MjvOption(); self.xray.geomgroup[:] = [1, 0, 1, 0, 0, 0]
        self.fps = fps
        self.ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                    "-s", f"{2 * VW}x{VH}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
                                    "-preset", "veryfast", "-crf", "21", "-pix_fmt", "yuv420p", path],
                                   stdin=subprocess.PIPE)
        self.next = 0.0

    def frame(self, d, title, lines, speed=1, highlight=False):
        """Write a frame if due. speed=2 renders time-lapse (shown as '2x')."""
        if d.time < self.next:
            return
        self.next += speed / self.fps
        ims = []
        for opt, lab in ((self.outside, title), (self.xray, "x-ray")):
            self.r.update_scene(d, camera=self.cam, scene_option=opt)
            im = self.r.render().copy(); text(im, lab, (12, 30)); ims.append(im)
        img = np.hstack(ims)
        n = len(lines)
        for i, l in enumerate(lines):
            text(img, l, (12, VH - 18 - 28 * (n - 1 - i)), 19, (255, 90, 90) if (highlight and i == 0) else (255, 255, 255))
        if speed != 1:
            text(img, f"{speed}x", (2 * VW - 50, 34), 24, (255, 220, 0))
        self.ff.stdin.write(img.tobytes())

    def close(self):
        self.ff.stdin.close(); self.ff.wait()
