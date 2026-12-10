#!/usr/bin/env python3
"""Box droid simulation scenarios.

  python scripts/run.py tumble   [--radius 0.13] [--rpm 2400] [--video out.mp4]
  python scripts/run.py twist    [--rpm 1600] [--mu 0.9]
  python scripts/run.py corner   [--video out.mp4]
  python scripts/run.py waddle   [--cycles 5] [--video out.mp4]
  python scripts/run.py threshold [--radius 0.13] [--brake 150] [--mu 0.9]   # min rpm for one tumble
"""
import argparse, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco
from boxdroid_sim import model, controllers as C

RPM = C.RPM


def tumble(a, plan=None, video=None, rpm=None):
    m, d = model.build(a.radius, a.mu)
    plan = plan or [(1, 0, 0)] * 3 + [(0, 1, 0)] * 2 + [(-1, 0, 0)]
    c = C.TumbleController(m, d, plan, (rpm or a.rpm) / RPM, a.brake)
    v = None
    if video:
        from boxdroid_sim.video import Video; v = Video(m, video)
    x0 = d.xpos[c.w.cube].copy()
    while c.phase != "done" and d.time < 120:
        c.step(); mujoco.mj_step(m, d)
        if v:
            r = np.round(c.qd * RPM) + 0.0
            v.frame(d, f"outside (r = {a.radius*100:.0f} %, {(rpm or a.rpm):.0f} rpm)",
                    [f"t = {d.time:5.2f} s   {c.phase}", f"wheel X {r[0]:6.0f}  Y {r[1]:6.0f}  Z {r[2]:6.0f} rpm   tumbles: {c.tumbles}"],
                    2 if c.phase in ("spinup", "idle") else 1, c.phase == "brake")
    if v: v.close()
    return d.xpos[c.w.cube] - x0, c.tumbles


def threshold(a):
    lo, hi = 1000.0, 3500.0
    for _ in range(8):
        mid = (lo + hi) / 2
        dx, n = tumble(a, plan=[(1, 0, 0)], rpm=mid)
        if dx[0] > 0.2: hi = mid
        else: lo = mid
    print(f"radius {a.radius*100:.0f} %, brake {a.brake:.0f} Nm, mu {a.mu}: min ~{hi:.0f} rpm")


def twist(a):
    m, d = model.build(a.radius, a.mu)
    c = C.TwistController(m, d, a.rpm, a.brake)
    while c.phase != "done" and d.time < 20:
        c.step(); mujoco.mj_step(m, d)
    print(f"mu {a.mu}, {a.rpm:.0f} rpm -> yaw {c.w.yaw_deg():+.1f} deg")


def corner(a):
    m, d = model.build(a.radius, a.mu)
    r = a.radius * model.A
    C.place_on_corner(m, d, r)
    b = C.CornerBalancer(m, d, r)
    pushes = [(3.0, (30, 0, 0)), (6.5, (0, -40, 0)), (10.0, (-30, 30, 0))]   # N for 0.1 s
    v = None
    if a.video:
        from boxdroid_sim.video import Video; v = Video(m, a.video)
    mx = 0
    while d.time < 13.5:
        b.step(); d.xfrc_applied[b.w.cube, :3] = 0; push = None
        for t0, f in pushes:
            if t0 <= d.time < t0 + 0.1: d.xfrc_applied[b.w.cube, :3] = f
            if t0 <= d.time < t0 + 0.6: push = f
        mujoco.mj_step(m, d)
        if d.time > 0.5: mx = max(mx, b.tilt_deg)
        if b.tilt_deg > 25: print("fell over"); break
        if v:
            r_ = np.round(b.qd * RPM) + 0.0
            l0 = f"t = {d.time:5.2f} s   tilt {b.tilt_deg:4.2f} deg" + (f"   PUSH {np.linalg.norm(push)*0.1:.0f} Ns" if push is not None else "")
            v.frame(d, "outside (balancing on corner)", [l0, f"wheel X {r_[0]:5.0f}  Y {r_[1]:5.0f}  Z {r_[2]:5.0f} rpm   motor {np.abs(b.u).max():3.1f} Nm"], 1, push is not None)
    if v: v.close()
    print(f"max tilt after settling: {mx:.2f} deg")


def waddle(a):
    m, d = model.build(a.radius, a.mu)
    c = C.WaddleController(m, d, cycles=a.cycles)
    v = None
    if a.video:
        from boxdroid_sim.video import Video; v = Video(m, a.video)
    while not c.done and d.time < 120:
        c.step(); mujoco.mj_step(m, d)
        if v:
            p = d.xpos[c.w.cube]; r = np.round(c.qd * RPM) + 0.0
            v.frame(d, f"outside (waddle, mu = {a.mu})", [f"t = {d.time:5.2f} s   {c.label}",
                    f"wheel X {r[0]:5.0f}  Z {r[2]:5.0f} rpm   yaw {c.w.yaw_deg():+5.1f} deg   x {p[0]*100:+5.1f} cm"],
                    2 if c.label in ("spin up wheels", "wait") else 1, c.label.startswith("brake"))
    if v: v.close()
    p = d.xpos[c.w.cube]
    print(f"{a.cycles} cycles: x {p[0]*100:+.1f} cm, y {p[1]*100:+.1f} cm, yaw {c.w.yaw_deg():+.1f} deg, t {d.time:.1f} s")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario", choices=["tumble", "twist", "corner", "waddle", "threshold"])
    ap.add_argument("--radius", type=float, default=0.13, help="edge radius as fraction of edge length")
    ap.add_argument("--mu", type=float, default=0.9)
    ap.add_argument("--brake", type=float, default=150.0, help="brake torque [Nm]")
    ap.add_argument("--rpm", type=float, default=None)
    ap.add_argument("--cycles", type=int, default=5)
    ap.add_argument("--video", default=None)
    a = ap.parse_args()
    if a.scenario == "tumble":
        a.rpm = a.rpm or 2400
        dx, n = tumble(a, video=a.video); print(f"{n} tumbles, displacement {dx[:2]}")
    elif a.scenario == "twist":
        a.rpm = a.rpm or 1600; twist(a)
    elif a.scenario == "threshold": threshold(a)
    elif a.scenario == "corner": corner(a)
    else: waddle(a)
