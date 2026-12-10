"""Controllers for the box droid simulation.

Actuation model (per flywheel): one BLDC motor (torque-limited, T_MOTOR) plus one
regulated friction brake (torque-limited, T_BRAKE; can only oppose the wheel's spin).
Both act between wheel and body, so in MuJoCo they share one torque actuator per wheel.
"""
import numpy as np
import mujoco
from .model import A, H, I_AX

T_MOTOR = 6.0     # BLDC peak torque at the wheel [Nm]
T_BRAKE = 150.0   # hydraulic brake torque [Nm] (must be well above M*g*(a/2-r) ~ 47 Nm)
RPM = 60 / (2 * np.pi)


class Wheels:
    """Helper giving access to the three wheel joints (x, y, z in body frame)."""
    def __init__(self, m, d):
        self.m, self.d = m, d
        self.jid = [m.joint(f"j{n}").id for n in "xyz"]
        self.dof = [m.jnt_dofadr[j] for j in self.jid]
        self.qadr = [m.jnt_qposadr[j] for j in self.jid]
        self.cube = m.body("cube").id
        self.lock = [0.0, 0.0, 0.0]

    def qd(self):
        return np.array([self.d.qvel[i] for i in self.dof])

    def q(self):
        return np.array([self.d.qpos[i] for i in self.qadr])

    def hold(self):
        """Brake engaged on all wheels: keep them at their lock angle."""
        return np.clip(-40 * (self.q() - self.lock) - 2.0 * self.qd(), -T_BRAKE, T_BRAKE)

    def spin_torque(self, k, target):
        return float(np.clip(5 * (target - self.qd()[k]), -T_MOTOR, T_MOTOR))

    def brake_torque(self, k, t_brake=None):
        tb = T_BRAKE if t_brake is None else t_brake
        w = self.qd()[k]
        return -np.sign(w) * tb if abs(w) > 2 else -50 * w

    def body_R(self):
        return self.d.xmat[self.cube].reshape(3, 3)

    def yaw_deg(self):
        R = self.body_R()
        return np.degrees(np.arctan2(R[1, 0], R[0, 0]))


class TumbleController:
    """Tumble over an edge in a list of world directions.

    Per tumble: pick the wheel whose axis is parallel to the tipping edge, spin it up
    with the motor, coast briefly, then brake hard. Angular momentum moves into the body.
    """
    def __init__(self, m, d, plan, w_target, t_brake=None):
        self.w = Wheels(m, d)
        self.m, self.d, self.plan, self.wt = m, d, list(plan), w_target
        self.tb = T_BRAKE if t_brake is None else t_brake
        self.phase, self.t0, self.k, self.sign = "idle", d.time, None, 1.0
        self.w.lock = list(self.w.q())
        self.tumbles = 0

    def step(self):
        d, w = self.d, self.w
        t = d.time
        qd = w.qd()
        u = w.hold()
        bw = d.qvel[3:6]
        if self.phase == "idle":
            if t - self.t0 > 0.6 and np.linalg.norm(bw) < 0.05:
                if not self.plan:
                    self.phase = "done"
                else:
                    dvec = np.array(self.plan.pop(0), float)
                    n = np.cross([0, 0, 1], dvec)          # rotation axis for tipping toward dvec
                    proj = w.body_R().T @ n
                    self.k = int(np.argmax(np.abs(proj)))
                    self.sign = np.sign(proj[self.k])
                    self.phase, self.t0 = "spinup", t
        elif self.phase == "spinup":
            u[self.k] = w.spin_torque(self.k, self.sign * self.wt)
            if abs(self.sign * self.wt - qd[self.k]) < 0.5:
                self.phase, self.t0 = "coast", t
        elif self.phase == "coast":
            u[self.k] = w.spin_torque(self.k, self.sign * self.wt)
            if t - self.t0 > 0.5:
                self.phase, self.t0 = "brake", t
        elif self.phase == "brake":
            u[self.k] = w.brake_torque(self.k, self.tb)
            if abs(qd[self.k]) < 0.3:
                w.lock[self.k] = w.q()[self.k]
                self.phase, self.t0 = "tumble", t
                self.tumbles += 1
        elif self.phase == "tumble":
            if t - self.t0 > 0.4 and np.linalg.norm(bw) < 0.05:
                self.phase, self.t0 = "idle", t
        d.ctrl[:] = u
        self.qd = qd


class TwistController:
    """Yaw in place on a face: spin the currently vertical wheel, then brake it."""
    def __init__(self, m, d, rpm, t_brake=None):
        self.w = Wheels(m, d); self.d = d
        R = self.w.body_R()
        self.k = int(np.argmax(np.abs(R[2, :])))          # body axis closest to world z
        self.target = np.sign(R[2, self.k]) * rpm / RPM
        self.tb = T_BRAKE if t_brake is None else t_brake
        self.phase, self.t0 = "spinup", d.time
        self.w.lock = list(self.w.q())

    def step(self):
        w, d = self.w, self.d
        u = w.hold(); qd = w.qd()
        if self.phase == "spinup":
            u[self.k] = w.spin_torque(self.k, self.target)
            if abs(self.target - qd[self.k]) < 0.5 and d.time - self.t0 > 0.3:
                self.phase = "brake"
        elif self.phase == "brake":
            u[self.k] = w.brake_torque(self.k, self.tb)
            if abs(qd[self.k]) < 0.3:
                w.lock[self.k] = w.q()[self.k]; self.phase, self.t0 = "settle", d.time
        elif self.phase == "settle":
            if d.time - self.t0 > 1.0 and np.linalg.norm(d.qvel[3:6]) < 0.01:
                self.phase = "done"
        d.ctrl[:] = u
        self.qd = qd


class CornerBalancer:
    """PD balance on a (rounded) corner plus wheel-momentum feedback.

    The wheel-momentum term (KH < 0) plays the role of the integrator: without it a small
    COM offset makes the wheels run away (13 800 rpm after 30 s in sim).
    """
    KP, KD, KH = 300.0, 60.0, -3.0

    def __init__(self, m, d, edge_radius, corner_sign=(-1, -1, -1)):
        self.w = Wheels(m, d); self.d = d
        self.C = H - edge_radius
        self.sgn = np.array(corner_sign, float)

    def step(self, on=True):
        d, w = self.d, self.w
        R = w.body_R()
        p = d.xpos[w.cube] + R @ (self.sgn * self.C)       # center of the corner sphere
        rv = d.subtree_com[w.cube] - p
        th = np.cross([0, 0, 1], rv / np.linalg.norm(rv))   # horizontal tilt vector
        om = R @ d.qvel[3:6]; om_h = om - np.array([0, 0, om[2]])
        qd = w.qd()
        hw = R @ (I_AX * qd); hh = hw - np.array([0, 0, hw[2]])
        tau = -self.KP * th - self.KD * om_h + self.KH * hh   # desired torque on body (world)
        u = np.clip(-(R.T @ tau), -T_MOTOR, T_MOTOR) if on else np.zeros(3)
        d.ctrl[:] = u
        self.tilt_deg = np.degrees(np.linalg.norm(th)); self.u = u; self.qd = qd
        return self.tilt_deg


def place_on_corner(m, d, edge_radius, tilt_deg=1.5):
    """Put the cube on its (-,-,-) corner with the body diagonal vertical (+ small tilt)."""
    th = np.arccos(1 / np.sqrt(3)) + np.radians(tilt_deg)
    k = np.array([1, -1, 0]) / np.sqrt(2)
    d.qpos[3:7] = np.r_[np.cos(th / 2), np.sin(th / 2) * k]
    d.qpos[0:3] = [0, 0, edge_radius + np.sqrt(3) * (H - edge_radius) + 0.002]
    mujoco.mj_forward(m, d)


class WaddleController:
    """Fridge-walking gait on a face.

    Cycle: spin X wheel (tilt) and Z wheel (yaw) -> brake X (rock onto one edge) and,
    `delay` s later, brake Z (yaw about that edge) -> land -> spin Z the other way and
    brake while flat (yaw back about the center, amount from IMU yaw error).
    Net effect ~ e*sin(alpha) forward per cycle, e = a/2 - r.
    """
    def __init__(self, m, d, rpm_tilt=1100, rpm_twist=1100, delay=0.1, cycles=5, tilt_sign=-1, flat_gain=1.3):
        self.w = Wheels(m, d); self.d = d
        self.wx = tilt_sign * rpm_tilt / RPM; self.wt = rpm_twist / RPM
        self.delay, self.gain = delay, flat_gain
        self.seq = []
        for _ in range(cycles):
            self.seq += [("spin", {0: self.wx, 2: self.wt}), ("brake_tilt", None), ("wait", 1.2),
                         ("spin", {2: "auto"}), ("brake", 2), ("wait", 1.0)]
        self.i, self.t0, self.braking = 0, d.time, set()
        self.yaw0 = self.w.yaw_deg(); self.label = "start"
        self.w.lock = list(self.w.q())

    @property
    def done(self):
        return self.i >= len(self.seq)

    def step(self):
        d, w = self.d, self.w
        if self.done:
            d.ctrl[:] = w.hold(); return
        qd, q = w.qd(), w.q()
        u = w.hold()
        kind, arg = self.seq[self.i]
        if kind == "spin" and arg.get(2) == "auto":
            # yaw back while flat; calibrated: ~27 deg at 1200 rpm for mu = 0.9 (angle ~ rpm^2)
            err = w.yaw_deg() - self.yaw0
            arg = {2: -np.sign(err) * 1200 * np.sqrt(self.gain * abs(err) / 27) / RPM}
            self.seq[self.i] = ("spin", arg)
        if kind == "spin":
            self.label = "spin up wheels"
            ok = True
            for k, wt in arg.items():
                u[k] = w.spin_torque(k, wt); ok &= abs(wt - qd[k]) < 0.5
            if ok and d.time - self.t0 > 0.3:
                self.i += 1; self.t0 = d.time; self.braking = set()
        elif kind == "brake_tilt":
            dt = d.time - self.t0
            self.braking.add(0)
            if dt >= self.delay: self.braking.add(2)
            self.label = "brake X: rock onto edge" + (" + brake Z: yaw" if 2 in self.braking else "")
            fin = True
            for k in (0, 2):
                if k in self.braking:
                    if abs(qd[k]) > 0.3: u[k] = w.brake_torque(k); fin = False
                    else: w.lock[k] = q[k]
                else:
                    fin = False
            if fin: self.i += 1; self.t0 = d.time
        elif kind == "brake":
            self.label = "brake Z: yaw back (flat)"
            if abs(qd[arg]) > 0.3: u[arg] = w.brake_torque(arg)
            else: w.lock[arg] = q[arg]; self.i += 1; self.t0 = d.time
        else:
            self.label = "wait"
            if d.time - self.t0 > arg and np.linalg.norm(d.qvel[3:6]) < 0.02:
                self.i += 1; self.t0 = d.time
        d.ctrl[:] = u
        self.qd = qd
