"""MuJoCo model of the box droid: rounded cube, three orthogonal flywheels, balancing battery block.

All geometric/mass parameters live at the top of this file. Edge radius and floor friction are
build-time arguments, see build().
"""
import re
import numpy as np
import mujoco

A = 0.55          # edge length [m]
H = A / 2
M_SHELL = 12.0    # frame + panels [kg]
M_WHEEL = 3.0     # each flywheel [kg]
R_WHEEL = 0.16    # flywheel radius [m]
OFF = 0.18        # wheel offset from center along its axis [m]
M_BATT = 3.0      # battery/electronics block, placed to balance the wheels

I_SHELL = 5.0 / 18.0 * M_SHELL * A**2          # thin-walled cube
I_AX = 0.95 * M_WHEEL * R_WHEEL**2             # ring-like flywheel
I_TR = 0.5 * I_AX

def base_xml():
    wheels = ""
    axes = {"x": ("1 0 0", f"{-OFF} 0 0", "0 1 0 1.5708"),
            "y": ("0 1 0", f"0 {-OFF} 0", "1 0 0 1.5708"),
            "z": ("0 0 1", f"0 0 {-OFF}", "1 0 0 0")}
    for n, (ax, pos, rot) in axes.items():
        spoke_size = f"{R_WHEEL*0.95} 0.012 0.006"
        wheels += f"""
      <body name="w{n}" pos="{pos}">
        <joint name="j{n}" type="hinge" axis="{ax}" damping="0.0005"/>
        <inertial pos="0 0 0" mass="{M_WHEEL}" diaginertia="{I_AX if n=='x' else I_TR} {I_AX if n=='y' else I_TR} {I_AX if n=='z' else I_TR}"/>
        <geom type="cylinder" size="{R_WHEEL} 0.02" axisangle="{rot}" rgba=".55 .58 .62 1" contype="0" conaffinity="0" mass="0"/>
        <geom type="box" size="{spoke_size}" axisangle="{rot}" rgba=".9 .2 .15 1" contype="0" conaffinity="0" mass="0"/>
      </body>"""
    t = 0.012  # panel inset for visuals
    return f"""
<mujoco model="kisten-droide">
  <compiler angle="radian"/>
  <option timestep="0.0005" integrator="implicitfast"/>
  <visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/>
    <headlight ambient=".35 .35 .35" diffuse=".5 .5 .5"/></visual>
  <asset>
    <texture name="sand" type="2d" builtin="checker" rgb1=".86 .76 .58" rgb2=".80 .70 .52" width="512" height="512"/>
    <material name="sand" texture="sand" texrepeat="12 12"/>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".95 .9 .82" rgb2=".75 .82 .9" width="256" height="256"/>
  </asset>
  <worldbody>
    <light pos="2 -3 6" dir="-.3 .5 -1" diffuse=".8 .78 .7" castshadow="true"/>
    <geom name="floor" type="plane" size="20 20 .1" material="sand" friction="0.9 0.01 0.001"/>
    <body name="cube" pos="0 0 {H}">
      <freejoint/>
      <inertial pos="0 0 0" mass="{M_SHELL}" diaginertia="{I_SHELL} {I_SHELL} {I_SHELL}"/>
      <geom name="hull" type="box" size="{H} {H} {H}" group="3" rgba="0 0 0 0" friction="0.9 0.01 0.001" mass="0"/>
      <!-- opaque look (group 1) -->
      <geom type="box" size="{H-0.001} {H-0.001} {H-0.001}" group="1" rgba=".88 .86 .80 1" contype="0" conaffinity="0" mass="0"/>
      <geom type="box" size="{H*0.18} {H+0.002} {H+0.002}" pos="{H*0.45} 0 0" group="1" rgba=".90 .45 .08 1" contype="0" conaffinity="0" mass="0"/>
      <geom type="box" size="{H*0.55} {H*0.5} 0.004" pos="{-H*0.25} 0 {H}" group="1" rgba=".35 .36 .38 1" contype="0" conaffinity="0" mass="0"/>
      <geom type="sphere" size="0.035" pos="{-H*0.4} {H*0.25} {H}" group="1" rgba="1 .75 .1 1" contype="0" conaffinity="0" mass="0"/>
      <geom type="sphere" size="0.035" pos="{-H*0.4} {-H*0.25} {H}" group="1" rgba=".2 .5 1 1" contype="0" conaffinity="0" mass="0"/>
      <geom type="box" size="{H*0.6} 0.004 {H*0.6}" pos="{-H*0.25} {-H} 0" group="1" rgba=".35 .36 .38 1" contype="0" conaffinity="0" mass="0"/>
      <geom type="box" size="{H*0.6} 0.004 {H*0.6}" pos="{-H*0.25} {H} 0" group="1" rgba=".35 .36 .38 1" contype="0" conaffinity="0" mass="0"/>
      <!-- x-ray look (group 2) -->
      <geom type="box" size="{H} {H} {H}" group="2" rgba=".9 .88 .82 .18" contype="0" conaffinity="0" mass="0"/>
      <body name="batt" pos="{OFF} {OFF} {OFF}">
        <inertial pos="0 0 0" mass="{M_BATT}" diaginertia=".004 .004 .004"/>
        <geom type="box" size=".05 .05 .05" group="2" rgba=".15 .5 .2 1" contype="0" conaffinity="0" mass="0"/>
      </body>
      {wheels}
    </body>
    <camera name="track" mode="trackcom" pos="0.95 -2.0 1.0" xyaxes="0.908 0.419 0 -0.16 0.35 0.92"/>
  </worldbody>
  <actuator>
    <motor name="mx" joint="jx" ctrlrange="-800 800"/>
    <motor name="my" joint="jy" ctrlrange="-800 800"/>
    <motor name="mz" joint="jz" ctrlrange="-800 800"/>
  </actuator>
</mujoco>"""


def rounded_xml(r, mu=0.9):
    """Model XML with edge/corner radius r [m] and floor/hull friction mu."""
    x = base_xml().replace('friction="0.9 0.01 0.001"', f'friction="{mu} 0.01 0.001"')
    if r <= 0: return x
    # sphere samples (Fibonacci) + corner offsets -> convex hull = rounded cube
    n = 80; i = np.arange(n) + .5
    phi = np.arccos(1 - 2*i/n); th = np.pi*(1+5**.5)*i
    sp = np.c_[np.cos(th)*np.sin(phi), np.sin(th)*np.sin(phi), np.cos(phi)] * r
    c = H - r
    pts = np.vstack([sp + np.array([sx, sy, sz])*c for sx in (-1,1) for sy in (-1,1) for sz in (-1,1)])
    verts = " ".join(f"{v:.5f}" for v in pts.ravel())
    x = x.replace("</asset>", f'<mesh name="rc" vertex="{verts}"/></asset>')
    x = x.replace(f'<geom name="hull" type="box" size="{H} {H} {H}"', '<geom name="hull" type="mesh" mesh="rc"')
    x = x.replace(f'<geom type="box" size="{H-0.001} {H-0.001} {H-0.001}" group="1"', '<geom type="mesh" mesh="rc" group="1"')
    x = x.replace(f'<geom type="box" size="{H} {H} {H}" group="2"', '<geom type="mesh" mesh="rc" group="2"')
    x = x.replace(f'size="{H*0.18} {H+0.002} {H+0.002}"', f'size="{H*0.18} {H+0.002} {H-r}"')
    g = re.search(r'<geom type="box" size="[^"]*" pos="[^"]*" group="1" rgba=".90 .45 .08 1"[^>]*/>', x).group(0)
    x = x.replace(g, g + g.replace(f'size="{H*0.18} {H+0.002} {H-r}"', f'size="{H*0.18} {H-r} {H+0.002}"'))
    return x


def build(edge_radius_frac=0.13, mu=0.9):
    """Return (model, data) for a cube whose edge radius is edge_radius_frac * edge length."""
    m = mujoco.MjModel.from_xml_string(rounded_xml(edge_radius_frac * A, mu))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return m, d
