# BoxDroid

A cube-shaped droid (≈ 55 cm edge, rounded edges) that moves by **tumbling over its edges**,
inspired by the box droid in the *Spaceballs 2* trailer (2027). Propulsion follows the
Cubli principle: three orthogonal flywheels, spun up by BLDC motors and stopped by
regulated hydraulic brakes; the wheel's angular momentum is transferred to the body.

Status: **concept + simulation**. No hardware yet, firmware not started.

## Folder layout

```
BoxDroid/
├── README.md               this file
├── CLAUDE.md               context and task list for Claude Code
├── docs/
│   ├── design-notes.md     concept, mechanics, actuation, decisions
│   └── simulation-results.md   numbers from the MuJoCo studies
├── sim/                    MuJoCo simulation (Python)
│   ├── boxdroid_sim/       model, controllers, video writer
│   ├── scripts/run.py      scenarios: tumble, twist, corner, waddle, threshold
│   └── requirements.txt
└── firmware/
    └── README.md           planned firmware architecture (ESP32 + BNO085 + CAN BLDC + brake control)
```

## Quick start (simulation)

```bash
cd sim
pip install -r requirements.txt
python scripts/run.py tumble --video tumble.mp4     # 6 tumbles incl. direction changes
python scripts/run.py twist --rpm 1600             # yaw in place on a face
python scripts/run.py corner --video corner.mp4    # balance on a corner, with pushes
python scripts/run.py waddle --video waddle.mp4    # fridge-walking gait for fine positioning
python scripts/run.py threshold --radius 0.13 --brake 150
```

Video rendering needs `ffmpeg` on the PATH; on headless Linux set `MUJOCO_GL=egl` (default)
or `osmesa`, on macOS use `MUJOCO_GL=glfw`.
