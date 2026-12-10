# BoxDroid simulation (MuJoCo)

```
boxdroid_sim/model.py        geometry/mass parameters, rounded-cube mesh, build(edge_radius_frac, mu)
boxdroid_sim/controllers.py  TumbleController, TwistController, CornerBalancer, WaddleController
boxdroid_sim/video.py        side-by-side video (outside + x-ray) with HUD, via ffmpeg
scripts/run.py               scenarios: tumble | twist | corner | waddle | threshold
```

Actuation model: one torque actuator per wheel represents motor (|τ| ≤ 6 Nm, `T_MOTOR`) and brake
(|τ| ≤ `T_BRAKE`, only opposing wheel spin). Timestep 0.5 ms, implicitfast integrator.
The visible shell is group 1, the transparent x-ray shell group 2, the collision hull group 3 (hidden).

Limitations: rigid frame–shell connection, ideal brake (no pressure dynamics), perfect state
knowledge (no sensor noise), contact model with few contact points on the flat face.
