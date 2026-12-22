# D-Ov2Evo: control concept

This page explains how D-O's controllers work together, and which parameters act where. The parameters themselves
are in [Parameters](parameters.md).

## D-O is a roly-poly

D-O's body hangs below the wheel axle, weighted like a roly-poly toy. It stands upright on its own, even with the
motors off. It is **not** an inverted pendulum that falls over without control.

What the balance controller does is keep the body's pitch steady while D-O drives. When the wheel speeds up, the
body swings back; when it brakes, the body swings forward. Without control, D-O would rock after every start and
stop.

## The cascade

```
 stick (speed, turn)                       position PID (auto or manual)
        |                                       |  goal: position when switched on
        v                                       v  input: mean wheel position
  speed / turn goal  <--------------------------+
        |
        v
  acceleration ramp (Drive → accel), limited to Drive → max_speed
        |
  heading hold: corrects the turn (input: gyro heading, goal: moved by the turn command)
        |
        +---- minus balance PID output (input: IMU pitch, goal: pitch at rest)
        v
  left wheel goal  = speed + turn − balance
  right wheel goal = speed − turn − balance
        |
        v
  wheel speed PIDs (input: encoder speed) --> motor PWM
```

The same as a drawing:

![D-O drive control](../../Documentation/D-O/D-O%20Drive%20Control.png)

The drawing doesn't show heading hold yet: it sits in the turn rate path, between the remote and the mix.
`DOVelControlOutput`, `DOPosControlInput` and `DOPosControlOutput` are the classes in
[DODriveController.h](../include/DODriveController.h) that do the adding and switching.

The control loop runs at about 100 Hz and alternates between drive and head, so each of them runs at about 50 Hz.

### Level 0: wheel speed

One PID controller per wheel sets the wheel's speed. Its input is the wheel encoder, its output the motor PWM
(−255 to 255). Its goal comes from the levels above. Parameters: `Drive → wheel_kp`, `wheel_ki`, `wheel_kd`, and the
PWM deadband `Drive → deadband`.

The integral part is limited to the PWM range: integrating beyond what the motor can do makes no sense.

### Level 1: speed, turn and balance

The stick gives a speed and a turn goal (scaled with `Drive → speed_axis_gain`, `rot_axis_gain` and `max_speed`). A
ramp limits how fast they change (`Drive → accel`).

**Heading hold** keeps D-O on course with the gyro while driving or turning: the turn command moves the heading
goal, and the controller corrects the turn when D-O drifts off (`Drive → heading_kp`, `heading_kd`). It's only
active while D-O drives or turns, so you can still turn D-O by hand while it stands. The gyro's drift is learned
while the wheels stand still.

**Balance:** a PID controller compares the body's pitch with its goal, the pitch at rest that the self-test
measured. Its output is a wheel speed for both wheels, which moves the wheels under the body so the body swings back to its
goal. Parameters: `Balance → kp`, `ki`, `kd`.

If the neck leans forward, the head's weight moves forward too. `Balance → lean_head_to_body` shifts the balance
goal against the neck lean, so the body counters it:
`goal = pitch at rest − lean_head_to_body · lean`. This assumes the head's weight is balanced by a matching shift
of the body counterweight; it works well enough, but floor friction and motor speed still make D-O drift a little.

The self-test's pitch at rest isn't perfect either: an uneven floor can make D-O stand slightly off balance, and the
servos may settle a fraction of a degree away from where they were at startup. So D-O drifts slightly in velocity
mode. Auto position takes care of that at rest.

### Level 2: position

At rest, D-O shouldn't drift. After 0.5 s with the stick centered, D-O switches to auto position (if
`Position → auto_control` is on). A position PID controller takes the mean of the two wheel positions as its input
and the position at the switch as its goal, and gives a speed goal to level 1. It gives no turn goal, so you can turn
D-O by hand while it holds its position. Parameters: `Position → auto_kp`, `auto_ki`, `auto_kd`.

Position mode works the same way with its own parameters (`Position → kp`, `ki`, `kd`), but stays on until you
switch it off.

## Where the free animation comes in

The free animation (neck, head and aerials moving with the droid's motion) is separate from the drive control. It
reads the same signals (IMU, wheel speed, speed goal) but only moves servos. The details are in
[Parameters](parameters.md#free-animation).

It does affect the drive in two ways:
- the neck moves weight, which pitches the body; the balance controller sees that like any other pitch,
- `Balance → lean_head_to_body` couples the neck lean into the balance goal on purpose.

With a head counterweight, the head and neck barely shift D-O's balance. Without one, keep the neck moves gentle and
use `lean_head_to_body`.
