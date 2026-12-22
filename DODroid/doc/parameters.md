# D-Ov2Evo: parameters and tuning

D-O has parameters for its controllers (wheel speed, balance, position), the servo ranges and offsets, and the
"free animation": the head, neck and aerials moving by themselves with the droid's motion. All of them take effect
at once while the droid runs, and you can save them on the droid.

## Changing parameters

- **Left remote:** the droid's menu (named after your droid) > Parameters.... Change a value; it's saved on the droid.
- **Monaco Deck:** the droid's parameter page.
- **Serial console:** `params` lists all of them with their values, `param <group> <name> <value>` sets one (for example `param Balance kp 22`), and `store` saves them.

Parameters are in groups: `Servos`, `Drive`, `Balance`, `Position`, `Aerials`, `FreeAnim`. Below, `Balance → kp`
means the parameter `kp` in the group `Balance`.

**Uploading new firmware resets all parameters** to the defaults in [include/DOConfig.h](../include/DOConfig.h).
Write your changes down before you update. To change a default for good, change it in `DOConfig.h`.

For tuning, also watch [this video](https://youtu.be/js-mdBn3Gb8). It shows the older firmware, but the ideas are
the same.

## Axis conventions

**Servos:**
- Neck pitch: negative forward, positive backward
- Head pitch: negative forward, positive backward
- Head roll: negative to the left (in driving direction), positive to the right
- Head heading: negative to the right, positive to the left

**IMU:** x forward, y left, z up.

## Compile-time settings

These are only in [include/DOConfig.h](../include/DOConfig.h). Check them before your first build.

- `HEAD_COUNTERWEIGHT` (default `true`): set it to `false` if your D-O has no head counterweight. That switches off `FreeAnim → neck_imu_pitch`: without a counterweight, moving the neck with the body pitch pitches the body again, and D-O swings violently.

## Servos

Servo positions are 180° at center. Each range is ± around center plus the offset. All take effect at once.

| Name | Default | |
|---|---|---|
| `neck_range` | 45 | Neck range, ± degrees. Careful: without a head counterweight it's easy to nosedive when the neck holds the head too low. With a counterweight, the counterweight limits the neck to ±45°; more and the servo blocks and eventually gives up. |
| `neck_offset` | 0 | Neck center, degrees. The servo gear and the neck axis don't always mesh exactly upright; correct it here. Mind the ±45° limit with a counterweight. |
| `roll_range`, `roll_offset` | 45, 0 | Head roll |
| `pitch_range`, `pitch_offset` | 45, 0 | Head pitch |
| `heading_range`, `heading_offset` | 90, 0 | Head heading. ("Heading" rather than "yaw": its letter h can't be confused with the axis y.) |

## Free animation

These make your D-O move differently from everyone else's. All take effect at once, and many react to the IMU, so
you can try them without driving: hold D-O, turn it left and right, move it back and forth.

### How it fits together

The neck angle matters most: it moves the head forward and back, which is what makes D-O look natural. It also
moves weight, so it affects the body's balance.

```
nod      = lean + pitch_at_rest
         + neck_imu_accel · ax
         + neck_sp_accel  · (speed_goal − speed)
         + neck_speed     · speed
         + neck_speed_sp  · speed_goal          (half of it when reversing)

neck     = nod + neck_imu_pitch · pitch         (only with HEAD_COUNTERWEIGHT), limited to ±neck_range
head pitch   = −nod + head_pitch_spd_sp · speed_goal + Head/Move pitch
head heading = head_heading_turn · turn_rate + Head/Move heading
head roll    = −head_roll_turn  · turn_rate + Head/Move roll
aerials      = 90° + Aerials offset + aerial_speed · speed_goal (+ Aerials anim while a twitch button is pressed)
```

where
- `lean` is the neck lean from the remote (input `nod`, default: the secondary remote's stick, up and down), scaled to `neck_range`,
- `pitch_at_rest` is the body pitch the self-test measured,
- `ax` is the forward acceleration the IMU measures (not corrected for gravity),
- `speed` is the speed over ground from the wheel encoders, in mm/s,
- `speed_goal` is the speed the stick asks for, in mm/s; `speed_goal − speed` is 0 while the stick is centered,
- `pitch` is the body pitch from the IMU,
- `turn_rate` is the turn rate from the gyro, in °/s,
- `Head/Move ...` is the head motion from the remote while Head/Move is held.

The head pitch gets `−nod`, so it stays level while the neck moves. The head roll reacts to the turn rate, not to the
body's roll: D-O doesn't roll unless it's falling over, but a head that leans into turns looks good. Try negative
values to lean out of turns.

Speeds go up to `Drive → max_speed` (1000 mm/s), so gains on speeds are small numbers.

| Name | Default | Unit | |
|---|---|---|---|
| `neck_imu_accel` | 0 | ° per g | Neck from the measured acceleration: head forward or back while speeding up or slowing down. |
| `neck_imu_pitch` | 0.7 | ° per ° | Neck from the body pitch: keeps the head upright while the body pitches. **Only with a head counterweight.** Keep it a little below 1.0: even the servo's torque pitches the body some and can make it swing. |
| `neck_sp_accel` | -0.005 | ° per mm/s | Neck from the difference between speed goal and speed: moves the head forward as soon as the stick is pushed. |
| `neck_speed` | -0.01 | ° per mm/s | Neck from the speed over ground: the main way to lean the head forward as D-O gains speed. |
| `neck_speed_sp` | -0.04 | ° per mm/s | Neck from the speed goal: pushes the head forward while D-O is still accelerating, and keeps it there. Halved when reversing. |
| `head_pitch_spd_sp` | -0.01 | ° per mm/s | Head pitch from the speed goal: tilts the head up or down with the stick. |
| `head_roll_turn` | 0.10 | ° per °/s | Head roll from the turn rate. |
| `head_heading_turn` | 0.14 | ° per °/s | Head heading from the turn rate: D-O looks into the turn. |
| `aerial_speed` | 0.05 | ° per mm/s | Aerials from the speed goal. |
| `head_anneal_delay` | 0.3 | s | After Head/Move is released, wait this long... |
| `head_anneal_time` | 0.5 | s | ...then bring the head back to center over this time. All head servos arrive at center at the same moment. |

## PID controllers

How the controllers work together is in [Control concept](control-concept.md). Read it before you change these.

| Name | Default | |
|---|---|---|
| `Drive → wheel_kp`, `wheel_ki`, `wheel_kd` | 0.06, 0.8, 0 | Wheel speed controllers, one per wheel. See below. |
| `Balance → kp`, `ki`, `kd` | 32, 0, 0 | Balance controller. See below. |
| `Position → auto_kp`, `auto_ki`, `auto_kd` | 6, 0.2, 0 | Position controller in auto position, while the stick is centered. All 0: you can push D-O around by hand while it stands. |
| `Position → kp`, `ki`, `kd` | 1.2, 0.2, 0 | Position controller in position mode. |
| `Drive → heading_kp`, `heading_kd` | 5, 2 | Heading hold while driving: correction per degree of heading error, and per °/s of turn rate error. Both 0: off. |

### Tuning the wheel speed controller

Start in the station, with the wheels free. That finds the upper limit for `wheel_kp`: raise it until the motors
start to chatter or sound rough at a steady speed, then go back to about half. The station can't show the limit for
`wheel_ki`, though: in the station the wheels don't carry the droid's weight.

`wheel_ki` makes the wheels reach the speed they're asked for. Too much of it and D-O **rocks back and forth at about
3 Hz while driving**: the wheel controllers swing together with the body. If yours does that, lower `wheel_ki` (and
raise `wheel_kp` a little, within its limit).

For a motor on its own, outside the droid, see [Calibrating the drive motors](motor-calibration.md).

### Tuning the balance controller

D-O stands without the balance controller; `Balance → kp` 0 makes it a pure roly-poly. The balance controller
keeps the body's pitch steady while D-O drives.

- `kp`: more gives less swing at starts and stops, but slower acceleration. 32 is a good start.
- `kd`: 1 or 2 can take a little more of the swing off. More makes it worse.
- `ki`: leave it at 0. It fights the body's natural lean while driving, and D-O gets slow.

## Other parameters

| Name | Default | |
|---|---|---|
| `Drive → max_speed` | 1000 | Maximum speed over ground, mm/s |
| `Drive → accel` | 2500 | Acceleration for speed and turn goals, mm/s² |
| `Drive → speed_axis_gain` | 1.0 | Stick (−1 to 1) to speed: `speed goal = speed_axis_gain · stick · max_speed` |
| `Drive → rot_axis_gain` | 0.4 | Stick to turn: `turn goal = rot_axis_gain · stick · max_speed` (as a wheel speed difference) |
| `Drive → deadband` | 10 | Motor PWM deadband (255 = 100 %): smaller outputs give no PWM at all. Quiets the motor whine at rest. |
| `Position → auto_control` | on | Switch to auto position when the stick is centered. Off: D-O stays in velocity mode. |
| `Balance → lean_head_to_body` | 0 | Moves the balance goal against the neck lean, so the body counters the head's weight. Helps D-O stay in place when the neck moves, especially without a head counterweight. Not affected by free animation. |
| `Aerials → offset` | 0 | Aerial rest position, degrees |
| `Aerials → anim` | -45 | How far an aerial moves when its twitch button is pressed, degrees |
