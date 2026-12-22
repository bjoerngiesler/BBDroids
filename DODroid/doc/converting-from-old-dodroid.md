# Converting from the old DODroid firmware

This guide is for builders whose D-O runs the old D-O firmware, with remotes running the old `Remote` firmware from
BBDroids. Both are retired and kept in [Attic](../../Attic) (the old D-O firmware as `Attic/DODroid`). The current
`DODroid` firmware and the Monaco Remotes firmware replace them. The hardware stays the same: you don't need to rewire or reprint anything.

Plan for an hour or two. You flash both remotes and the droid, and set them up again.

## What changes

| | Old | New |
|---|---|---|
| Droid firmware | old `BBDroids/DODroid` (now `Attic/DODroid`) | `BBDroids/DODroid` (was called `NewDODroid` for a while) |
| Remote firmware | `BBDroids/Remote` (now `Attic/Remote`) | `BBRemotes/apps/MonacoRemotes`, in its own repository [BBRemotes](https://github.com/bjoerngiesler/BBRemotes) |
| Libraries | LibBB inside BBDroids | [LibBB](https://github.com/bjoerngiesler/LibBB) and BBRemotes as their own repositories. PlatformIO downloads them by itself; you don't need to download them yourself. |
| Pairing | No password | Droid and remotes pair only if they share a password. The droid gets it from a file `bbr_password.txt` at build time. |
| XBee setup | Configured by the firmware in AT mode | Configured by the firmware in API mode, the first time it starts. Nothing to do by hand. |
| Parameters | One flat list (`bal_kp`, `fa_neck_speed`, ...) | Groups (`Balance → kp`, `FreeAnim → neck_speed`, ...); see the table below |
| Head control | Fixed: button 3 held | The action "Head/Move", which you put on any button |
| Console | Wi-Fi and serial | Serial only |

New in the current firmware:
- **Live parameters from the remote.** Change and save parameters from the left remote's menu (the droid's menu, named after your droid, > Parameters...) or from Monaco Deck, no computer needed.
- **E-stop.** Both top buttons + Confirm on either remote. D-O freezes: drive off, wheels braked, head and neck hold still. See [Usage](usage.md#e-stop).
- **Heading hold.** The gyro keeps D-O driving straight.
- **Low-battery lock.** Instead of shutting everything down, D-O locks the drive and head but keeps the radio, so the remote still shows what's wrong.
- **Status on the remote.** The letter "D" on the left remote's bottom bar shows the droid's state at a glance.

**The old remote firmware can't drive the new D-O firmware, and the new remote firmware can't drive the old one.** Convert
the remotes and the droid together.

## 1. Write down your parameters

Flashing erases everything the droid has stored. If you changed parameters on your D-O, open the old firmware's
serial console and write down every value you changed. The table at the end of this guide shows each one's new
name.

## 2. Get the software

- **BBDroids:** if you have it already, pull the newest version (see [When the software has changed](building-and-flashing.md#when-the-software-has-changed)). Otherwise clone it as described in [Building and flashing](building-and-flashing.md).
- **BBRemotes:** clone [BBRemotes](https://github.com/bjoerngiesler/BBRemotes) the same way, into its own folder next to BBDroids.

## 3. Choose a password

Pick one password for your droid and your remotes. It keeps other people's remotes from pairing with your droid
at a convention. It doesn't have to be strong, but don't reuse a password you use elsewhere.

## 4. Flash the remotes

1. In VS Code, open the folder `apps/MonacoRemotes` inside BBRemotes.
2. Optional, but it saves a step: create a file `bbr_password.txt` in that folder, next to `platformio.ini`, with the password on the first line. Both remotes then start with it.
3. Upload the firmware to both remotes, one after the other. Both get the same firmware; each one finds out by itself whether it is the left or the right one. [Building and flashing](building-and-flashing.md#build-and-upload-the-remote-firmware) shows how, including the button dance for older ESP32 boards.

The left remote's display keeps its firmware: it comes pre-flashed and doesn't need an update.

## 5. Set up the remotes

The [Monaco Remotes guide](https://github.com/bjoerngiesler/BBRemotes/blob/main/apps/MonacoRemotes/README.md)
explains the controls and menus. In short:
1. **Left remote:** if you didn't use `bbr_password.txt`, set the password in Remotes... > Password....
2. **Right remote:** if you didn't use `bbr_password.txt`, connect it by USB, open a serial monitor at 115200 baud and type `rss password <your password>`.
3. **Pair the remotes with each other** from the left remote: Remotes... > Pair remote....

## 6. Flash the droid

1. In VS Code, open the folder `DODroid` inside BBDroids. (If you pulled BBDroids before, this folder now holds the new firmware; the old one moved to `Attic/DODroid`.)
2. Create the file `bbr_password.txt` in that folder, next to `platformio.ini`, with the same password on the first line. Without it the build stops with a message saying so. Git ignores this file, so it never gets uploaded anywhere; don't share it.
3. Connect the MKR WiFi 1010 by USB and choose "Upload" in PlatformIO's menu.
4. Disconnect USB, put D-O on the floor with room around it, and switch it on. It runs the [self-test](usage.md#the-self-test). The status LED should turn green.

## 7. Pair the droid

1. Switch on both remotes and D-O.
2. On the left remote: Droids... > New droid..., choose **XBee**, and wait for the search (a few seconds).
3. Choose your D-O from the list.

The pairing is stored on both sides. After the next restart they find each other by themselves.

## 8. Put Head/Move on a button

With the old firmware the head followed the remote while button 3 was held. Now that is an action you place
yourself, on any button of either remote: on the left remote, Actions... > On buttons..., then choose Head/Move.

Until you do this, the head doesn't follow the remote.

## 9. Restore your parameters

Enter the values you wrote down in step 1, on the left remote (the droid's menu, named after your droid, > Parameters...) or on the serial console:
```
param Balance kp 22
store
```
`store` saves them. Without it they're gone after the next restart.

**Check one default:** `Balance → kp` is 32 now. Some older documentation says 20.

## 10. Test

1. **Station first.** With D-O in its station (wheels free), switch the drive on with a click on the left stick. The wheels should turn the way you push the stick.
2. **E-stop.** Press both top buttons and Confirm on a remote. The wheels must stop at once and the drive must stay off. Clear it on the left remote in the droid's menu (Clear E-Stop), or on the console with `d-o estop reset`.
3. **On the floor.** Drive slowly first.

## Old and new parameter names

The old firmware had one flat list of parameters, with prefixes such as `bal_` or `fa_` to tell them apart. The new
firmware sorts them into **groups** instead: `Servos`, `Drive`, `Balance`, `Position`, `Aerials` and `FreeAnim`. A
parameter is named by its group and its name, so the prefixes are gone: `bal_kp` is now `kp` in the group
`Balance`, written `Balance → kp` in these pages.

The groups show up everywhere:
- **On the left remote**, the droid's menu > Parameters... lists the groups first; pick one to see its parameters.
- **In Monaco Deck**, the parameters are shown by group.
- **On the console**, `params` lists them by group, and `param` takes the group first: `param Balance kp 22`. Group and name are case-sensitive.

| Old name | Group | New name |
|---|---|---|
| `neck_range`, `neck_offset` | `Servos` | `neck_range`, `neck_offset` |
| `head_roll_range`, `head_roll_offset` | `Servos` | `roll_range`, `roll_offset` |
| `head_pitch_range`, `head_pitch_offset` | `Servos` | `pitch_range`, `pitch_offset` |
| `head_heading_range`, `head_heading_offset` | `Servos` | `heading_range`, `heading_offset` |
| `mot_deadband` | `Drive` | `deadband` |
| `wheel_kp`, `wheel_ki`, `wheel_kd` | `Drive` | `wheel_kp`, `wheel_ki`, `wheel_kd` |
| `accel`, `max_speed` | `Drive` | `accel`, `max_speed` |
| `speed_axis_gain`, `rot_axis_gain` | `Drive` | `speed_axis_gain`, `rot_axis_gain` |
| (new) | `Drive` | `heading_kp`, `heading_kd` |
| `bal_kp`, `bal_ki`, `bal_kd` | `Balance` | `kp`, `ki`, `kd` |
| `lean_head_to_body` | `Balance` | `lean_head_to_body` |
| `auto_pos_control` | `Position` | `auto_control` |
| `auto_pos_kp`, `auto_pos_ki`, `auto_pos_kd` | `Position` | `auto_kp`, `auto_ki`, `auto_kd` |
| `pos_kp`, `pos_ki`, `pos_kd` | `Position` | `kp`, `ki`, `kd` |
| `aerial_offset`, `aerial_anim` | `Aerials` | `offset`, `anim` |
| `fa_neck_imu_pitch`, `fa_neck_imu_accel`, `fa_neck_sp_accel` | `FreeAnim` | `neck_imu_pitch`, `neck_imu_accel`, `neck_sp_accel` |
| `fa_neck_speed`, `fa_neck_speed_sp` | `FreeAnim` | `neck_speed`, `neck_speed_sp` |
| `fa_head_pitch_speed_sp` | `FreeAnim` | `head_pitch_spd_sp` |
| `fa_head_roll_turn`, `fa_head_heading_turn` | `FreeAnim` | `head_roll_turn`, `head_heading_turn` |
| `fa_aerial_speed` | `FreeAnim` | `aerial_speed` |
| `fa_head_anneal_time` | `FreeAnim` | `head_anneal_time` |
| (new) | `FreeAnim` | `head_anneal_delay` |

What each one does is in [Parameters](parameters.md).

## If something goes wrong

- **The build stops and asks for `bbr_password.txt`:** the file is missing or in the wrong folder. It goes next to `platformio.ini`.
- **The remote doesn't find D-O:** is D-O switched on and past its self-test? Is the switch next to the XBee on D-O's main board set towards the XBee's pointed end?
- **"Droid uses another password":** the password in D-O's `bbr_password.txt` differs from the remote's. Enter D-O's password when the remote asks, or make them the same.
- **The head doesn't move with the remote:** put Head/Move on a button (step 8), and hold that button.
- More in the [FAQ](faq.md).
