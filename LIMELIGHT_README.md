# Limelight 3A, field-centric driving and auto-aim

Everything needed to install the Limelight on this robot, use it in a match, and adjust the auto-aim.

> **Status:** tested in simulation only. Test it on the real robot, on blocks first, before trusting it in a match.

**Contents**

1. [What it does](#1-what-it-does)
2. [Install the Limelight on the robot](#2-install-the-limelight-on-the-robot)
3. [Set up the Limelight pipeline](#3-set-up-the-limelight-pipeline)
4. [Add it to the robot configuration](#4-add-it-to-the-robot-configuration)
5. [Calibrate the wheels](#5-calibrate-the-wheels)
6. [Tell the code where the camera is](#6-tell-the-code-where-the-camera-is)
7. [Using it: controls and match checklist](#7-using-it-controls-and-match-checklist)
8. [Adjust the auto-aim](#8-adjust-the-auto-aim)
9. [Problems and fixes](#9-problems-and-fixes)
10. [How the code works](#10-how-the-code-works)

---

## 1. What it does

- **Field-centric driving.** Pushing the left stick up always drives away from the drivers, whichever way the
  robot points. The heading comes from the four drive motor encoders.
- **Auto-aim.** While the driver holds a button, the robot turns its launcher toward the opening of our HIVE's
  upward CELL. The driver can keep driving at the same time.
- **Drift correction.** Wheels slip, so the encoders slowly become wrong. Every time the Limelight sees HIVE tags,
  the position and heading are pulled back to the truth.

Without a Limelight connected, the robot still drives field-centric. It just can not aim or correct drift.

---

## 2. Install the Limelight on the robot

### Where to put it

- **Facing the same way as the launcher** (the side opposite the intake), so it sees the HIVE while aiming.
- **Tilted up about 30 to 35 degrees.** The tags are under the CELLS: about 50 in high on the CELL that is up and
  about 35 in on the one that is down.
- **Level from left to right, and not upside down or on its side.** The code can not correct a camera that leans
  sideways.
- **Clear view.** No wires, plates, wheels or pollen in front of the lens, at any moment of a launch.
- **Solid.** Mount it to the frame, not to something that moves or bends. If the angle changes by 1 degree, the
  position is wrong by about 2.5 in.

### Fixing it

Use at least two M3 or M4 screws into REV or goBILDA parts. The metal case is also the heatsink: it gets warm, and
that is normal. Do not wrap it.

### Wiring

- Connect the Limelight's USB-C port to the **blue USB 3.0 port of the Control Hub** with a **USB-C to USB-A** cable.
  The same cable gives it power, so nothing else needs to be connected.
- Do not use a C-to-C cable, and avoid the USB 2.0 port: static there can make the Control Hub lose Wi-Fi.
- Tie the cable down close to both ends so a hit can not pull it out.
- After power on, wait 15 to 20 seconds. The green light then blinks: slowly with no tag, fast when it sees one.

---

## 3. Set up the Limelight pipeline

Do this once, with the Limelight plugged into a **laptop** by USB.

1. Wait for the green light, then open `http://limelight.local:5801` in a browser. If it does not open, use the
   Limelight Hardware Manager to find it.
2. In Settings, enter the team number.
3. Choose **pipeline 0** and set:

| Setting | Value |
| --- | --- |
| Pipeline type | AprilTag / Fiducial |
| Family | 36h11 |
| Tag size | **82.55 mm** (3.25 in) |
| Full 3D (Advanced tab) | **ON.** Without it nothing works |
| ID filter | empty |
| Exposure | as low as possible while the tags are still found |
| Gain | raise it if the picture is too dark |
| Camera position on the robot | leave everything at 0. The code has its own numbers (section 6) |
| Field map | not needed |

4. Point it at a HIVE tag, or a printed one at 100% scale. A box must appear around the tag. If the web page does
   not show it, the robot will not see it either.
5. Unplug it from the laptop and plug it back into the Control Hub.

---

## 4. Add it to the robot configuration

On the Driver Station: **Configure Robot**, edit the active configuration, press **Scan**. The Limelight appears as
an **Ethernet Device**. Rename it to exactly `limelight` (all lower case), save, and activate the configuration.

---

## 5. Calibrate the wheels

The code needs to know how many encoder ticks make one inch and one turn. **Until this is done the robot stays
robot-centric and auto-aim is off.**

**First run `Motor Test`** with the robot on blocks. Each dpad button must roll its wheel toward the intake side
**and** make its number go up. If not, fix the cable or the direction in `Robot.java`.

**Then run `Drive Calibration`** on field tiles. For each row: press **A**, make the move slowly with the sticks,
press the button.

| Move | Button |
| --- | --- |
| Straight forward, intake first, exactly 48 in (2 tiles) | X |
| Straight to the right, exactly 48 in (2 tiles) | Y |
| 5 full turns to the left, on the spot | B |

The screen says `SAVED`, or explains why it did not save. Repeat this after changing wheels, gears or motors.

---

## 6. Tell the code where the camera is

Run **`Aim Tuning`**. Choose a value with gamepad 1 **dpad up / down**, change it with **dpad left / right**.

| Value | How to measure it |
| --- | --- |
| Camera height | Floor tiles to the middle of the lens, in inches |
| Camera forward of centre | From the middle of the robot to the lens. Toward the intake is +, toward the launcher is **-** |
| Camera left of centre | Seen from behind, with the intake at the front: left is +, right is - |
| Camera yaw | 180 = looks out of the launcher side, 0 = intake side, 90 = left |
| Camera pitch | Start with the angle of the mount, then set it exactly as below |

**Setting the pitch exactly.** This is the most important number.

1. Park the robot 4 to 5 ft from the HIVE, on the side of the field where the CELL that is **up** is.
2. Look at **Tag height** on the Driver Station.
3. Change **Camera pitch** until it reads about **49.8 in** for the CELL that is up, or **35.5 in** for the one that
   is down. (Both can be in view, and the number shown is only one of them.)
4. Move closer and further away. If the height changes with distance, the pitch is still a little wrong.

---

## 7. Using it: controls and match checklist

### Gamepad 1 (driver)

| Control | What it does |
| --- | --- |
| Left stick | Drive. Up = away from the drivers |
| Right stick left / right | Turn |
| **Left bumper (hold)** | **Auto-aim.** Rumbles once when on target |
| Back / Share | Reset the heading. First point the intake straight away from you |
| Left stick button | Switch field-centric / robot-centric |
| Dpad up | Our HIVE tipped and the camera missed it: aim at the other CELL |
| Dpad left / right | Flywheel speed -20 / +20 |
| A / B | Pusher down / up |

Auto-aim only turns the robot. **It does not shoot.** Gamepad 2 still launches with the right trigger. Moving the
right stick takes the turning back at any time.

### Before a match

1. Turn the robot on and wait for the Limelight's green light.
2. Place the robot with the **intake against our own wall**, then press INIT.
3. **Check ALLIANCE on the screen.** Change it during INIT: **X = blue, B = red**. It remembers the last one used.
4. Check that no `WARNING` is shown and that `Limelight` shows no problem.

### During the match

- Auto-aim works after the Limelight has seen the HIVE **once**. Before that the screen says `NOT READY`.
- The tags only face the half of the field in front of the CELL that is up. After a TIP they face the other half.
  Drive there, or press dpad up if the robot aims at the wrong CELL.
- If "up" on the stick is no longer away from you, point the intake away from you and press Back / Share.

---

## 8. Adjust the auto-aim

### Where

**On the robot (recommended): `Aim Tuning`.** It is the full TeleOp plus a menu, so you can aim and shoot while
changing numbers.

| Gamepad 1 | |
| --- | --- |
| Dpad up / down | Choose a value (`>>` marks it) |
| Dpad left / right | Change it |
| Right bumper (hold) | Steps 10 times bigger |
| Right stick button | Back to the default in the code |

On gamepad 2, dpad left / right changes the flywheel speed. Every change works immediately and is saved on the
Control Hub, so `BIOBUZZ TeleOp` uses it too.

**In the code:** the defaults are in
[`Tuning.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Tuning.java).

> **A value saved on the robot (marked `*`) wins over the code.** If you edit `Tuning.java` and nothing changes, select
> that value in `Aim Tuning` and press the right stick button. When you are happy with the numbers, copy them into
> `Tuning.java` too, so they are safe in git.

### The aiming values

| Value | Default | What it does |
| --- | --- | --- |
| Aim offset | 0 deg | Aims further left (+) or right (-) |
| Aim kP | 0.020 | How hard it turns for each degree left to go |
| Aim kD | 0.0020 | Brakes, so it does not swing past |
| Aim min power | 0.08 | Smallest power that really turns the robot |
| Aim max power | 0.50 | Fastest it may turn |
| Aim tolerance | 1.5 deg | How close counts as on target |
| Flywheel +ticks/s per inch | 0 (off) | Faster flywheel from further away, only while aiming |
| Flywheel ref distance | 48 in | Distance where the flywheel speed is not changed |

### In what order

Change one value at a time, with a charged battery, on real tiles.

1. **Min power.** Start 10 degrees off target and hold left bumper. Raise it until the robot always finishes the turn.
2. **kP.** Raise it until the turn is quick and the robot starts to swing past the target.
3. **kD.** Raise it until the swinging stops.
4. **Tolerance.** Make it smaller only if shots need it. Too small and the robot never settles.
5. **Offset.** Shoot 5 or more from one place. If they all miss to the same side, correct it here.
6. **Flywheel by distance.**
   - Park at a normal shooting distance. Set **ref distance** to the `in away` shown on the `Aim` line.
   - Find the flywheel speed that scores from there with gamepad 2 dpad left / right.
   - Go further away and find the speed that scores there.
   - Set **per inch** to (second speed - first speed) / (second distance - first distance).

   The base flywheel speed goes back to 1160 at every start. If yours is different, change
   `DEFAULT_TARGET_VELOCITY` in `Robot.java`. The autonomous uses that number too.

### What you see, what to change

| What you see | Change |
| --- | --- |
| Stops before the target | Min power up |
| Shakes around the target | Min power or kP down, or tolerance up |
| Swings past, then comes back | kD up, or kP down |
| Turns too slowly | kP up, or max power up |
| `ON TARGET`, always misses to the same side | Offset |
| Misses to one side near, the other side far | Check camera yaw and position (section 6), not offset |
| Too short from far, too long from near | Flywheel per inch up |

### Tag gains (rarely needed)

`Tag position gain` (0.15) and `Tag heading gain` (0.05) say how strongly each camera picture corrects the encoders.
Higher corrects faster but shakes more. Set both to 0 to see how good the encoders are alone.

---

## 9. Problems and fixes

What the `Limelight` line on the Driver Station means:

| Message | What to do |
| --- | --- |
| `NOT IN CONFIG` | Section 4. The name must be exactly `limelight` |
| `NOT CONNECTED` | Wait 20 s after power on. Then check the cable and the blue USB port |
| `WRONG PIPELINE` | Press INIT again after the Limelight has started |
| `turn on FULL 3D` | Section 3 |
| `no tags in view` | Normal when not facing the HIVE. Otherwise check exposure and the lens |
| `tag height wrong` | The HIVE is moving right now, or camera height / pitch is wrong (section 6) |
| `tags do not fit together` | Camera pitch or height is wrong (section 6) |
| `tag distance not believable` | Tag size must be 82.55 mm. Then check pitch |
| `tag too far / too low` | Drive closer |
| `turning too fast` | Normal during fast turns |
| `position jump ignored` / `heading jump ignored` | Stand still, facing the HIVE, for a second. It then corrects itself |
| `HIVE tipped? checking` | Normal for a moment after a TIP |

Other problems:

| Problem | What to do |
| --- | --- |
| Always robot-centric, `run Drive Calibration` | Section 5 |
| "Up" points the wrong way from the start | Wrong alliance, or the intake was not facing our wall. Use Back / Share |
| "Up" slowly turns away while driving | Repeat the 5 turns in Drive Calibration |
| Launcher points exactly away from the HIVE | The launcher is not opposite the intake: `LAUNCHER_YAW` in `AutoAim.java` |
| Aims at the wrong CELL | Dpad up |
| Position always wrong by the same amount | Measure your HIVE and compare with `HiveField.java` |

---

## 10. How the code works

| File | Job |
| --- | --- |
| `Tuning.java` | Every number you can adjust, and saving them |
| `AimTuning.java` | The tuning menu |
| `DriveCalibration.java` | Measures the encoder numbers |
| `AutoAim.java` | Turns the launcher toward the CELL |
| `Localizer.java` | Position and heading from the encoders, corrected by tags |
| `HiveField.java` | Where the tags and CELL openings are on the field |
| `TagCamera.java` | Reads the Limelight |
| `Navigator.java` | Connects all of it, and the field-centric maths |

**Why not the Limelight's own `botpose`?** It needs tags that never move. This season they are on the HIVES, which tip.
So the code uses the tag's ID (which CELL) and its measured height (up or down) to find out which way the HIVE is
tipped. Only then does it know where the tag is, and from that where the robot is.

**Coordinates:** inches from the middle of the field. +X is toward the audience, +Y is from the red wall toward the blue
wall.

HIVE position and tilt are read from figures in the Competition Manual, so a real field may differ a little.
`BIOBUZZ Auto` does not use any of this yet: it still drives by time.

**Links:** [Limelight 3A setup](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a) ·
[Competition Manual](https://ftc-resources.firstinspires.org/ftc/game/manual)
