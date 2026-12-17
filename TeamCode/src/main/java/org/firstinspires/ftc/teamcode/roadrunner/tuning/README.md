# How to tune Road Runner

Do the steps **in order**, each one uses numbers from the one before. Plan on a few hours the first time.
Until this is done the auton shoots but doesn't drive (every gain is 0).

This is only for driving. It does not touch the flywheel PID.

## Before you start
- Full battery, and the robot at its real match weight
- Field tiles with as much open space as you can get (some steps need 6+ ft)
- Someone on the Driver Hub ready to hit **STOP**. The ramp tests keep speeding up until you stop them
- Laptop on the Control Hub wifi
    - Dashboard: http://192.168.43.1:8080/dash
    - Ramp test graphs: links are in each step
- All the opmodes are in the `roadrunner` group, under TeleOp on the Driver Hub
- Keep the robot still when you press INIT, the pinpoint is calibrating

**Dashboard changes are temporary.** They're gone when the robot restarts. Always copy the final number into the code.

## Where the numbers go

| Number | File | From step | Our value |
|---|---|---|---|
| motor directions | `MecanumDrive.java` | 1 | |
| pod directions | `PinpointLocalizer.java` | 2 | |
| `inPerTick` | `MecanumDrive.java` | 3 | |
| `kS`, `kV` | `MecanumDrive.java` | 4, 7 | |
| `lateralInPerTick` | `MecanumDrive.java` | 5 | |
| `trackWidthTicks` | `MecanumDrive.java` | 6 | |
| `parYTicks`, `perpXTicks` | `PinpointLocalizer.java` | 6 | |
| `kA` | `MecanumDrive.java` | 7 | |
| `axialGain`, `lateralGain`, `headingGain` | `MecanumDrive.java` | 8 | |

Rebuild and download to the robot after each step that changes the code.

## 1. MecanumMotorDirectionDebugger
**Put the robot on blocks, wheels off the ground.** Hold each button:

| Button | Wheel that should spin |
|---|---|
| X | front left |
| Y | front right |
| B | back right |
| A | back left |

- **Wrong wheel spins:** the motor name is wrong in the robot config (`fl`, `fr`, `bl`, `br`). If you rename motors, check teleop still drives right
- **Right wheel, spins backward:** flip its `setDirection` in `MecanumDrive.java`

Don't skip this one. Our teleop and Road Runner don't agree on how the robot turns, so something here is probably off.

## 2. DeadWheelDirectionDebugger
Push the robot by hand.
- Forward: the **parallel** number goes up
- Left: the **perpendicular** number goes up

If one goes down, change it to `REVERSED` in `PinpointLocalizer.java`. If the wrong one moves, the pods are swapped: forward pod goes in the X port, sideways pod goes in Y.

## 3. ForwardPushTest
1. Line the robot up with a tile seam and press start
2. Slowly push it straight forward, 4 ft or more. Don't let the pods skip
3. Read `ticks traveled` **before** you press stop, then tape-measure how far it went

`inPerTick = inches / ticks`

It should come out close to one of these:

| goBILDA pod | inPerTick |
|---|---|
| 4-bar | about 0.00198 (what the code has now) |
| swingarm | about 0.00297 |

## 4. ForwardRampLogger
The robot drives forward and keeps getting faster. **Stop it before it hits anything.** It shows nothing on the Driver Hub, that's normal.

1. Open http://192.168.43.1:8080/tuning/forward-ramp.html and click **Latest**
2. Drag a box over points that are way off the line and press `e` to remove them (`i` puts them back)
3. Copy `kS` and `kV`

## 5. LateralRampLogger
Same thing but it goes **left**, so leave room on that side.

**Needs step 4 done first.** The graph stays empty until it has `kS` and `kV`.

1. Open http://192.168.43.1:8080/tuning/lateral-ramp.html
2. Type in `in per tick` (0.0019827), plus `kV` and `kS` from step 4
3. Click **Latest**, then **update**
4. Remove bad points like in step 4. The slope is `lateralInPerTick`

A flat part at the start of the graph is normal. A warning about negative velocity means it went right instead of left, so check steps 1 and 2.

If it doesn't go left, go back to step 1.

## 6. AngularRampLogger
The robot spins in place, faster and faster. Keep people and wires clear.

1. Open http://192.168.43.1:8080/tuning/dead-wheel-angular-ramp.html and click **Latest**
2. Type in `kS` and `kV` from step 4 and click **update**
3. Remove the bad points like in step 4
4. Copy `trackWidthTicks`, then **scroll down** for the pod positions (`parYTicks`, `perpXTicks`)

Sanity check: `parYTicks * inPerTick` is how many inches left of center the forward pod is (negative = right). `perpXTicks * inPerTick` is how far forward of center the sideways pod is (negative = behind). Compare both with a tape measure.

## 7. ManualFeedforwardTuner
Drives 64 in forward and back on repeat, so clear about 7 ft.

1. In Dashboard, graph `vref` (speed we want) and `v0` (speed we got)
2. Nudge `kV` until the flat tops match, and `kS` if it's off at low speed
3. Set `kA` to 0.0000001 and multiply by 10 until it changes the graph, then adjust until the ramps match

It will drift, that's fine here. Press **Y** to take over and drive it back, then **B** to keep tuning.

## 8. ManualFeedbackTuner
Same back and forth, but now it corrects itself. It won't run until the pod positions from step 6 are in.

1. Start `axialGain` (forward/back) at 1 and raise it slowly
2. Give the robot a light push, it should come back. If it shakes, lower the gain
3. Do the same for `lateralGain` (side to side), then `headingGain` (turning)

One at a time. Leave the three `VelGain` numbers at 0.

## 9. Check it
- **LocalizationTest:** drive around by hand. Forward = x up, left = y up, turning left = heading up. Push it back to where it started and it should read close to 0, 0, 0
- **SplineTest:** drives an S curve that ends 60 in to the left of the start. Needs about 4 ft in front and 7 ft to the left

If both look good, tune the auton.

## 10. Tune the blue auton
Numbers are at the top of `auton/experimental/ExperimentalAutonBlue.java`.

1. **Aim:** put the robot at the start spot and press INIT. `Aim error` should be close to 0. `NO TAG` means check the blue pipeline (1) on the Limelight
2. **Shot:** use teleop to check the ball can even reach the cell from the back wall. If it can't, the start or shooting spot has to change
3. **`FEED_SECONDS`:** the servo time for one ball. Two balls come out = lower it, none = raise it
4. **`START`:** measure from the field center to the robot's center. The code assumes an 18 in robot
5. **`PARK`:** run the whole thing and check part of the robot is over the blue loading zone tape

## If something is wrong

| Problem | Check |
|---|---|
| Auton doesn't drive at all | `kS` and `kV` are still 0 in the code (step 4) |
| Goes too far or too short every time | `inPerTick` (step 3) |
| Position is stuck at 0 | LocalizationTest shows `pinpoint status`, it should be `READY`. Check the cable and the config name `pinpoint` |
| x/y change when it only turns | pod positions (step 6) |
| Turns the wrong way or drives sideways | motor directions (step 1) |
| Shakes or wiggles on the path | a step 8 gain is too high |
| Was good, now it's off | weight, wheels or pods changed, so redo it from step 3 |

Official docs: https://rr.brott.dev/docs/v1-0/tuning/
