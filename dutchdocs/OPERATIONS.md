# Robot Operations

Physical bring-up, Pedro calibration with AutoTune and diagnosis for
this robot. Host tests prove the code agrees with itself and with the Ivy and
Pedro artifacts; none of it proves the robot drives. The **physical validation
checklist** at the end lists what still has to be checked on hardware.

## Bring-up checklist

Run this after a fresh clone, a hardware rebuild, or a framework change. Do the
steps in order, **robot on blocks until step 4.**

`pedro/Constants.java` carries measured Pinpoint offsets and directions, the
existing motor names and directions, and the **sensorbot's** Foresight tuning
(`FORESIGHT_TUNED = true`). On a new chassis, re-run the Foresight Tuner before
any path; with `FORESIGHT_TUNED = false`, manual driving works and every path,
hold and turn command refuses to start.

## 1. Configuration names

Driver Station config names: `frontLeftMotor`, `frontRightMotor`,
`backLeftMotor`, `backRightMotor`, Pinpoint `pinpoint`. A wrong name fails at
init (Preflight lists what's missing); a *swapped* name shows up in step 2.

## 2. Motor directions (on blocks)

Use AutoTune's **Mecanum Tuner** (below). Positive power must
turn each wheel robot-forward. Fix directions in `pedro/Constants.java`
(`drivetrainConfig`), not by re-wiring.

## 3. Pinpoint axes and heading (on blocks, then by hand)

- Power the robot on with it still: the Pinpoint calibrates its IMU at power-up
  and is not recalibrated at INIT.
- Init **Drive Only RED** with no auto before it: Health must reach
  `Localizer: ok, POSE ASSUMED AT PARK` (it shows `waiting for start pose …`
  or `waiting for Pinpoint READY (status …)` meanwhile, five-second limit)
  and the pose must read the park pose (16, 106, 90°).
- Push the robot by hand and watch the Panels field: forward is +x, left is
  +y, counter-clockwise rotation increases heading. AutoTune → **Tests →
  Localization / Pose** shows the same.
- If signs or distances are wrong, run AutoTune's **Pinpoint Tuner** and copy
  its output into `localizerConfig`.

## 4. Teleop signs and field-centric (on carpet, slow)

In **Drive Only RED** at low stick: forward/back, strafe left/right, turn
direction. Toggle field-centric (Create+Circle), rotate the robot, confirm
translation stays field-true; square the robot up facing away from the
driver, reset heading (Triangle) and confirm stick forward is +x.

**Pose handoff drill.** Teleop starts where this alliance's auto ended, or
assumes the park pose (16, 106, 90°) and says so.
1. Run Just Path RED to the end, then init Drive Only RED within a minute.
   Health shows `Localizer: ok` (no ASSUMED AT PARK), `poseSource` is AUTO and
   the pose matches where the robot parked. Stick forward drives away from the
   driver.
2. Stop and init Drive Only RED again: the handoff is used once, so Health
   shows `POSE ASSUMED AT PARK` and the events show
   `TELEOP POSE: assumed park (no healthy auto pose saved)`.
3. Run Just Path RED, then init Drive Only BLUE: falls back (`auto was RED`).
4. In Drive Only BLUE, square the robot up facing away from the blue wall and
   press Triangle: stick forward drives away from the driver (−x).

## 5. AutoTune (clear carpet, full battery)

With the robot connected, open **http://192.168.43.1:10158**. Procedures
(registered in `pedro/Tuning.java`):

1. **Mecanum Tuner** — motor names and directions → `drivetrainConfig`.
2. **Pinpoint Tuner** — pod type, directions, offsets → `localizerConfig`.
3. **Foresight Tuner** — max velocities, natural deceleration, braking and
   heading coefficients, translational/coast/brake gains. Needs room to drive
   forward and left. Paste the **Java** tab into `foresightConfig`, then set
   `FORESIGHT_TUNED = true`.
4. **Tests** — Hold, Line, Curve and Interpolation tests against the tuned
   follower. Line before Curve.

Only values pasted into `pedro/Constants.java` persist. Record the date and
chassis in a comment next to pasted values. Foresight and Tests drive through
`VoltageCompensatedMecanum`, which scales every follower power by
`NOMINAL_VOLTS` / battery volts, so the tuning holds on any battery; keep
`NOMINAL_VOLTS` at 12.0 when tuning and don't change it afterwards.

## 6. First framework path (capped speed)

Re-enable `opmodes/skeletons/LocalizationTestTeleOp.kt` (and add
`@Configurable` back to the class to tune its targets in Panels). From a clear origin:
Dpad up follows 24" forward, Cross returns; speed is capped at 30% of max velocity
(`pathSpeedFraction`). Press the button again or move a stick to cancel.
Pressing a button within 0.25 in of its target does nothing; with
`turnToTargetHeading` the robot turns to the target heading instead.
Endpoint drift with low `follow/translationalErrorIn` is localization; high
error is following or battery.

## 7. Fault drills (on blocks)

- **Localizer watchdog:** with a path running, unplug an odometry pod. Health
  must show `Localizer: FAULT`, the log must carry `LOCALIZER FAULT`, the path
  must stop, and sticks must drive robot-centric (`driveMode`
  `ROBOT_CENTRIC_FALLBACK`) with forward, strafe, turn, precision and release
  all correct. Paths and field-centric stay unavailable until a new run. In
  autonomous the pod fault is only logged (`LOCALIZER FAULT (pose still
  live)`) and the routine keeps driving; only a non-finite or frozen pose
  cancels it and leaves the robot parked. An exception
  from the I²C read itself is a `SUBSYSTEM FAULT` on the drive: the motors
  get zero power each tick the read fails, and the path resumes when it
  works again.
- **Command fault:** in a throwaway teleop, bind a button to a `logged()`
  command on the intake whose `setExecute` throws. Health shows `command
  faults`, only the intake stops, driving carries on, and the log carries
  `COMMAND FAULT: <name>: …`.
  Repeat with a command whose `setExecute` calls `TODO()`: the op-mode must
  end with every motor stopped, the Driver Station must show
  `NotImplementedError`, and the log must end with `LOOP CRASHED` and `stop`.

## 8. Vision diagnostics (stationary, no motors)

The Diagnostics OpMode **Vision Test** opens the Limelight and commands no
motors. It shows every tag in view (`id: tx … ty …`) and the goal `GoalAim`
picks for each alliance (see [Development](DEVELOPMENT.md#vision)).

### Hardware and configuration

**Limelight 3A** → USB-C to the Control Hub **USB 3.0** port (Limelight's
instruction). Driver Station → Configure Robot → Scan → the new **Ethernet
Device** → rename `limelight`. Save and activate the configuration.

**Mount (competition robot CAD, 2026-11-20)**, in `RobotConfig.Turret`:

| What | Value |
|---|---|
| Turret rotation axis | 26 mm forward of the robot's centre, on the centreline |
| Limelight lens | 120 mm forward of the turret axis (along the turret's front), no sideways offset |
| Lens height | 92.614 + 246.2 = 338.8 mm (13.34 in) above the tiles |
| Tilt | back face 50° from horizontal, so the line of sight is **40° up** |

At 40° the camera sees the raised CELL's tags from about 2 ft to 8–9 ft
(up to ~10 ft at the frame edge). Tape-measure all four on the built robot
and correct the constants if they differ.

**Shooter and turret devices** (Driver Station configuration names, in
`RobotConfig`): flywheel motor `shooter_motor`, hood servo `hoodServo`
(rename the configuration's old `servo`), turret servos `turretLeft` and
`turretRight` (continuous rotation).

### Limelight pipeline (web interface)

Configure over a laptop USB connection at `http://limelight.local:5801`
(Limelight 3A quick-start). Use **pipeline 0**:

| Tab | Setting | Value |
|---|---|---|
| Input | Pipeline Type | AprilTags |
| Input | Exposure / Black Level / Sensor Gain | Start low exposure (motion blur), black level 0, gain 15; tune while holding a tag |
| Standard | Family | AprilTag Classic 36h11 |
| Standard | Marker Size | **82.55 mm** (3.25 in black square, manual §9.9) |
| Standard | ID Filter | `30,31,…,45` |
| Advanced | Full 3D | **On** (tag positions find the CELL's middle; without it the turret aims at the plain average of the visible tags) |
| Advanced | Camera pose in robot space / field map | Leave unset; the teleop tag fix uses its own mount numbers in `RobotConfig.Turret` |

Download the pipeline file from the web interface after tuning and commit it.

### Checks on a real field

1. **`ty` sign.** Hold a tag and raise it: its `ty` must grow. The
   "higher CELL wins" rule depends on it; if it shrinks, flip the comparison
   in `GoalAim.goal`.
2. **Lowered tags.** With a HIVE tipped, look at the lowered CELL from around
   the field. If its tags ever appear, check that the goal line still names the
   raised CELL whenever both are in view.
3. **CELL middle.** With Full 3D on, Vision Test's goal line says `centred`
   and a range. Cover tags at one end of the row with a hand: the goal's tx
   should barely move (well under a degree). If it never says `centred`,
   check Full 3D and the 82.55 mm marker size. The goal line also shows the
   distance from the turret axis and the tag row's height: tape-measure the
   distance from two spots, and the height should match the CELL's measured
   tag height (about 51–58 in). A height that drifts with distance means the
   tilt or lens height in `RobotConfig.Turret` is off.
4. **Pivot aim.** From several spots, turn the robot to
   `GoalAim.pivotBearingRad`: the raised CELL's tags should be in view each time.

## 9. Turret tracking (Turret Tuning, then Turret Test)

Tune the camera loop on the bench first with **Turret Tuning**: only the
Limelight and turret servos, no drivetrain, so it also works at home with a
printed tag (36h11, any ID 30–45, 3.25 in black square). Cross tracks, Square
stops, dpad turns it by hand while stopped. Each term of the output is logged
(`Turret/pTerm`, `iTerm`, `dTerm`, `kSTerm`, with `Turret/goalTxDeg` and
`Turret/power`) for MaxScope's Signals tab. Then check the turn feedforward
with **Turret Test**.

The Diagnostics OpMode **Turret Test** drives normally and runs the turret.
Nothing stops it at its travel limits yet (the encoder isn't used for that):
keep a hand near the robot and don't spin it more than the turret can follow.
Gains are in `TurretConfig` (Panels); copy tuned values into the code.

1. Servos in continuous-rotation mode (goBILDA Servo Programmer). Hold
   **dpad left**: the turret must turn counterclockwise seen from above. If
   not, add the servo's name to `REVERSED` in `TurretSubsystem`.
2. **Speed:** hold dpad with `manual` power raised to 1.0 in code, time a
   known swing, and set `maxTurretDegPerS`.
3. **Breakaway:** raise `kS` until a small `tx` error just starts the turret
   moving.
4. **Lock-on:** press **Cross** facing the HIVE from about 2 m. Raise `kP`
   until it snaps on, back off at the first overshoot; add `kD` if it rings, and a little `kI` only if it settles a steady degree or two off.
   **Square** stops tracking.
5. **Turning:** rotate the robot slowly, then faster, while tracking. If `tx`
   lags the turn's direction, lower `maxTurretDegPerS`; if it leads, raise it.

### Turret encoder (REV Through Bore)

The Through Bore plugs into a motor port's encoder input. In
`RobotConfig.Turret` set `ENCODER` to that port's motor name (null until it
is fitted: camera-only tracking, no travel limits, and the tag fix answers
"no turret angle"), `ENCODER_REVS_PER_TURRET_REV` to the encoder's gearing
(8192 counts per encoder turn) and `ENCODER_REVERSED` if `Turret/angleDeg`
falls while the turret turns counterclockwise. Nothing may set that port's
motor to `STOP_AND_RESET_ENCODER`.

**Zero.** The hub keeps counting between op-modes, so the angle carries from
auto into teleop by itself. Count 0 (where the turret faced when the robot
powered on) is the robot's front, so **power the robot on with the turret
facing forward** (its forward mark). To re-zero without a power cycle, line
the turret up forward and press **Triangle** in Turret Tuning (**dpad up** in
Turret Test); that lasts until the app restarts (a deploy too). If the count
jumps (a hub reset or brownout) the angle is lost: health says so, tracking
falls back to camera-only with no limits, and the tag fix stops, until you
zero it again.

**Travel.** `TRAVEL_DEG` (±180° until the team decides how the cables run;
null to spin forever) limits every command once there is an angle: power
toward a limit fades over the last `slowZoneDeg` and stops at it, and aiming
goes the long way round rather than past a limit.

**With an angle, tracking works on the turret's angle** (`Turret/aimMode`):
`CAMERA` sets a target from where the camera pointed when the frame was
taken, `HOLD` keeps that direction for `holdMs` after the goal drops out, then
`PIVOT` points at the HIVE pivot from odometry (Match teleop only), else
`NONE`. A PD (`angleKP`, `angleKD`) drives `Turret/angleDeg` to
`Turret/targetDeg` every loop.

Checks:
1. Turn the turret a quarter turn by hand: `Turret/angleDeg` reads about 90.
2. Stop the op-mode, turn the turret by hand, start another op-mode: the angle
   still matches where it points.
3. Turret Tuning, Cross: raise `angleKP` until it snaps onto the tag, add
   `angleKD` if it overshoots. Hide the tag: it holds for `holdMs`, then stops.
4. Manual toward a limit: the turret slows and stops at the limit.

### Tag pose fix at the robot (#113)

At a field with a real HIVE, a CELL raised:

1. Put the robot on a tape-measured spot that isn't the park pose, init
   Match with no auto before it (Health says POSE ASSUMED AT PARK) and start.
   With raised tags in view nothing fixes on its own, and Square shows
   `press Triangle first`.
2. Square the robot up facing away from the wall and press Triangle: within
   a second or so the automatic fix lands, the pose reads within ~2 in of the
   tape spot and Health says `x/y from tags`.
3. Drive, shove the robot sideways a few times, stop with raised tags in
   view, press Square: the pose comes back within ~2 in.
4. Square while driving or while the turret turns: `robot moving` /
   `turret moving`, no fix.
5. Tip the HIVE; Square where only the lowered or tipping CELL shows: no fix.

Then pull the logs: each fix is a `POSE FIX x=… y=… from=<cells>` event.

## 10. Shot Test (collecting shot data)

The Diagnostics OpMode **Shot Test** drives normally on gamepad1, tracks the
goal with the turret, and lets the operator (gamepad2) fire test shots. Start
with the HIVE in view so `distance` reads. Operator controls: **Triangle**
flywheel on/off; **dpad up/down** test RPM +/-100, **R1/L1** +/-10; **dpad
right/left** test hood +/-0.005; **Cross** feeds one ball (feed time
`ShotTestConfig.feedMs`) and logs `SHOT FIRED`; **Circle** logs `SHOT MADE`,
**Square** `SHOT MISSED`.

1. Pick 4-5 distances across the range you will shoot from.
2. At each, try several RPM / hood pairs. Wait for `atSpeed`, press Cross, then
   mark the result with Circle or Square. Mark every shot.
3. `make pull-logs`, then read the events: each `SHOT FIRED distance=<in>
   rpm=<target> actual=<rpm> hood=<pos> onTarget=<b> atSpeed=<b>` followed by
   `SHOT MADE` / `SHOT MISSED` gives a `(distance, rpm, hood, made)` row.
4. Per distance, take the made shots that were `atSpeed` and `onTarget`, and
   add the best `ShotPoint(distance, rpm, hood)` to `ShotModel.table`.

## Logging

Logging is automatic; see [dutchdocs/LOGGING.md](LOGGING.md) for WPILOG channels,
settings and power samples, MaxScope, pulling logs, diagnosis and recorder
validation (including the hardware recording checklist).

## Physical validation checklist

Everything below is unverified on hardware after the Ivy / Pedro 3 migration.
Record results in `PROGRESS.md`.

**Install and reload**
- [ ] Full APK install succeeds; Driver Station shows Drive Only RED, Drive
      Only BLUE, Vision Test, Turret Test, Turret Tuning, Shot Test, Match RED, Match BLUE, Just Path RED (no Pedro Tuning op-mode).
- [ ] AutoTune page loads at `http://192.168.43.1:10158` and lists Mecanum
      Tuner, Pinpoint Tuner, Foresight Tuner and Tests (Sloth 0.2.4 runtime).
- [ ] Panels loads at `:8001`; a `DriveConfig` edit applies live and goes back
      to the code's value when the op-mode restarts.
- [ ] `make hot` after a small TeamCode edit: change takes effect, Panels still
      edits the reloaded values, AutoTune still lists procedures.
- [ ] Run Drive Only RED, stop, run it again three times, then an autonomous and a
      teleop back to back: no stale command runs at start, no crash.

**AutoTune and Pedro**
- [ ] Mecanum Tuner confirms the four motor directions.
- [ ] Pinpoint Tuner offsets/directions match `localizerConfig`
      (xPodOffset 2.8346 in, yPodOffset 0, X REVERSED, Y FORWARD).
- [ ] Foresight Tuner completes; output pasted; `FORESIGHT_TUNED = true`.
      No path, hold or turn is run on the robot before this.
- [ ] Tests → Hold resists pushing; Line and Curve repeat without drift.
- [ ] A `Paths.line(a, b).linear(a, b)` path (Example Auto's
      return leg) starts at a's heading and ends at b's, on RED and BLUE.

**Driving and turning**
- [ ] Stick signs, precision trigger, squared input curve, diagonal speed.
- [ ] Field-centric stays field-true through a full rotation; Triangle resets heading.
- [ ] Brake mode on stick release matches `DriveConfig.brakeOnTeleop`.
- [ ] `turnToCommand(90°)` reaches heading within 2°; a blocked turn times out
      and the routine goes on to its next step.
- [ ] `holdCommand` settles within 1 in / 2°.

**Cancellation and takeover**
- [ ] Localization Test: moving a stick mid-path stops the path immediately
      and hands control to the sticks; pressing the target button again cancels.
      Pressing a button while already at that target does nothing (`last
      press: … already at …`, no `COMMAND FAULT`); with `turnToTargetHeading`
      and a different heading the robot only turns.
- [ ] A race timeout stops the drive and the routine continues.
- [ ] Stopping the op-mode mid-path stops all four motors at once.

**Faults**
- [ ] Localizer fault drill (step 7) in teleop and in autonomous.
- [ ] Command fault drill (step 7), including the `TODO()` variant: the op-mode
      ends with every motor stopped and the log ends `LOOP CRASHED`, `stop`.
- [ ] Unplugged Pinpoint at init: Health reports it; auto still runs and logs
      `AUTO: starting without a ready localizer`, unless the pose itself is lost.

**Vision** (checks on a real field, above)
- [ ] `ty` grows as a tag rises.
- [ ] Vision Test names the raised CELL whenever our tags are in view.
- [ ] The raised CELL's tags are in view when aimed at the pivot.
