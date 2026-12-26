# Robot Operations

Physical bring-up, Pedro calibration with AutoTune and diagnosis for
this robot. Host tests prove the code agrees with itself and with the Ivy and
Pedro artifacts; none of it proves the robot drives. The **physical validation
checklist** at the end lists what still has to be checked on hardware.

## Bring-up checklist

Run this after a fresh clone, a hardware rebuild, or a framework change. Do the
steps in order, **robot on blocks until step 4.**

`pedro/Constants.java` carries measured Pinpoint offsets and directions, the
existing motor names and directions, and the **sensorbot's** Foresight tuning.
On a new chassis, re-run the Foresight Tuner before any path: nothing in the
code stops a path from running on another chassis's tuning.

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
- Init **Drive Only** with no auto before it: Health must reach
  `Localizer: ok, POSE ASSUMED AT PARK` (it shows `waiting for start pose …`
  or `waiting for Pinpoint READY (status …)` meanwhile, five-second limit)
  and the pose must read the park pose (16, 106, 90°).
- Push the robot by hand and watch the Panels field: forward is +x, left is
  +y, counter-clockwise rotation increases heading. AutoTune → **Tests →
  Localization / Pose** shows the same.
- If signs or distances are wrong, run AutoTune's **Pinpoint Tuner** and copy
  its output into `localizerConfig`.

## 4. Teleop signs and field-centric (on carpet, slow)

In **Drive Only** at low stick (it starts robot-centric): forward/back,
strafe left/right, turn direction. Toggle field-centric on (Circle), rotate the robot, confirm
translation stays field-true; square the robot up facing away from the
driver, reset heading (Triangle) and confirm stick forward is +x.

**Pose handoff drill.** Teleop starts where this alliance's auto ended, or
assumes the park pose (16, 106, 90°) and says so.
1. Run Red Auto No Flower to the end, then init Red Teleop within a minute.
   Health shows `Localizer: ok` (no ASSUMED AT PARK), `poseSource` is AUTO and
   the pose matches where the robot parked. Stick forward drives away from the
   driver.
2. Stop and init Red Teleop again: the handoff is used once, so Health
   shows `POSE ASSUMED AT PARK` and the events show
   `TELEOP POSE: assumed park (no healthy auto pose saved)`.
3. Run Red Auto No Flower, then init Blue Teleop: falls back (`auto was RED`).
4. Stop Red Auto No Flower while it drives, then init Red Teleop: falls back, and the
   auto's log has `NO POSE HANDOFF: auto stopped at <n> in/s, …`. Square up and
   press Triangle.

## 5. AutoTune (clear carpet, full battery)

With the robot connected, open **http://192.168.43.1:10158**. Procedures
(registered in `pedro/Tuning.java`):

1. **Mecanum Tuner** — motor names and directions → `drivetrainConfig`.
2. **Pinpoint Tuner** — pod type, directions, offsets → `localizerConfig`.
3. **Foresight Tuner** — max velocities, natural deceleration, braking and
   heading coefficients, translational/coast/brake gains. Needs room to drive
   forward and left. Paste the **Java** tab into `foresightConfig`.
4. **Tests** — Hold, Line, Curve and Interpolation tests against the tuned
   follower. Line before Curve.

Only values pasted into `pedro/Constants.java` persist. Record the date and
chassis in a comment next to pasted values. Foresight and Tests drive through
`VoltageCompensatedMecanum`, which scales every follower power by
`NOMINAL_VOLTS` / battery volts, so the tuning holds on any battery; keep
`NOMINAL_VOLTS` at 12.0 when tuning and don't change it afterwards.

## 6. Red Auto No Flower

After AutoTune's Tests (Hold, Line, Curve) look right, run **Red Auto No
Flower** on a field: place the robot at its start pose (48, 9, facing the
audience-left wall, 180°) with four preloads before INIT, and keep a hand on
stop. It shoots the preload, sweeps the GARDEN (intake on), swings out and
back in facing the wall with a slow push into it, then returns to the start
spot and looks for our CELL's tags for up to `tipCheckMs`. In view, the HIVE
hasn't tipped (`HIVE TIP: not tipped`) and it shoots the GARDEN balls there;
none in view, it has tipped and it keeps them. Either way it crosses, pushes
up the RED wall, backs out and drives to the far-side shoot pose, shoots there
only if the HIVE had tipped, then parks at (11.1, 121.6, 0°).

Each shot settles at its pose and fires a `Burst`, the same command as
teleop's Cross, so the log shows the same `BURST <n> …` events. It waits for
the camera's goal, and after `spinUpTimeoutMs` it fires anyway (`forced`), unless
the turret is far off its aim: still so 2 s later, it ends unfed
(`BURST <n> not fed`). The preload first waits `preloadSettleMs` for the
flywheel and turret, and feeds `preloadFeedCutMs` shorter. Each line says how
long the shot waited and for what (`ai/LOGGING.md`, Shots).
Endpoint drift with low `follow/translationalErrorIn` is localization; high
error is following or battery.

**Blue Auto No Flower** is the same routine turned 180° about the field centre: start
at (93.5, 132.5, 0°). Every Blue auto starts at its Red start turned the same
way. The Blue 3Tips are named for where they start: Far Blue 3Tip is
Audience Red 3Tip (No Flower's start and opening) turned onto the far wall, Audience Blue 3Tip is Far Red 3Tip
turned onto the audience wall.

**Red Solo Maxxing** starts and opens as Red Auto No Flower, then collects at both
FLOWERS on the red half and shoots after each. After every burst it works out which of
our CELLs is up, whoever tipped it, and takes the next balls there. The log says why it
goes where: `HIVE TIP: far CELL up, red FLOWER to the far side`, or `not sure, …` when the
camera hasn't settled it since the last burst, so it tries where it last saw one up. On
arrival it's `our way, shooting …`, or `… CELL not up, … not shot here` and it goes to the
other side. A burst that ends unfed skips the pickup and tries again. After 4 tries with one
load it logs `gave up on …` and parks with it.
Nothing is skipped for time: a full run can take longer than 30 s, and the Driver Station's
auto timer must be on to stop it there. Stopped while driving fast it hands teleop no pose.
First run: watch the FLOWER pickups and the long crossings, keep a hand on stop.

**Red Solo 3 Tip** (`Red Solo 3 Tip.pp`) starts at Red Auto No Flower's spot with four
preloads. Our partner doesn't shoot: its four go on the tiles against the far wall, in a line from
the RED corner like the GARDEN's. Preloads on the tiles must touch their own robot at the start
(manual 10.3.1), so the partner starts against them, then drives off. It has to be out of the lane
between the RED wall and the HIVE by about 6 s, clear of the far shot spot (46.8, 122.3) and FLOWER by
about 9 s and of its line by about 14 s, and leave both red-half FLOWERS alone.

Five volleys, by the log times of Dec 19 and 20: tip 1 at the audience CELL (preload on its 3 NECTAR), tip 2 at
the far one (GARDEN, then the far FLOWER, shot from the FLOWER), tip 3 at the audience one (partner's
line, then the red FLOWER). The last ball should leave at about 29.6 s, so use no start delay; the
visualizer, which brakes slower than the robot, says 32. A tip still counts for AUTO if it is over
before TELEOP starts (manual 10.5), so only the last ball has to beat the 30 s. Nothing checks the HIVE:
a CELL that doesn't tip gets the wrong volleys from there on. It doesn't park. On the first run, look at
whether each pickup gets all four balls (`Solo3TipConfig.intoMs`, `pushMs`), each volley empties the
robot (`feedMs`), and when the fifth `BURST` line comes. **Blue Solo 3 Tip** is it turned 180°: the partner's line is
along the audience wall from the BLUE corner.

## 7. Fault drills (on blocks)

- **Localizer watchdog:** in Drive Only, unplug an odometry pod. Health
  must show `Localizer: FAULT`, the log must carry `LOCALIZER FAULT`, and sticks must drive robot-centric (`driveMode`
  `ROBOT_CENTRIC_FALLBACK`) with forward, strafe, turn, precision and release
  all correct. In Red Teleop gamepad1 must also give one long buzz and the
  screen say `ODOMETRY LOST: DRIVING ROBOT-CENTRIC`. Paths and field-centric stay unavailable until a new run. In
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
| Turret rotation axis | 26 mm forward of the robot's centre, on the centreline (the logs to 2026-12-20 put it 11 to 26 mm ahead of the point the Pinpoint tracks, and centred) |
| Limelight lens | 120 mm forward of the turret axis (along the turret's front), no sideways offset |
| Lens height | 92.614 + 246.2 = 338.8 mm (13.34 in) above the tiles |
| Tilt | back face 50° from horizontal, so the line of sight is **40° up** |

At 40° the camera sees the raised CELL's tags from about 2 ft to 8–9 ft
(up to ~10 ft at the frame edge). Tape-measure all four on the built robot
and correct the constants if they differ.

**Shooter and turret devices** (Driver Station configuration names, in
`RobotConfig`): flywheel motor `shooterMotor`, hood servo `hoodServo`
(rename the configuration's old `servo`), turret servos `turretLeft` and
`turretRight` (Servo: positional), turret encoder `turretEncoder` (Analog
Input: the ELC Encoder V2's analog cable, on a Control Hub analog port).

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
| Advanced | Full 3D | **On** (tag positions find the CELL's opening; without it the turret aims at the plain average of the visible tags) |
| Advanced | Camera pose in robot space / field map | Leave unset; the distance math uses its own mount numbers in `RobotConfig.Turret` |

Download the pipeline file from the web interface after tuning and commit it.

### Checks on a real field

1. **`ty` sign.** Hold a tag and raise it: its `ty` must grow. The
   "higher CELL wins" rule depends on it; if it shrinks, flip the comparison
   in `GoalAim.goal`.
2. **Lowered tags.** With a HIVE tipped, look at the lowered CELL from around
   the field. Its tags do appear (logs, December 2026): check that the goal
   line names the raised CELL whenever both are in view.
3. **CELL middle.** With Full 3D on, Vision Test's goal line says `centred`
   and a range. Cover tags at one end of the row with a hand: the goal's tx
   should barely move (well under a degree). If it never says `centred`,
   check Full 3D and the 82.55 mm marker size. The goal line also shows the
   distance from the turret axis and the opening's height: tape-measure the
   distance from two spots, and the height should be the opening's centre,
   about 59.5 in. A height that drifts with distance means the
   tilt or lens height in `RobotConfig.Turret` is off.
4. **Odometry aim.** From several spots on each half, turn the turret to
   `GoalAim.odometryBearingRad`: that half's CELL, when raised, should be centred.

## 9. Turret (Turret Test)

The turret servos are goBILDA 5-turn servos in **positional** mode (goBILDA
Servo Programmer), geared 2.75:1; in the configuration they are **Servo**,
not Continuous Rotation Servo. The Diagnostics OpMode **Turret Test** drives
normally on gamepad1; the operator (gamepad2) runs the turret. Calibration is
in `TurretConfig` (Panels); copy the final values into the code. The Driver
Station shows the calibration numbers, or `error deg` and `lead deg` while
tracking; the rest is in the log (`Turret/`, `Limelight/`).

**Meshing the servos:** with both disengaged from the turret gear, start
**Servo Zeroer**: both go to position 0.5 and nothing else runs. Left / right
stick X moves the left / right servo alone (to see how far each turns), the dpad
moves both (up/down 0.01, right/left 0.001), and the screen shows the positions. Stop, power off, and mesh them
without turning them. Now (goBILDA 5-turn servos, 2026-12-19): meshed at 0.5
facing the robot's front, so `forwardPosition` is 0.5. They run at 500–2500 µs
(`RobotConfig.Turret.SERVO_PWM`, goBILDA's rated range), which reaches about
±347°. `TurretConfig.minDeg`/`maxDeg` (Panels) are −242° and +376°, 5° inside the hard stops (−247°, +381°) measured in Turret Limits on 2026-12-19; past about +347° the servos run out first. If you mesh them differently, change it
and deploy before running the turret again. Then do steps 0–2.

**After changing the turret servos** (goBILDA 5-turn ones went in on
2026-12-19, after 7-turn ones that took unprogrammable slow steps and lost
their position), redo all of it:

1. **Range:** `RobotConfig.Turret.SERVO_PWM` (the servos' rated pulse range)
   and `SERVO_POSITIONS` (narrow it for servos that break before their ends).
2. **Mesh** at 0.5 facing front with Servo Zeroer: `forwardPosition` 0.5. Done
   2026-12-19.
3. **`degPerPosition`:** 694 (where the turret settled across the Dec 19–20 logs). It,
   the limits and `maxTurretDegPerS` are measured with the encoder: a new
   encoder gear scales them all. **Turret Servo Test**, Cross (automatic, robot still, about
   1.5 min): its `TURRET SCALE` event gives the value it should be.
4. **Encoder direction:** turning left reads positive. Checked 2026-12-19.
5. **Fighting:** the same run's `TURRET AMPS both / left / right` events, held
   at the front: both ≈ left + right alone. Much more means re-mesh.
6. **Speed and delay:** its `TURRET STEP` events (10, 30, 90, 180° each way:
   start delay, peak speed, time to 90 %); have the log read for
   `maxTurretDegPerS` and `servoLagMs`: 241°/s and 150 ms (log 185750:
   257–271°/s peak, starting 85–105 ms late).
7. **Lead:** `leadMs` and `maxLeadDeg`, tracking a goal while the robot turns.
8. **Stick:** `manualDegPerS` (230) must not
   be faster than the turret really turns.
9. **Code constants from the old servos' timing** (`TurretSubsystem`
   companion): `COMMAND_HOLD_NS` (they started up to 0.23 s late),
   `FIRST_STOP_NS` (in place 0.35 s after Start), `ZERO_TIMEOUT_NS` (3 s:
   enough to reach the front from anywhere?), `MAX_READ_GAP_NS` (written for
   about 400°/s) and the read-glitch filter (twice `maxTurretDegPerS`).
   Check each against the Turret Servo Test log.
10. **Hard stops and limits:** Turret Limits, then `minDeg` / `maxDeg` 5°
    inside them (−242° / +376° now).

0. **Encoder:** hold **dpad left** through more than 129° of turret (one
   encoder turn): `encoder raw deg` must sweep 0–360 smoothly and wrap
   without a gap. A range that stops short means the ELC's analog
   span differs from `ENCODER_FULL_SCALE_VOLTS`.
1. **Forward:** turn the turret (stick or dpad) until it faces the robot's front and press **Touchpad**: that becomes 0° (`forwardPosition`). The encoder needs no zero. Fine-tune `forwardPosition` with **L1/R1**.
2. **Scale and direction:** press **dpad down** (90°): it must face 90° to the
   left (counterclockwise seen from above). Too far or short: scale
   `degPerPosition` (with the encoder: until `measured deg` reads 90); the wrong way: make it negative. `measured deg` must read
   about +90; if it reads −90, flip `encoderReversed`. Hold **dpad left/right**
   to check the limits (`TurretConfig.minDeg`/`maxDeg`); `measured deg` must
   follow all the way.
3. **Response:** the camera is read against the measured angle, so the
   servo model only matters without the encoder (unplug it to tune it: the
   servos start `servoLagMs` late, then turn at `maxTurretDegPerS`). Overshoots
   and swings back and forth: raise `servoLagMs` (by 20).
   Stable but slow to realign: lower it. Small jitter on target: raise
   `cameraDeadbandDeg` (it only applies while the goal is still).
4. **Tracking:** press **Cross** facing a tag (a real HIVE or a printed one:
   36h11, ID 38–45: Turret Test tracks BLUE only). `error deg` should settle under `onTargetDeg`. Then turn
   the robot slowly, then faster: the turret should stay on the goal.
   **Square** stops.
   **Lead:** turn steadily at 30–60°/s each way (under the `maxLeadDeg` cap) and
   watch `error deg`: goal still ahead of the turret (`error deg` has the sign
   of `lead deg`): raise `leadMs` by 20; turret ahead of the goal (opposite
   signs): lower it. Compare with `leadEnabled` off in Panels.

   **360° swing** (only where the reach spans over 360°; otherwise it
   stops at the ends. First check the cables have slack for a fast full turn from
   end to end): with no tag in view press **Cross**, then hold gamepad2's right
   stick until the turret passes the end of its reach.
   It should swing a whole turn the other way and keep going. Without Cross the
   stick just stops at the end. Then let go and spin the robot with gamepad1:
   the turret keeps its field direction, with a swing whenever it runs out.
   Last, do it slowly with a tag in view: it should swing and find the tag again.

5. **Step test** (after 0–2, robot still, battery charged): press **L3**.
   It steps 10, 30, 90 and 180° each way from 0° (1.5 s each), then sweeps
   ±180° at 50, 150 and 300°/s, about a minute.
   Square stops it. `make pull-logs`: each step is a named command
   (`Turret step to 90`, `Turret sweep -180 to 180 at 150`) next to
   `Turret/targetDeg` and `Turret/measuredDeg`. From the steps read the dead
   time and top speed, and set `maxTurretDegPerS` to the top speed and
   `servoLagMs` to the dead time plus about 60 ms for speeding up and slowing down.

### What is known so far

The step test hasn't been run yet. Single jumps in the logs up to 2026-12-08:

- **Speed depends on the size of the move:** the peak is about 7°/s per degree
  up to about 40° (17° peaks at 123°/s), and 320–410°/s at 90°. The turret
  starts about 0.1 s late and has done 90% of a move after 0.22–0.44 s.

- **Servo spec (goBILDA 5-turn Super Speed, no load):** 180 / 230 / 290 RPM at
  4.8 / 6 / 7.4 V, about 390 / 500 / 630°/s at the turret. The hub's servo rail
  is about 5 V. The 4 µs deadband is
  about 1.3° at the turret.
- **Bench, 2026-12-01, before the lead existed:** turning the base by hand at
  about 30°/s left the turret about 7° behind; it settled in about 0.25 s.
- **Why positional servos, not continuous rotation:** they know where to point
  without the encoder, stop at the commanded angle if the loop freezes, and
  resist a shove between loops. A CR turret with a PID wouldn't stop short, but
  the trim already corrects that. Loop rate isn't the reason: in a rough
  simulation with guessed friction (2026-12-22) a PID did nearly as well at
  37 Hz as at 150. Reconsider if shots still often wait over 1 s for the turret
  with the recalibration and the trim jump.
- **No I term on the camera error:** it overshoots when the goal stops.

Loop Time Test, 2026-12-01, median ms per loop (on the old Match RED teleop; since
2026-12-24 it runs Red Teleop's code):

| | HEAVY | LIGHT (parked, no drive writes) |
|---|---|---|
| Drive write | 10.8 | 5.3 |
| Drive periodic | 2.2 | 2.2 |
| Turret write (2 servos) | 2.6 | 2.7 |
| Shooter write (motor + hood) | 2.2 | 2.2 |
| Shooter periodic (velocity read) | 3.6 | 3.6 |
| Loop rate | about 35 Hz | about 50 Hz |

In the 2026-12-20 matches the loop ran at 37–38 Hz in teleop and 31–33 in auto,
with none over 100 ms after the first second. Teleop means: drive write 7.5 ms,
turret write 4.8, shooter periodic 3.7, drive periodic 2.4. With the Pinpoint
faulted (13:49 match) the drive write fell to 1.0 ms and the loop ran at 68 Hz,
so the Pinpoint read and Pedro's update cost about 6 ms together.

Each motor or servo write costs 1.1–1.4 ms. The 5.3 is probably the Pinpoint
read and the 3.6 a bulk read. Logs since 2026-12-23 time both on their own
(`Drive/loop/pinpointNanos`, `loop/bulkRead/<hub>Nanos`; `analyze_wpilog.py`
lists them by subsystem), but none has been recorded yet. The estimated
ceiling is about 80 Hz. The SDK's Pinpoint driver already sets the bus to
400 kHz at every INIT (Loop Time Test asks the hub and logs the answer), and
each hub is bulk-read exactly once per loop. Ideas left, in order: fewer
Pinpoint registers, skip writes too small to matter, telemetry at about 10 Hz.

## 10. Shoot Test (shooter, feeder, intake and aperture by hand)

The Diagnostics OpMode **Shoot Test** registers no drive: the robot cannot
move. Gamepad1 only:

- **Triangle**: flywheel on/off at `ShooterConfig.defaultRpm` and `defaultHood`.
- **R1 / L1** (held): intake forward / backward at full power.
- **R2 / L2** (held): feeder forward / backward at full power.
- **Cross**: aperture open / closed.

Telemetry shows flywheel target and actual RPM, feeder and intake RPM, and
the aperture.

## 11. Shot Tuning (data for `shotRpm` and `shotHood`)

The Diagnostics OpMode **Shot Tuning** registers no drive. The turret tracks
either alliance's goal (left stick X turns it while none is in view), so the
Limelight gives the distance. Gamepad1: **Triangle** flywheel on/off at the
test RPM and hood; **dpad up/down** RPM ±50; **dpad right/left** hood
±0.01; **Cross** burst, **Circle** aborts it; **Square** marks the last fed burst as all
four balls in (`MADE <burst> rpm target hood distance aimError` event, once per burst); **R1/L1** (held) intake
forward/backward and **R2/L2** (held) feeder forward/backward, full power,
aperture closed, for priming balls (a burst overrides them while it runs);
**L3** goal tracking on/off (off, the turret holds and only the stick turns it);
**R3** loads the fitted `shotRpm`/`shotHood` for the camera's distance (shown as `fitted`).

A burst spins the flywheel up; once `atSpeed` it opens the aperture and runs
the feeder and intake at full power for `feedMs`, then keeps watching for
`tailMs`. It gives up after `spinUpTimeoutMs` if never at speed. All in
`BurstConfig` (Panels).

The report stays on screen until the next burst: set RPM and hood, the
measured flywheel RPM on the tick feeding started, the
median camera distance and turret aim error over the 0.5 s before feeding,
the distance range while feeding, and whether the goal stayed in view.
Logged as a `BURST <n> rpm=… target=… hood=… distance=… range=…-… aimError=… inView=…`
event; every loop of a burst is logged. There is no per-ball detection: the
flywheel encoder reads in ~43 rpm steps (20 ticks/s at 28 ticks/rev) and four
balls make one shallow dip, so the RPM at feed start (`rpm`) is the shot's RPM;
fit against it, not `target`.

A burst without a `MADE <n>` event is unknown, not a miss (a bounce-out, a short load, a forgotten press): fit only the `MADE` bursts. Fit RPM and hood against distance and put
the functions in `shotRpm` and `shotHood` (`ShooterSubsystem.kt`).

### Red Teleop

The match teleops **Red Teleop** and **Blue Teleop** (`opmodes/AllianceTeleOp.kt`, the same but for the alliance) drives field-centric on gamepad1 with
**Triangle** heading reset and **Circle** field-centric toggle, but no precision
mode (`precisionOnR2 = false`), and
shoots with the fitted `shotRpm`/`shotHood` for the camera's goal distance;
the turret tracks our alliance's goal, and while it sees none holds its
field direction (gamepad2 right stick X turns it). **R2/L2** (held) intake and
feeder forward/backward, **R1** the FLOWER mechanism down/up; **Cross** burst (feeds once `readyToFire`, for
`BurstConfig.feedMs`, or for as long as the button is held once feeding); **dpad right** made, **dpad up** too high,
**dpad down** too low (gamepad2: **dpad right**, **R1**, **L1**), each an event (`MADE`/`HIGH`/`LOW` followed by the burst's
`<n> distance rpm target hood aimError`; the latest mark counts). A fed burst
logs `BURST <n> …` at feed start with the measured `rpm`. Gamepad2 **R2** is
the override burst: at speed is enough. No burst, override included, feeds
while the turret is over `TurretConfig.maxShotOffDeg` (15°) off its aim, as
when it swings around: the aperture shuts and the screen shows
`TURRET <n>° OFF`; hold the button and it feeds once the turret is back. A
dead encoder or a jam keeps it shut too: raise `maxShotOffDeg` in Panels.

The HIVE tags place the robot (`TagFixSubsystem`, channels `TagFix/*`) the
first time it is parked in view of them: robot and turret still for 0.3 s, the
turret zeroed, 5 agreeing frames in a row (a rejected, blocked or stale frame
starts the count again). After that Pose shows `trusting odometry`, and the pose
jumps again only when the robot is parked and 5 in or more off
(`TagFixConfig.offByIn`), as after a hit. On the park guess (no auto handoff) square up and press
**Triangle** first: Pose shows `press Triangle first` until then.
Only raised CELLs correct (`TagFixConfig.useLowered` off); the lowered fix is
logged as `loweredResidualIn`. To check it: park on a tape-measured spot
facing the HIVE and compare Pose's tag fix with the tape; then drive around,
and `residualIn` should stay under 5 in. A raised row too far from
or too close to the pivot (`raisedRowFromPivotIn`, 12.5 in, not measured)
shows as a y error that flips sign between the two HIVE sides. `heading off
by °` is the camera's view of the heading + turret error, not corrected.

The pose is known after a tag fix snap or the auto handoff, as long as the
Pinpoint hasn't faulted since and the pose is on the field. With the goal
out of view the turret keeps following where it last saw it, driving and turning
taken off (`REMEMBERED` aim mode), for 8 s (`TurretConfig.rememberMs`), until the
operator turns the turret or the robot crosses to the other CELL's half. After
that, once the pose is known, it aims by odometry (`ODOMETRY` aim mode) at our
CELL on the robot's half, assumed raised, as the autos do; before that it
holds. A burst never fires at a remembered goal: it waits to see it. Bursts use the camera's
distance; only with the Limelight disconnected do they use that CELL's
odometry distance and fire once the turret is on it (`source=odometry` in the
`BURST` event), and only with a known pose. The flywheel spins for that
odometry distance whenever the camera has no distance and the pose is known,
else keeps its last speed; between shots it goes no faster than
`ShooterConfig.preSpinMaxRpm` (2100), and a shot's press takes it to full speed. With the robot's
centre under the HIVE (`RobotConfig.Match.UNDER_HIVE`: its frame less 7 in on
every side, as the pose is often a few inches off) the shot buttons are refused
(`BURST refused: under the HIVE`, `UNDER THE HIVE` on the screen), and a waiting
burst doesn't feed. Everywhere else they work. Only with a known pose that the tags in view agree with
within `TagFixConfig.offByIn`; gamepad2's override shoots anywhere. Compare the camera and odometry distances on the Shot telemetry
to see how far odometry distances wander.

## Logging

Logging is automatic; see [ai/LOGGING.md](LOGGING.md) for WPILOG channels,
settings and power samples, Black Box, pulling logs, diagnosis and recorder
validation (including the hardware recording checklist).

## Physical validation checklist

Everything below is unverified on hardware after the Ivy / Pedro 3 migration.

**Install and reload**
- [ ] Full APK install succeeds; Driver Station shows only Red Teleop (no Pedro Tuning op-mode).
- [ ] AutoTune page loads at `http://192.168.43.1:10158` and lists Mecanum
      Tuner, Pinpoint Tuner, Foresight Tuner and Tests (Sloth 0.2.4 runtime).
- [ ] Panels loads at `:8001`; a `DriveConfig` edit applies live, stays
      through an op-mode restart, and is back to the code's value after an app restart.
- [ ] `make hot` after a small TeamCode edit: change takes effect, Panels still
      edits the reloaded values, AutoTune still lists procedures.
- [ ] Run Drive Only, stop, run it again three times, then an autonomous and a
      teleop back to back: no stale command runs at start, no crash.

**AutoTune and Pedro**
- [ ] Mecanum Tuner confirms the four motor directions.
- [ ] Pinpoint Tuner offsets/directions match `localizerConfig`
      (xPodOffset 12 mm, yPodOffset 0, X REVERSED, Y FORWARD).
- [ ] Foresight Tuner completes; output pasted into `foresightConfig`.
      No path, hold or turn is run on the robot before this.
- [ ] Tests → Hold resists pushing; Line and Curve repeat without drift.
- [ ] A `Paths.line(a, b).linear(a, b)` path (Example Auto's
      return leg) starts at a's heading and ends at b's, on RED and BLUE.

**Driving and turning**
- [ ] Stick signs, precision trigger, linear sticks, diagonal speed.
- [ ] Field-centric stays field-true through a full rotation; Triangle resets heading.
- [ ] Brake mode on stick release matches `DriveConfig.brakeOnTeleop`.
- [ ] `turnToCommand(90°)` reaches heading within 2°; a blocked turn times out
      and the routine goes on to its next step.
- [ ] `holdCommand` settles within 1 in / 2°.

**Cancellation**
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
