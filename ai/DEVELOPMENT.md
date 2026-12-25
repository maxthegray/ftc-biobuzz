# Development Guide

Short workflows for the things you do most, then the rules behind them.
Robot code uses [Ivy](https://pedropathing.com/docs/ivy) for commands and
[Pedro Pathing 3](https://pedropathing.com/docs/pathing) for poses, paths and
the drivetrain, directly. `AI-GUIDE.md` has the full contract.

Paths below are relative to `TeamCode/src/main/kotlin/org/firstinspires/ftc/teamcode/`.

## How the code thinks

**A subsystem is one mechanism**: the intake, the transfer, the drive. It
owns its motors and sensors, and nothing else touches them. It keeps a
*target*, like `power = 0.0`.

**A command is something a subsystem is doing**: "run the intake", "drive
this path", "hold the aperture closed". A command has four parts, all
optional:

```kotlin
Command.build()
    .requiring(intake)        // which subsystem it uses
    .setStart { }             // once, when it starts
    .setExecute { }           // every loop while it runs
    .setDone { false }        // when true, it finishes (default: never)
    .setEnd { }               // once, when it finishes or gets replaced
```

Most mechanism commands are "do this until something else takes over", and
Ivy has a shortcut for that:

```kotlin
infinite { power = 1.0 }.requiring(this).setEnd { power = 0.0 }
```

**One command per subsystem at a time, and the newest one wins.** Press the
eject button while the intake is collecting: the collect command ends (its
`setEnd` sets the power to 0), and eject starts. That's all of the conflict
handling. The single exception is the drive's localizer-fault fallback,
which nothing can replace.

**A default command is what a subsystem does when nothing else is using
it**: stick driving for the drive, "aperture closed" for the transfer. It
comes back by itself when the other command ends.

**Every loop runs in the same order:**

1. Each subsystem reads its sensors (`periodic()`).
2. Button bindings start and stop commands.
3. Every running command updates its subsystem's target.
4. Each subsystem writes its target to the hardware (`writeHardware()`).

So the rule is: **subsystems read and write, commands decide.** A command
never touches a motor; it sets the target, and the subsystem writes it.

**Autos are commands too**, glued together: `sequential(a, b, c)` runs one
after another, `parallel(a, b)` runs them together, and `race(a, b)` stops
both when either finishes (that's how a timeout works).

## Add a subsystem

Create `subsystems/IntakeSubsystem.kt`:

```kotlin
class IntakeSubsystem : SubsystemBase("Intake") {
    private lateinit var roller: DcMotorEx
    var rollerPower = 0.0
        private set
    var ballSeen = false
        private set

    override fun init(hardwareMap: HardwareMap) {
        roller = hardwareMap.get(DcMotorEx::class.java, "intakeRoller").apply {
            direction = DcMotorSimple.Direction.REVERSE
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }
    }

    override fun periodic() {
        ballSeen = false // read sensors here; never command motors here
    }

    override fun writeHardware() {
        roller.power = rollerPower // the one place motor power is written
    }

    fun grab(): Command = logged( // named in the flight log's command history
        "Intake grab",
        Command.build()
            .requiring(this)
            .setStart { rollerPower = 1.0 }
            .setDone { ballSeen }
            .setEnd { rollerPower = 0.0 }, // only ever makes the roller safe
    )

    override fun onCommandFault() { rollerPower = 0.0 }
    override fun stop() { rollerPower = 0.0; roller.power = 0.0 }
}
```

Register it in your op-mode's `configure()` (or `configureTeleop()`):
`val intake = robot.register(IntakeSubsystem())`.

Rules:

- `periodic()` reads, commands decide, `writeHardware()` writes.
- Public read-only scalar state logs automatically. Override `logState` only
  for arrays or specific channel names.
- Every command that touches the subsystem says `requiring(this)`, so Ivy
  lets only one of them run. Use `Commands.lazy { … }` when the command
  depends on state known only when it starts.
- `setEnd` runs when the command finishes, is replaced, or throws (a
  `logged()` command only), but **not** when the op-mode stops or an
  unlogged command crashes: `stop()` and `onCommandFault()` make the
  mechanism safe then.
- Only make things safe in `setEnd` (power to 0, aperture closed). Ivy can
  run it for a command that never started, or twice, so it must not start
  anything or count anything. AI-GUIDE.md shows the pattern if you need to.
- Bench rigs without the drivetrain override `requiredDevices`:
  `get() = listOf(Preflight.Requirement("liftMotor", DcMotorEx::class.java))`.

## Bind a button

In `configure()` / `configureTeleop()`, using Ivy commands:

```kotlin
driver.button(Button.CROSS).onTrue(intake.grab())             // schedule on press
driver.button(Button.L1).whileTrue(intake.eject())            // cancel on release
operator.trigger { operator.r2 > 0.5 }.whileTrue(shooter.forDistance { turret.goalDistanceIn })
```

We only use PS5 controllers, so buttons have PS5 names. Bindings lock at
start. Read sticks directly (`driver.leftStickY` is +up), and buttons with
`driver.held(Button.X)` / `driver.pressed(Button.X)` (edge since last loop).
`TeleOpBase` already binds Triangle (heading reset, robot squared up
facing away from your alliance wall), Circle (field-centric) and
installs stick driving as the drive's default command. It starts at the pose
this alliance's auto ended at, or assumes the park pose
(`RobotConfig.Match.PARK_RED`) and warns in Health; match teleops come in a
RED and a BLUE class like autos. Diagnostics that start somewhere else override
`diagnosticStartPose`.

## Compose an autonomous

Copy `opmodes/skeletons/ExampleAuto.kt`. The shape:

```kotlin
open class ScoreAuto : MatchAuto() {
    override val routineName get() = "Score"
    override val start get() = poses.of(8.0, 56.0, 0.0)          // degrees, RED coordinates
    private val score get() = poses.of(32.0, 56.0, 0.0)

    private fun toScore(): Path = Paths.line(start, score).constant(start)

    override fun steps(): List<Command> = listOf(
        shootAt(start, "preload"),
        drive(toScore(), "To second shot"),                       // gives up after 5 s
        shootAt(score, "second"),
        drive.turnToCommand(alliance.mirror(Math.toRadians(90.0)), name = "Face the wall"),
    )
}
```

`MatchAuto` (`opmodes/MatchAuto.kt`) is every match auto's base: it registers
the whole robot, tracks the goal, keeps the flywheel spinning, runs the start
delay and then `steps()`. Its steps: `drive(path, name)` to a shot,
`collecting(path, name)` for a pickup, `gardenOpening()` (No Flower's preload,
GARDEN and tip check, for every auto that sweeps the GARDEN), and
`shootAt(at, name)`, which settles first. Fix something they share there, not in
one auto. The 3Tips add waiting for the tip and a park deadline in `ThreeTipAuto`.
Red Solo Maxxing has neither: it runs its whole route and parks, past 30 s if need be. It has
no fixed order after the opening: `next()` shoots the load it has (at most `MAX_TRIES` goes,
then it parks with it) or picks up the next one, and `watchHive` keeps the side last seen
raised. In the logs of 2026-12-19 and 20 a volley's tip ends 1.6 to 5.7 s after its feed
starts, mostly by 4.6 s, and doesn't rock back; so the same CELL still up counts only
`RedSoloConfig.tipMs` after the burst, the other one up at once.
Tuning is `AutoConfig`, and `BurstConfig` for the bursts. Drive commands
take a `name`; wrap everything else worth seeing with `logged(...)`.

The start pose is written to the
Pinpoint at INIT, so place the robot before pressing INIT; nudging it into
place during init is fine, the pose snaps back to the start pose. A Pinpoint
status problem is only logged and the auto
keeps driving; only a lost pose cancels it. `AutoRoutine`
does the rest: from `onLoop` it starts the routine once
`localizer.ready`, or after one second anyway unless `localizer.fault` is set
(START pressed right after INIT), and stops the op-mode once the routine is no longer
scheduled.

- **Waits:** Ivy's `waitMs(ms)`.
- **Markers** (do something part-way along a path, once):
  `deadline(drive.followCommand(path), sequential(waitUntil { drive.pathProgress() >= 0.5 }, instant { lift.up() }))`.
  If the path ends or is cancelled first, the marker is dropped.
- **Completion:** `followCommand` ends at Pedro's *parametric end*, which is
  not arrival. Follow it with `holdCommand(pose)` when arrival matters.
  A path that hasn't got there after 5 s (`timeoutMs`), as against a wall,
  stops, records `PATH TIMEOUT: <name>` and the routine moves on.
  `turnToCommand` ends on its timeout too and the routine moves on.
- **Turning along a path:** `.linear(a, b)` (see `backPath()` in the
  example), or `.constant(...)` to keep one heading.
- **Alliances:** one `@Autonomous` class per alliance/routine; the BLUE one
  subclasses the RED one and overrides `initialAlliance` only. Map poses with
  `alliance.poses()`, not `PoseFactory.mirrorX`. Pick a CELL by the half it is
  on (`GoalAim.cellOnHalf`), not by `Cell.far`: the rotation turns RED's
  audience CELL into BLUE's far one.

## Logging

Logging is automatic; see [ai/LOGGING.md](LOGGING.md) for state logging,
WPILOG channels, command history, viewers and post-match debugging.

## Commands and faults

- The newest command for a subsystem replaces the running one. The
  localizer-fault fallback is the only command with a priority; don't add
  another until there's a real second use.
- A default command never replaces a running command; it comes back when the
  subsystem is free.
- **If a `logged()` command throws an `Exception`** (for example
  `error("…")` or `require(...)`), only that command ends. Its subsystems are
  halted (`onCommandFault()`), the log gets `COMMAND FAULT: <name>: …`, and an
  auto moves on to its next step. Wrap every routine step in `logged()`; the
  drive commands already are.
- An exception from a binding or an unlogged command clears every command
  and halts every subsystem instead. Defaults come back; in auto the routine
  is gone and the op-mode stops.
- **If a subsystem's `periodic()` or `writeHardware()` throws,** the log gets
  `SUBSYSTEM FAULT` and the other subsystems keep running. After a failed
  write that subsystem's outputs are zeroed (`onWriteFault()`). The drive
  keeps following its path, so a one-tick glitch costs one tick.
- Health telemetry shows both counts.
- **An `Error` ends the op-mode,** and so does an exception from `onLoop()`.
  `TODO()` throws `NotImplementedError`, which is an `Error`: code still
  containing `TODO()` stops every motor, records `LOOP CRASHED` with the stack
  trace, and ends the run. Replace every `TODO()` before driving.
- **If the localizer fails** in teleop, the driver keeps robot-centric sticks
  for the rest of the run; paths, holds and turns refuse to start. In the
  match teleops gamepad1 gives one long buzz (`DriverBuzz`) and
  `ODOMETRY LOST: DRIVING ROBOT-CENTRIC` stays at the top of the screen.

## What the custom code is for

Everything else is Ivy or Pedro. Each remaining helper has one job:

| Helper | Why it exists |
|---|---|
| `core/Robot`, `OpModeBase` | Loop order (bulk reads → reads → input → commands → writes → telemetry → log), init lockout, Ivy reset, fault policy, shutdown order |
| `SubsystemBase` | The read/write/stop/log lifecycle and passive default commands |
| `MecanumDriveSubsystem` | The one drive owner: stick shaping, field-centric, drive commands with requirements, interruption cleanup and measured completion |
| `LocalizerSubsystem` | Start pose written at every INIT, Pinpoint readiness/fault watchdog |
| `GamepadEx`, `Trigger` | Deadbanded sticks, edges, and button bindings that schedule Ivy commands (Ivy has none) |
| `Alliance` | RED→BLUE transform: a 180° rotation this season (Pedro's `mirrorX` only mirrors) |
| `FlightRecorder`, `WpiLogWriter`, `WpiStruct`, `StateLog`, `AutomaticStateLog`, `Events` | WPILOG files for Black Box and AdvantageScope: automatic subsystem state and timestamped events ([Logging](LOGGING.md)) |
| `logged`, `CommandHistory` | Command history for traced commands (Ivy has no lifecycle hooks or names) |
| `TelemetryBag`, `FieldView` | Throttled DS/Panels telemetry and Panels field drawing |
| `Preflight`, `LoopProfile` | Missing-device listing, loop timing |
| `pedro/Constants.java`, `pedro/Tuning.java` | Pedro's configuration and AutoTune registration, in the Quickstart layout |

## Config objects

Live-tunable values go in an `@Configurable` object with `@JvmField` vars:

```kotlin
@Configurable
object ShooterConfig {
    @JvmField var targetRpm = 3200.0
}
```

Panels edits these while the robot runs. **They are not saved**: an edit
stays until the app restarts or you hot reload, then what is in the code is back.
Stopping and starting an op-mode keeps it. When a value is right,
type it into the file. The code is always the truth about how the robot is
tuned. Don't `@Pinned` config objects.

## Mechanisms

Season mechanisms live in `subsystems/` next to the drive: `IntakeSubsystem`,
`TransferSubsystem`, `ShooterSubsystem`, `TurretSubsystem` and `FlowerSubsystem`.

**Flower:** two positional servos (`RobotConfig.Flower`: `flowerLeft`,
`flowerRight`), both `up()` or both `collect()`; it starts up. Each servo's
two positions are in `FlowerConfig`, not measured yet: find them in Flower
Test (dpad left/right picks the state, Square the servo, dpad up/down nudges by 0.1
it; drive, intake on R1/L1, feeder on R2/L2 with the aperture closed). Not in
any match op-mode yet.

**Intake and Transfer:**
- Names are in `RobotConfig.Intake` / `RobotConfig.Transfer`.
- Powers, aperture positions and the aperture travel time are in
  `IntakeConfig` / `TransferConfig`: not tuned yet (use Panels), except
  the aperture's closed 0.25 / open 1.0 (measured in Aperture Test).
- Intake: `collect()` / `eject()`.
- Transfer owns the feeder motor and the aperture servo together, so the motor
  never pushes into a closed aperture:
  - `hold()` is the default (aperture closed, motor off);
  - `stage()` pushes balls up against the closed aperture;
  - `feed(openNow, ready)` is one mag dump: the aperture opens the first time
    `ready` is true (at once with `openNow`, as Burst does during spin-up) and
    stays open until it ends; the motor runs while `ready`, after
    `apertureTravelMs`;
  - `reverse()` runs the motor backwards with the aperture closed;
  - `manual(tps, open)` is for testing: any velocity, aperture as asked.
  - While its `aimed` is false (`turret.nearAim` in every match op-mode) no
    ball goes up: `feed` shuts the aperture and stops the motor, and `manual`
    opens it only to run backwards. This stops override and forced bursts too.
  - No ball should be fed as the aperture closes, and R2/L2 must not wait for
    it: `Burst` shuts it `apertureTravelMs` before it ends, with the feeder
    already off, so it is shut when the feeder's buttons take over.
  - The driver's intake and feeder buttons work during a burst too (`Burst`'s
    `feederByHand` / `intakeByHand`), except forwards while it waits for speed
    or aim with the aperture open. They never move the aperture; the feeder
    also waits while it swings shut.
  - A command that ends stops the motor at once and shuts the aperture 3 loops
    later, unless the next one opens it: a shot button pressed mid-burst used
    to twitch it shut for a loop with the feeder at full speed (99 times in
    the 2026-12-20 logs).
  - Teleop's shot buttons go through `Burst.press`, shared by both gamepads: a
    press while a burst feeds is ignored (starting over stopped the feeder for
    about 0.23 s each time, 2026-12-20). A press while one waits joins it and
    restarts its time limit (starting over made the flywheel prove its speed
    again, about 0.14 s each time); an override press turns it into an
    override, and a normal press doesn't turn it back. Any shot button held on
    either gamepad keeps it feeding.
- The intake runs on a power (`collect`, `eject`, `manual`).
- Collect-and-stage is `parallel(intake.collect(), transfer.stage())`.
- The match teleops, the autos and Shoot Test register them; `init` fails on a missing device.

**Turret tracks with the camera** (`TurretSubsystem.kt`):
- Two goBILDA 5-turn servos in **positional** mode (names in
  `RobotConfig.Turret.SERVOS`), geared 2.75:1, both commanded to one angle:
  `targetDeg` (the aim plus the lead, below), degrees CCW from the robot's front, clamped to
  `TurretConfig.minDeg`..`maxDeg` (Panels), and to servo positions
  `RobotConfig.Turret.SERVO_POSITIONS`, at pulse range `RobotConfig.Turret.SERVO_PWM` (500–2500 µs, set at Start). The servos hold it themselves. Servo
  position = `forwardPosition` + (`targetDeg` + `trimDeg`) / `degPerPosition`.
  `trimDeg` closes the loop on the encoder: with the turret still for 100 ms off a
  steady target by 0.5–20°, the whole shortfall is added in one jump, then again
  every 300 ms while it is still short (up to `maxTrimDeg`); drag and backlash
  otherwise left it up to 11° short and never on target. Short means short of every
  target of the last 300 ms, so a move the servos haven't started on isn't trimmed. A target 20° from where it was
  learned resets it; it freezes through an encoder fault. `trimEnabled` off in
  Panels trusts the servos. Calibrate `forwardPosition` and `degPerPosition`
  in Turret Servo Test.
- **Encoder** (`RobotConfig.Turret.ENCODER`, an ELC Encoder V2 on an analog
  port, its 63-tooth gear on the turret's 176-tooth gear). The servo command
  is `targetDeg` alone. The encoder is zeroed by the first stop (below) and
  is then the truth: `periodic()` adds
  each loop's change in its reading to `measuredDeg` (sign from
  `encoderReversed`), so it measures the turret while it moves. A stop (still
  250 ms, command steady 300 ms, as the servos start up to 0.23 s late)
  records `stopErrorDeg`, measured minus target (over 3° is a Health
  warning); the measured angle keeps its value (taking the command at each
  stop let it creep 70° on a jammed turret, 2026-12-19). The first
  stop after power-up, or after reads over 100 ms apart (which could hide a
  whole encoder turn of 128.9°), is taken as it is. A read that moved more
  than twice `maxTurretDegPerS` allows (+5°) is skipped, up to 2 in a row: the
  analog output slewing through its wrap can be caught halfway, which counted
  a whole encoder turn wrong on 2026-12-16. A `measuredDeg` over 15° outside
  `reachDeg()` is impossible, so it goes NaN (the model) until the next stop.
- `track` starts in `ZEROING`: it holds the robot's front (0°) until that
  first stop zeroes `measuredDeg` there (about 1.3 s after Start; it gives up
  after 3 s and tracks on the model), so camera tracking can't keep the
  command moving and leave the encoder unzeroed (Blue Teleop 2026-12-19: 62 s
  on the model). Only the first stop of the op-mode; a later loss re-anchors
  as before.
- `angleDeg` is `measuredDeg` whenever it has one, through a jam too; without it a model: the
  target from `servoLagMs` ago, reached at `maxTurretDegPerS`. If the measured
  angle stays over 30° from the target for 0.5 s with the encoder still (a jam,
  an unplugged encoder), `encoderFault` is set: a `FAULT` in Health and no
  360° swing; aiming stays on `measuredDeg`. `measuredDeg` keeps its
  value through it, and the fault clears once the encoder moves 5° of turret. Match runs without the encoder configured (Health says
  so); Turret Test requires it.
- `track(goal, captureNanos, robotHeading, robotVelocity, manual, override)` aims it
  (`aimMode`). The camera wins. `MANUAL`: the operator's stick (past
  `manualDeadband`) moves the target at up to `manualDegPerS`, only with no
  goal in view or while `override` (R3 in Match) is held. `CAMERA`: every
  new frame (~90 a second) puts the goal at the turret's angle (`angleDeg`) when its
  image was taken (`LimelightSubsystem.captureNanos`, about 125 ms back when used, from a
  1 s history of target, angle, robot heading and distance driven) minus the goal's turn
  (`GoalSighting.yawDeg`, not `tx`; see Vision), less the
  robot's turn and driving since (`goalAngleDeg`). The driving is `robotVelocity` added
  up, not the pose, so a tag fix can't jerk the aim; it needs the goal's `distanceIn`
  (12 in or more). The target jumps
  straight there. While the goal is still (its field
  direction moving under `goalStillDegPerS`, `goalRateDegPerS`), errors under
  `cameraDeadbandDeg` are left alone, so it doesn't twitch; while it moves,
  every frame corrects. Between frames the target follows the robot's turn and driving. Comparing
  frames with where the turret really was (measured; the model without an
  encoder), not the command, is what keeps the servos' delay from making it
  overshoot. For the model: an under-estimated `servoLagMs` oscillates, an
  over-estimated one is only slower. `REMEMBERED` (only with `remember`; Red
  Teleop, not the autos): the goal left the view under `rememberMs` (8 s) ago, so
  the turret points at its last frame moved along with the robot's driving and
  turning, and `goalDistanceIn` follows too. `goalCentred` stays false, so nothing
  shoots by it. The stick, a lost localizer or a frame without a distance drops
  it, and so does crossing to the other CELL's half (`GoalLock.lastCell`): that
  CELL comes into view next, about 30° away. Replaying the Dec 20 matches, the goal
  came back 6.3° from the new aim, 7.1° from odometry alone. `HOLD`: no stick, no goal, the target counter-rotates the robot's
  turn, so the turret keeps its field direction. Heading only, never x/y
  (the lead uses velocity, not position). The driver's Triangle heading reset
  calls `headingReset` with the jump, so it isn't taken for a turn.
- **360° swing:** when the aim, or the led target (aim + `leadDeg`), would
  pass the end of `reachDeg()` in any `track` mode, it moves a whole turn the
  other way (about 1 s) and carries on
  from there; after it the turret is 180° from the other end, so it can't
  swing back and forth. `onTarget` is false until it lands. No swing during an
  `encoderFault`, and `aim(deg)` stops at the end instead. The lead starts it
  early while turning, so it doesn't wait at the end for a goal that has gone
  past. The aim keeps following the turn during the swing, so it lands on
  where the goal is then.
- **Lead** (`leadDeg`): the turret trails a moving goal by about `leadMs`, so
  the servos are sent that far ahead: the goal's angular speed × `leadMs`, at
  most `maxLeadDeg` each way (60° at 210 ms: faster than 286°/s still trails).
  Tuned 2026-12-16: 210 ms keeps it on a goal up to about 200°/s of turn.
  The speed comes from `drive.liveVelocity`: minus the robot's turn, plus, in
  `CAMERA` and `REMEMBERED` with a `goalDistanceIn`, the turret axis's speed across the line to
  the goal over that distance. `HOLD` leads the turn only; `MANUAL` and `aim`
  have none, nor does a faulted localizer (`liveVelocity` is null in
  `odometryFallback`; `velocity` freezes there). The camera and the robot's turn move a separate un-led
  aim, never `targetDeg`, so the lead can't build up or be corrected away.
  `leadEnabled` (Panels) turns it off.
- `onTarget`: `aimErrorDeg` (goal minus `angleDeg`) within
  `onTargetDeg` for `onTargetMs`, camera only, so shooting needs a goal in view.
- `offAimDeg` is `aimErrorDeg`, or with no goal known (lost mid-swing, held,
  stick) the un-led aim minus `angleDeg`; `nearAim` is it within
  `maxShotOffDeg` (15°), false while zeroing. It jumps to about 360° as a
  swing is commanded, before the turret moves, so the aperture shuts first. In
  the 2026-12-20 logs 29 of 227 bursts fed over 15° off, 23 of them overrides.
- `aim(deg)` points it at a fixed angle, for bring-up. Stopping keeps the
  servos holding the last aim, without the lead.

**Shooter: flywheel and hood** (`ShooterSubsystem.kt`):
- Hardware names are in `RobotConfig.Shooter`: flywheel `shooterMotor`
  (goBILDA 6000 rpm, 28 ticks
  per revolution, gear ratio 1.0: not confirmed on the robot) and the hood servo `hoodServo`
  (position `HOOD_MIN` 0.056, flat, to `HOOD_MAX` 0.356, highest; re-seated 2026-12-19, 0.056 above the old 0.0–0.3).
- `spin { shot }` takes a `Shot(rpm, hood)` every tick and runs until
  interrupted. A `null` shot keeps the previous target; with none ever, it uses
  `ShooterConfig.defaultRpm` / `defaultHood`. The hood is clamped to its range
  and stays where it was when `spin` ends. The default command is idle (power 0).
- The flywheel is open-loop plus P: `(kV * rpm + kS) * nominalVolts / battery
  + kP * error`, forward power only. More than `atSpeedRpm` over the target
  (smoothed) it brakes the motor (`BRAKE` at zero power, logged as
  `Shooter/braking`) until it is back in the band; inside it, and when off, it
  coasts. Added 2026-12-25, not run on the robot yet. A NaN battery reading
  falls back to uncompensated. `atSpeed` is true once the RPM, smoothed over
  `rpmSmoothingMs` (it reads in 43 rpm steps), has stayed within `atSpeedRpm`
  (75) of the target for `atSpeedMs`: wait for it before
  feeding. `kV`, `kS`, `kP` are not tuned yet (use Panels).
- `shotRpm(distanceIn)` and `shotHood(distanceIn)` are plain functions fitted
  to measured shots (Shot Tuning, `MADE` bursts only). The input is
  `GoalSighting.distanceIn`. RPM is a quadratic from 26 in (closer reads as
  26), with no upper limit; the hood is flat (`HOOD_MIN`) from 35 in out and ramps up closer in (0.0372 an inch, capped
  0.204 above flat), clamped to its travel by the subsystem. Both are fitted in
  the team's Desmos graph (`shooter`: `flat` and `hoodreg`; its hood table is
  in the old 0-based hood scale, so subtract 0.056 from new hood values).
  Refit when shots past 67 in are added.
- `forDistance { distanceIn }` is `spin` at those two for the goal distance
  (logged as "Shooter for distance"); a NaN distance keeps the last shot.
  `preSpin(distanceIn)` ("Shooter pre-spin") is the same but no faster than
  `ShooterConfig.preSpinMaxRpm`: the match teleops run it between shots and the
  autos while driving to one (full speed from the settle before the shot), since
  the wheel speeds up in a moment but took seconds to coast down (before it
  braked). `readyToFire(shooter, turret)`
  is `atSpeed && turret.onTarget && turret.goalCentred`: the gate for feeding a
  shot. Centring needs the Limelight pipeline's Full 3D and two tags of the CELL
  within the last 3 s; without it R2 never feeds.

There is no generic mechanism base class; don't add one until there's a real
second use. Build each lift/arm/turret as a
plain `SubsystemBase` using the SDK's `DcMotorEx` and `Servo` directly. Unit
tests put fake devices (`MotorProbe`, `ServoProbe` in `test/…/core/sim/`)
into a `FakeHardwareMap`. Add closed-loop control, homing, soft limits or profiles only once you can
validate them on the mechanism.

## Vision

The Limelight 3A rides on the turret. `subsystems/LimelightSubsystem.kt` is
the device adapter: freshness and every AprilTag's `tx`/`ty`. `vision/GoalAim.kt`
decides where to aim:

- **Our tags in view** (RED 30–37, BLUE 38–45): `GoalLock` (one per op-mode,
  per alliance) aims at the higher CELL (larger `ty`), picked again **every
  frame**, from the tags `GoalAim.cellTags` keeps (upside-down ones dropped
  with `GoalAimConfig.dropUpsideDown`, the same filter as `GoalAim.goals`). The camera does see lowered CELLs (logs, December 2026), so a lock
  must never be kept on one once the raised CELL shows. A lowered CELL alone
  in view is still aimed at: there is no height cutoff, on purpose. The other
  CELL alone takes the aim only after the locked one has been out of view for
  250 ms; until then there is no goal (HOLD). The spinning flywheel shakes the
  camera enough to drop the locked CELL's tags for a frame while one of the
  other CELL's stays (log 20280608-201739).
- **Aim at the centre of the CELL's opening.** A CELL's four tags sit in a
  row at known offsets (−6.5, −2.75, 2.75, 6.5 in, in ID order). With the
  pipeline's Full 3D on and two or more of its tags visible, `GoalAim` fits
  that row through the tags' 3D positions (never their rotations). The SDK's
  BIOBUZZ cluster (`AprilTagGameDatabase`, SDK 12.0) puts its origin at the
  opening's centre, each tag 7.1874 in from it towards the sticker's label
  band and 5.622 in in front; raised, the CELL leans 30° (manual Figure
  9-10), opening up and towards the robots, sticker facing them 30° down. So
  `GoalAim.openingCentre` puts the goal 9.0 in straight above the row's
  middle and 1.3 in further from the camera, perpendicular to the row: the
  same point from every tag and every angle (checked: a raised CELL's row
  measured 51.3 in up; the opening's centre is about 59.5). With the
  Limelight mount in `RobotConfig.Turret` it also gives `distanceIn`
  (horizontal, from the turret axis: the shot model's input) and `heightIn`
  (a mount check: about 59.5 in). The fit is only trusted if the tags match their printed spacing and
  their 3D directions match the Limelight's tx/ty.
- **One tag left:** while the row fits, `GoalLock` remembers its direction in
  the field's frame: the camera-space direction un-pitched
  (`CAMERA_PITCH_UP_DEG`) and turned by the camera's yaw when the image was
  taken (the turret's `angleDeg` then + robot heading, which
  `TurretSubsystem.track` passes in; NaN before there is any aim history, then
  nothing is learned). With
  fewer tags it turns that direction back by the current yaw and steps from
  each tag along the row by its offset to the middle, from any viewing angle
  (driving doesn't change the row's direction). The memory lasts 3 s without
  a fit (the HIVE pivots) and resets when the CELL changes. Without it, a lone
  tag is aimed at as it is. `GoalSighting.centred` says whether it aims at the
  opening.
- **The turret turns by `yawDeg`, never `tx`.** `GoalAim.turretYawDeg` turns
  the goal's tx/ty (the Limelight's own, so its crosshair is kept) into how
  far the turret must turn right: the ray un-pitched and, with the opening's
  range, measured from the turret's axis 4.7 in behind the lens. The camera is
  pitched up 40°, so off the crosshair tx reads about a quarter short: at the
  audience start the turret sat 7.1° off and tx said 5.5°, so `goalAngleDeg`
  (Black Box's dashed line) sat between the tags' middle and the camera's ray
  (log 20261220-134706). A sighting without a range turns about the lens.
- **No goal in view:** in teleop the operator turns the turret toward the
  HIVE by hand. Auto knows its pose, so it aims at our CELL on the robot's
  half of the field (`GoalAim.odometryBearingRad`, from the turret's axis),
  taking it to be raised. Teleop never shoots without a goal while the camera
  works; an auto's burst feeds anyway at its time limit
  (`shootAt`'s default shot: only with our CELL's tags in view).
- **Tag fix (Red Teleop):** `TagFix` turns each HIVE tag's Full 3D centre
  into a robot x/y through the turret angle and odometry heading. A tag's
  field x is fixed (the HIVE pivots about an axis along x); its y and height
  depend on whether its CELL is raised, told by the measured height (48.9 /
  33.8 in, log 20280613-213809). The fix is the median of the tags that
  agree within 3 in, two at least. `TagFixSubsystem` places the
  robot once, after 5 new frames in a row agree while parked (a rejected, blocked or
  stale frame restarts the count), then trusts the odometry: another fix is taken
  only parked and `TagFixConfig.offByIn` (5 in) or more off. Parked means still for 0.3 s,
  longer than the image is old. It writes x/y alone (`LocalizerSubsystem.setXY`:
  `setPose` would write back a stale heading). Until 2026-12-22 it blended in
  10% of every frame, rolling at up to 10 in/s too, and the pose never settled:
  replaying the Dec 20 matches, about 160 jumps became 9 for about the same accuracy.

The earlier HIVE estimator (3D goal from tag rotations, raised/lowered
voting, held goals) and the USB
ball camera are at git tag `vision-full`; restore files from there if they
are ever needed. The **Vision Test** op-mode (`opmodes/diagnostics/`) shows
every tag and each alliance's goal.

## Sensors and I²C

1. Keep Pinpoint direct on its own Control Hub I²C port. Pedro reads it inside
   `Follower.update()`. `LocalizerSubsystem.init` turns on the driver's CRC
   check (firmware 3 and up): a failed read comes back as all zeros, which the
   driver otherwise takes for pose (0, 0, 0) and `NOT_READY`.
2. For several auxiliary I²C sensors, use an SRS Hub read inline in
   `periodic()`: in the August lab test it saved about 19 ms a loop over
   direct I²C. Its driver and subsystem were removed until a
   sensor needs them; restore `SRSHub.java` and `SRSHubSubsystem.kt` from
   commit `33e20b6`.
3. Don't read sensors on a background thread unless measurements prove the
   inline read is the loop-time problem. A background thread still shares the
   Lynx serial link with motor writes; that was tried and reverted for
   Pinpoint.

## Season rollover

- Keep `core/`, the drive, localizer and Limelight; replace the season's mechanisms, vision and op-modes.
- From the game manual, fix the RED→BLUE transform in `Alliance.mirror` (rotation or reflection), the quarter turn in `WpiStruct`, and the field length.
- Re-run AutoTune when the chassis, weight, wheels or odometry change.
