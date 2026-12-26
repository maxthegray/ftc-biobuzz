# AI Guide

Canonical instructions for every AI assistant working in this repository.
Read this entire file before changing code.

Documentation is split by reader. For people: `README.md` only (setup, repo
map, Driver Station device names and the short student guide; keep it short).
For AI, in this `ai/` folder, as detailed as needed:

- `DEVELOPMENT.md` — subsystems, buttons, autos, mechanisms, vision, sensors
- `OPERATIONS.md` — hardware bring-up, AutoTune, diagnosis, validation checklists
- `LOGGING.md` — automatic logs, channel contract, viewers and post-match debugging

When behaviour changes, update the `ai/` docs and, if a student would notice,
`README.md`.

## What this repo is

BioBuzz's robot code for the current FTC season, built on an unmodified clone
of `FIRST-Tech-Challenge/FtcRobotController` (now 12.0). It was forked from
`maxthegray/ftc-starter`, which is legacy: nothing flows back to it, and this
is the main repo.

Layout (flat on purpose; don't add one-file folders):

- `subsystems/`: every mechanism, season or not (drive, localizer, Limelight,
  intake, transfer, shooter, turret).
- `vision/`: season vision logic (`GoalAim`: which tags are the goal, the HIVE pivot for auto).
- `opmodes/`: teleop and autos, plus `diagnostics/` and `skeletons/`.
- `core/`: the framework everything else builds on (`Robot`, `OpModeBase`,
  `SubsystemBase`, `GamepadEx`, `Alliance`) and
  `core/logging/`.
- Device adapters stay separate from game logic (e.g. `LimelightSubsystem`
  vs `vision/GoalAim`). At season rollover keep `core/`, the drive,
  localizer and Limelight; replace the rest.

The code runs on the **competition robot**. Its path following is still tuned
for the sensorbot, the temporary chassis used before it: re-run AutoTune's
Foresight procedure into `pedro/Constants.java`. There is no robot profile switch.

## Stack (exact versions; these are load-bearing)

| Library | Coordinate | Version |
|---|---|---|
| FTC SDK | `org.firstinspires.ftc:*` | 12.0.0 |
| Android Gradle Plugin / Gradle | `com.android.tools.build:gradle` | 8.7.0 / 8.9 |
| Kotlin Android plugin | `org.jetbrains.kotlin:kotlin-gradle-plugin` | 2.0.21 |
| Pedro Pathing core (pulled by revhub) | `com.pedropathing:core` | 3.0.1 |
| Pedro Pathing REV hub drivetrains/localizers | `com.pedropathing:revhub` | 3.0.1 |
| Pedro AutoTune | `com.pedropathing:tuning` | 1.0.0 |
| Ivy command scheduler | `com.pedropathing.ivy:core` | 1.1.1 |
| Sloth-compatible Panels | `com.bylazar.sloth:fullpanels` | 0.2.4+1.0.12 |
| Sloth / Load plugin | `dev.frozenmilk.sinister:Sloth`, `dev.frozenmilk:Load` | 0.2.4 |

`TeamCode/build.gradle` holds two strict constraints. Keep them unless the
whole toolchain moves together:

- **Sloth strictly 0.2.4.** `tuning:1.0.0` requests Sloth 0.3.0 (1.0.1 requests
  0.3.2, so tuning stays at 1.0.0 on the 3.0.1 revhub/core), which needs
  Load 0.3.0 (AGP 8.13, Kotlin 2.4 stdlib) and has no published
  Sloth-compatible Panels build. The Sinister API AutoTune calls
  (`Scanner`, `NarrowSearch`, `SinisterRegisteredOpModes`, app hooks) exists
  unchanged in Sinister 2.2.0.
- **kotlin-stdlib strictly 2.1.20.** revhub/tuning declare stdlib 2.3.21 but
  contain no Kotlin bytecode; the Kotlin 2.0.21 compiler cannot read 2.3
  metadata.

AutoTune needs SDK ≥ 11.2 (`OpModeMeta.Flavor.UTILITY`). Ivy's
`com.pedropathing.ivy:pedro` helpers are deliberately not used (see
**Drive commands**).

Maven repositories: `mavenCentral()` (Pedro, Ivy), `google()`,
`https://mymaven.bylazar.com/releases`, `https://repo.dairy.foundation/releases`.
Pedro is **not** on `maven.pedropathing.com`. If you need to bump any version,
verify the artifact exists in its real repository and check its POM/module
dependencies first. Don't guess.

## Library workarounds (re-check on every Pedro or Ivy upgrade)

Each workaround below exists because of a behaviour pinned in
`TeamCode/src/test/kotlin/.../core/LibraryContractTest.kt`. After a version
bump, run the unit tests: a failing contract test means the library changed,
and its failure message points here. Confirm the new behaviour in the
library's source, then do the listed cleanup in the same change. Don't just
flip the assertion.

| Workaround | Library behaviour (upstream) | Contract test | When the test fails |
|---|---|---|---|
| `MecanumDriveSubsystem.halt()` stops the drivetrain directly | Pedro 3.0.1 `Follower.stop()` changes mode only; motors update on the next `update()` | `pedroStopOnlyChangesModeUntilTheNextUpdate` | If `stop()` now zeroes motors immediately, the direct `drivetrain.stop()` is redundant but harmless. |
| Drive commands instead of Ivy's `PedroCommands` (no `com.pedropathing.ivy:pedro` dependency) | Ivy 1.1.1 `follow` has no requirement and no interruption cleanup; `hold` reports no arrival | None (the artifact isn't a dependency) | On an Ivy upgrade, read `PedroCommands` in the new `ivy:pedro` sources before considering it. The drive commands also carry the logging and completion semantics. |
| Once-per-start guards in drive commands; `LoggedCommand` ignoring unstarted or repeated ends; ABORT after `Scheduler.reset` | Ivy 1.1.1 ends unstarted group children, ends deadline children twice, forwards a lazy's end, skips `end` on reset, executes a command interrupted earlier in the tick | the `ivy…` tests | Re-check `MecanumDriveSubsystem`, `CommandHistory.kt`, `DriveCommandCancellationTest` and `CommandHistoryTest` against the new scheduler and groups. The guards stay harmless if Ivy stops doing this. |

Checking upstream: the newest versions are at
`https://repo1.maven.org/maven2/com/pedropathing/<core|revhub|tuning|ivy/core>/maven-metadata.xml`.

## Optimize for the best decision, not the cheapest

When a decision forks between a pragmatic compromise and the genuinely better
engineering answer, take the better one. This governs the *quality* of
decisions, not the *quantity* of work: it is **not** licence to over-engineer.
Prefer the libraries' public APIs over custom infrastructure.

## Context use

Keep tool output small, but never at the cost of correctness.

- Search first, then read the relevant ranges. Read a whole file when editing
  it substantially or when behaviour depends on all of it.
- Run `git diff --stat` first, then diff the files that matter. Reviews still
  cover every changed file.
- Filter or summarize robot logs and build output first, and go to the raw data
  whenever that doesn't explain the problem.
- Never skip verification, tests or reading callers to save tokens.

## Keep it lean

- Hardcode values that are set once. Tunables stay `@Configurable` unless the
  user says otherwise.
- Don't add a class, interface or wrapper when a function or a few lines would
  do. Add structure only once a second real use exists.
- Don't build for hardware, cases or options the robot doesn't have.
- Prefer deleting code over adding flags or fallbacks.
- Keep loop time in mind: no needless per-tick allocations or hardware reads.

## Use the game's simplicity, not more sensors

Use as few subsystems and sensors as possible; lean on what the field and
the game already guarantee. In autonomous, every place we collect from (the
preload, the GARDEN, the FLOWERS, …) holds only four balls, so a routine
knows it is full by having driven its pickup path through one of them.
**Autonomous uses no ball sensor**: not to decide it has its balls, not to
end a sweep. Build autos from the field's known layout and path completion.
Before adding a sensor or subsystem, ask whether a game fact, timing, or a
value we already measure (flywheel RPM, drive pose) answers the question.
The team wants the minimum hardware: at most one "mag full" sensor at the
4th ball's spot, for teleop only, and never a ball counter.

## Ivy (the only scheduler)

Ivy's `Scheduler` is **static**. `Robot` resets it when constructed and at
stop, and ticks it once per loop. Op-modes never call `Scheduler.execute()`.

```kotlin
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.*   // instant, waitMs, waitUntil, infinite, lazy, conditional
import com.pedropathing.ivy.groups.Groups.*       // sequential, parallel, race, deadline, repeat, loop

Command.build()
    .requiring(subsystem)
    .setStart { }             // once, immediately inside schedule()
    .setExecute { }           // every tick
    .setDone { false }        // checked after execute at top level; default false
    .setEnd { condition -> }  // NATURALLY or INTERRUPTED

infinite { power = 1.0 }.requiring(this).setEnd { power = 0.0 }  // run until replaced

Scheduler.schedule(cmd); Scheduler.cancel(cmd); Scheduler.isScheduled(cmd)
```

Semantics verified against the 1.1.1 artifact (`LibraryContractTest` pins them):

- A command with a **strictly higher** priority holder is blocked (dropped by
  default). Equal priority **overrides** by default; lower-priority holders
  are interrupted.
- `Scheduler.reset()` drops everything **without calling end handlers**.
- `cancel` of a group ends its unfinished children with INTERRUPTED,
  **including children that never started** (every later step of a
  `sequential`). `cancel` of a queued command ends it without a start, and a
  `lazy` ended before it starts forwards the end to its previous command.
- `deadline` ends an unfinished child twice (INTERRUPTED, then NATURALLY).
- So an end handler can run without a start, or twice. It may only make
  things safe (zero a target, reset state); never energize hardware or
  treat NATURALLY as success in it. When cleanup must match a real run,
  guard it with a flag set in `setStart` (the drive commands do this).
- A command preempted *from inside* `Scheduler.execute()` still executes once
  more that tick. Schedule from bindings (input phase), `periodic()` (e.g.
  fault policies) or `onLoop()`, not from another command's execute.
- Groups take the union of child requirements and the max child priority;
  nothing stops two drive commands in one `parallel`. Don't do that.
- There are no command names, no running-command registry and no lifecycle
  hooks. The one exception this repo adds is `logged(name, command)`
  (`core/logging/CommandHistory.kt`), a forwarding `Command` that traces its
  lifecycle into the flight log (see [Logging](LOGGING.md#command-history)).

**No priorities.** Every command uses Ivy's default priority 0, so the newest
command for a subsystem replaces the running one. The only exception is
`robotCentricFallbackCommand` at `Int.MAX_VALUE`, which nothing can replace.
Don't add another priority until a second real conflict needs one, and no
priority ladder.

Default commands: `subsystem.defaultCommand = builder`. The setter sets
`ConflictBehavior.CANCEL`, and `Robot` schedules it only when it is not
already scheduled, so a default never replaces a running command, and any
explicit command replaces the default.

## Pedro Pathing 3 (geometry, paths, follower)

Pedro's types are used directly everywhere: `com.pedropathing.math.Pose`
(immutable; heading normalized to [0, 2π)), `Velocity` (field frame),
`Vector2D`, `com.pedropathing.api.Paths`, `PoseFactory`,
`com.pedropathing.paths.Path`. Units: inches, radians, CCW-positive.

```kotlin
val p = alliance.poses()                      // PoseFactory in degrees, RED coords → this alliance
val start = p.of(8.0, 56.0, 0.0)
val out = p.of(32.0, 56.0, 0.0)
Paths.line(start, out).constant(start)
Paths.line(a, b).linear(a, b)                 // turn along a path
Paths.curve(a, control, b).constant(a)        // ≥ 3 points
Paths.path(first, second)                     // compound
path.with(Constants.foresightConfig.maxPathSpeed.at(0.5))
```

Verified 3.0.1 behaviour to respect:

- `linear` interpolates by distance travelled on every path kind (3.0.0 ran it
  backwards on lines and compound paths; fixed in 3.0.1, pinned by
  `LibraryContractTest`).
- `Paths.curve` rejects fewer than three points (the docs show two).
- `PoseFactory.mirrorX` is a reflection only. Use `Alliance.poses()` /
  `Alliance.mirror`, which follow the season's symmetry (a rotation this
  season).
- The follower leaves FOLLOW mode at the **parametric end** of the path (then
  HOLD with `holdEnd`, else IDLE). That is not arrival.
- `isBusy` is only cleared by a converged or timed-out hold; with `holdEnd`
  false it stays true. It is not a completion signal.
- `Follower.stop()` changes mode only; motors are written on the next `update()`.
- `Follower.update()` reads the localizer and writes motors. It runs exactly
  once per tick, in `MecanumDriveSubsystem.writeHardware()`.

Configuration lives in `pedro/Constants.java` in AutoTune's layout
(`drivetrainConfig`, `localizerConfig`, `foresightConfig`, `create()`).
Pedro 3 has no voltage compensation for mecanum, so the drivetrain is
`pedro/VoltageCompensatedMecanum.java`: every follower power (paths, holds,
turns; not manual driving) is scaled by `Constants.NOMINAL_VOLTS` / the smoothed Control Hub voltage, and
the scale is logged as `Drive/voltageScale`. AutoTune's Foresight and Tests
procedures use it too, so `NOMINAL_VOLTS` is part of the tuning: change it
only together with a re-tune.
`foresightConfig` holds the sensorbot's AutoTune output; re-tune on the
competition chassis. AutoTune procedures in `pedro/procedures/` are
copied unmodified from Pedro-Pathing/Quickstart b4312385; `pedro/Tuning.java`
registers the Mecanum, Pinpoint, Foresight and Tests procedures.

## Drive commands

`MecanumDriveSubsystem` is the single drive owner. Every drive command
requires it and stops the follower when interrupted. Ivy's
`PedroCommands.follow` is not used: in 1.1.1 it has no requirement and no
interruption cleanup (a cancelled path keeps driving), and `hold` reports
nothing about arrival.

```kotlin
drive.teleopCommand { TeleopInput(fwd, strafe, turn, precision) }
drive.followCommand(path, holdEnd = false)       // ends when Pedro leaves FOLLOW (parametric end), or timeoutMs = 5000.0
drive.holdCommand(pose, timeoutMs = 2000.0)      // ends on measured arrival, or timeout (bounded wait)
drive.turnToCommand(radians, timeoutMs = 2000.0) // ends on measured heading, or timeout (bounded wait)
drive.robotCentricFallbackCommand { input }      // localizer-fault policy; the only prioritized command
drive.pathProgress()                             // latched 0..1 over all segments, for markers
drive.pose / drive.velocity / drive.atPose(target) / drive.toggleFieldCentric()
```

- Arrival uses `DriveConfig.holdToleranceInches` / `holdToleranceDeg` (Panels).
- Teleop input is staged by the command and applied in `writeHardware()`.
  Field-centric rotation uses the measured heading; a non-finite heading is
  never used.
- A mid-path marker is plain Ivy: `deadline(drive.followCommand(path),
  sequential(waitUntil { drive.pathProgress() >= 0.5 }, instant { … }))`.
  It fires once, and is dropped if the path ends or is cancelled first.
- A step timeout is `race(step, waitMs(ms))`; the loser is interrupted. Paths,
  holds and turns have their own. A robot a wall stops short of a path's end
  never reaches it: at 5 s the path stops the motors, records
  `PATH TIMEOUT: <name>` and finishes (`FINISH`, not `INTERRUPT`).
- Autos have no whole-routine time limit: the Driver Station stops them at 30 s.
- `halt()` (stop, command fault) writes zero power immediately.

## Lifecycle rules (enforced by Robot/OpModeBase)

1. **Bulk reads are MANUAL.** `Robot` clears every hub's cache once per tick at
   the top, then bulk-reads and times each hub before `periodic()`.
2. **`periodic()` reads. Commands decide. `writeHardware()` flushes.**
   `initPeriodic()` (defaults to `periodic()`) runs in init; no commands run
   and nothing is written before start.
3. **Loop order:** clear caches → bulk reads → `periodic()` → gamepad input and trigger
   bindings → `onLoop()` → default commands + `Scheduler.execute()` →
   `writeHardware()` → telemetry → flight recorder.
4. **Bindings are init-only.** Wire `GamepadEx` triggers in `configure()`;
   they lock at start. A button held through init does not fire at start.
5. **Fault policy: keep running.** Only an `Error` or an exception from
   `onLoop()` ends the op-mode.
   - An `Exception` from a `logged()` command ends **only that command**:
     `FAIL` in `commands/events`, `onCommandFault()` on the subsystems it
     requires, `COMMAND FAULT: <name>: …` in the WPILOG, then its end handler
     runs as for an interrupt. A parent `sequential` moves on to its next
     step, so one broken step never ends an auto. Wrap every routine step in
     `logged()` (the drive factories already are).
   - An `Exception` that escapes otherwise (a binding, an unlogged command)
     clears Ivy (no end handlers run), calls `onCommandFault()` on **every**
     subsystem, and records `COMMAND FAULT: … (commands cleared, subsystems
     halted)`. Defaults resume; an auto whose routine is gone stops itself.
   - An `Exception` from one subsystem's `periodic()` or `writeHardware()` is
     recorded as `SUBSYSTEM FAULT: <name>.<phase>: …` and the other
     subsystems still run. A failed write also calls that subsystem's
     `onWriteFault()` (default `onCommandFault()`): the drive zeroes its
     motors for that tick but keeps following, so a glitch costs one tick,
     not the path.
   - Repeating faults are logged once a second. Telemetry and recorder
     failures are contained.
   - An `Error` is never contained, and neither is an exception from
     `onLoop()`. Kotlin's `TODO()` throws `NotImplementedError`, so a
     `TODO()` left anywhere **ends the op-mode**: `OpModeBase` calls
     `Robot.stopAfterCrash`, every subsystem is stopped first, `LOOP CRASHED`
     and the stack trace are recorded, the log closes, and the error is
     rethrown to the Driver Station. Use `error("…")` (an
     `IllegalStateException`) for something that should fail without
     ending the op-mode.
6. **Localizer faults.** Two latches, each reported once. `fault`: the pose
   can't be driven on (non-finite, frozen while following, unreadable); calls
   `onFault` and ends the checks. `statusFault`: the Pinpoint reported a
   problem but the pose is live (bad status; `FAULT_BAD_READ`, the driver
   rejecting one sample, only after 5 in a row; start pose never confirmed);
   calls `onStatusFault` (default `onFault`) and the pose checks go on.
   Teleop (`TeleOpBase`) treats both the same: it schedules the robot-centric
   fallback and makes it the default: no follower update, no odometry read,
   no field-centric rotation, and paths/holds/turns refuse. Auton cancels the
   routine and stays put on `fault` only; a `statusFault` is logged and the
   routine keeps driving. Autos are built to keep going: a turn that times
   out moves on, and a localizer not ready at START gets a second, then the
   routine runs anyway.
7. **Start pose written every INIT.** `LocalizerSubsystem.init()` writes
   `startingPose` to the Pinpoint at every INIT: an autonomous passes its
   field start pose; teleop passes auto's final pose from `PoseHandoff`, or
   else `alliance.mirror(RobotConfig.Match.PARK_RED)` with `poseSource`
   `ASSUMED_PARK` and a Health warning (diagnostics that override
   `diagnosticStartPose` start there). A read that disagrees before one confirms it is a
   pre-reset sample: the pose is written again, and `ready` stays false until
   a read confirms it within 0.5 in / 1° (fault after five seconds). The pose
   is written, not recalibrated: `Constants` sets Pedro's Pinpoint
   `ResetMode.NONE`, so the IMU keeps its power-up calibration and INIT has
   no stationary requirement. The only pose carried between op-modes is the
   handoff: an auto passes `handoffAlliance`, and its localizer's `stop()`
   saves the pose in memory if neither fault latched, the start pose was
   confirmed and the robot was under 15 in/s and 45°/s (faster, it coasts on
   unmeasured: `NO POSE HANDOFF` event); teleop takes it once, same alliance, at most 60 s old. Every
   match auto ends at `PARK_RED` so the fallback is close. Field-centric
   forward is `alliance.mirror(0.0)` (away from the alliance wall), and
   Triangle resets heading to it.
8. **Shutdown.** `Robot.stop()` stops every subsystem first, then runs the
   crash-report callback, clears Ivy without end handlers (so cleanup cannot
   re-energize hardware), closes the recorder (the last logged pose is the
   last real one). Nothing carries over except the pose handoff (rule 7).
   `stop()` must zero actuators and avoid storage I/O.

## Config objects + Sloth hot reload + Panels

Use the Sloth-compatible `com.bylazar.sloth:fullpanels` artifact; plain
`com.bylazar:fullpanels` does not track Sloth's replacement classes.

Tunables are `@Configurable` objects with plain `@JvmField var`s initialised
in code (`@JvmField var targetRpm = 3200.0`). Panels edits them live; nothing
is persisted. An edit lasts through op-mode restarts, until the app restarts or
Sloth reloads; then the code's values are back, so the code is the only source of tuning. No `DEFAULT_*` constants, reset
functions or clamping getters. `DriveConfig.brakeOnTeleop` is copied into Pedro's `manualBrakeMode` when the
follower is created (next init).

There are no `@Pinned` classes. Don't pin config objects. Ivy's
static scheduler is reset by every `Robot`, so commands created before a
reload never run.

## Logging

Logging is automatic; see [LOGGING.md](LOGGING.md) for
state logging, WPILOG channels, events, command history, power sampling, viewers
and post-match debugging. Never rename tool-read channels (exact-name lookups),
and never remove, bypass or weaken `logged(...)` or its exception handling: it
implements the fault policy in lifecycle rule 5.

## Things AI assistants get wrong often

- **There is one scheduler and it is Ivy's static `Scheduler`.** There is no
  `robot.scheduler`, no `core/command`. Names exist only on `logged` commands.
- **Don't use Ivy's `PedroCommands`** for driving; use the drive's commands.
- **Parametric end ≠ arrival.** Use `holdCommand` or `atPose` when arrival matters.
- **Mirroring:** `Alliance.poses()` / `Alliance.mirror`, field length
  `RobotConfig.Field.LENGTH_INCHES` (**141.5**), a 180° rotation this
  season. Not `PoseFactory.mirrorX`, which only reflects.
- **Foresight constants are the sensorbot's AutoTune output.** Never invent
  values; run AutoTune. The Pedro docs' example ForesightConfig numbers are
  another robot's.
- **Only `Field/Robot` is rotated.** Pedro's frame (origin at the corner on
  the audience's left, +X along the audience wall) and the FTC frame
  AdvantageScope draws (origin at the centre, +Y from the red wall to the
  blue wall) differ by a quarter turn whose direction depends on which wall is
  red that season (counter-clockwise for BIOBUZZ, clockwise when red is on the
  audience's right). `WpiStruct.encodePose2d` applies it to the
  field-view channel and nothing else: `pose`, `Constants.java`, autonomous
  start poses and `Alliance` are Pedro's frame and never change for it. A
  robot drawn a quarter turn off means that turn, not a path.
- **Pinpoint offsets map as** Pedro 2 `forwardPodY → xPodOffset`,
  `strafePodX → yPodOffset` (same `setOffsets(x, y)` call).
- **Subsystem writes in `periodic`.** Don't.
- **PS5 controllers only.** `GamepadEx` uses PS5 names (Cross, Circle,
  Square, Triangle, L1/R1, L2/R2 analog, L3/R3, Options, Create, Touchpad).
  Never write Xbox names (A/B/X/Y, Back/Start). Never bind Create or Options,
  alone or in a chord; Options+Cross/Circle are the Driver Station's re-bind chords.
- **Vision aims at the raised CELL's opening.** Our alliance's tag IDs only;
  lowered CELLs can be seen too. A lowered CELL's tags are upside down in the image, so `GoalAim` drops tags whose corner diagonal is more than 90° from `GoalAimConfig.uprightDiagonalDeg` (`dropUpsideDown`, unverified on the field yet); of what is left `GoalLock` picks the higher CELL in view
  every frame (one alone is aimed at, raised or not, but only once the locked
  CELL has been out of view for 250 ms). With two or more of its tags located in 3D (Full 3D), the aim
  point is the centre of the CELL's opening (the SDK cluster's origin, 9 in
  above the tag row), from the tags' **positions**; the
  lock remembers the row's direction in the field's frame (turned by turret
  angle + robot heading at the image) for 3 s, so a single tag still aims at
  the middle from any angle. Tag **rotations** are never used: the
  Limelight's angle order is unverified. The turret turns by
  `GoalSighting.yawDeg` (tx/ty un-pitched, about the turret's axis), never
  by `tx`, which reads about a quarter short off the crosshair. In teleop the operator aims roughly
  with the right stick until the camera sees the goal, which then takes over
  (R3 + stick overrides). A goal that
  leaves the view is remembered for up to 8 s in Red Teleop (`REMEMBERED`), never shot at.
  Only Red Teleop touches x/y: the HIVE tags place it once while parked, then only
  when 5 in or more off (`TagFix`), and once the pose is known it aims by odometry at our CELL
  on the robot's half, assumed raised, when no goal is seen or remembered. Never
  shoot without a goal, except teleop with the Limelight disconnected and an auto's burst at its time limit.
  The full HIVE estimator is at git tag `vision-full`.
- **The turret is positional servos measured by an encoder.** Its servos (goBILDA
  5-turn) run at 500–2500 µs (`RobotConfig.Turret.SERVO_PWM`), and every turret
  servo write is clamped to `RobotConfig.Turret.SERVO_POSITIONS`. It commands an
  angle; the servos land on it and hold it. The ELC Encoder V2 (analog,
  geared 176:63) is the turret angle (`measuredDeg`, jams included) and
  checks each stop
  (`stopErrorDeg`); it has no zero to calibrate: `track` holds the front
after Start until the first stop zeroes it there (`ZEROING`, ≤ 3 s). A camera frame is applied to where the turret (measured) and robot
  pointed when its image was taken (heading only, never x/y). `targetDeg` is
  that aim plus a lead (`leadDeg`, from `drive.liveVelocity`) for the turret's lag;
  corrections only ever touch the un-led aim. Past the end of its reach
  `track` swings a whole turn back to the same direction. Without a
  measured angle (no encoder, not zeroed, lost count) it falls back to the servo model. The old
  continuous-rotation tracker, quadrature zero and its unwind
  are in git history (861f67f and before); don't bring them back unless
  asked.

## When the user asks you to add a subsystem

Follow `DEVELOPMENT.md` → *Add a subsystem*: extend `SubsystemBase`, resolve
hardware in `init` with the SDK's `hardwareMap.get` (set direction, mode and
zero-power behaviour there), read in `periodic()`, flush in
`writeHardware()`, expose Ivy command factories that `requiring(this)`, zero
actuators in `stop()` and `onCommandFault()`, expose public read-only state
(automatically logged; override `logState` only for arrays or specific channel
names), register in
`configure()`. Every mechanism goes in `subsystems/`.
There is no generic mechanism base class: don't add one until there's a real
second use for it.

## When the user asks you to add an I²C sensor

Read the sensor section in `DEVELOPMENT.md` first. Pinpoint stays direct;
several auxiliary sensors go on one SRS Hub read **inline** in `periodic()`
(restore its driver from git history, as described there). Do not background
sensor reads by default.

## When the user asks you to add a path or auton routine

Copy `opmodes/skeletons/ExampleAuto.kt`: it extends `MatchAuto`
(`opmodes/MatchAuto.kt`), which has everything the match autos share: the
subsystems, aiming, the start delay (dpad in init) and gates, and the shoot,
collect and tip-check steps, and `gardenOpening()`, No Flower's tested opening, which
every auto that sweeps the GARDEN uses. An auto is only its `routineName`, RED poses
through `poses`, paths from `Paths` and `steps()`: `MatchAuto`'s steps, named
drive commands, `race` timeouts, `deadline` markers, anything else worth seeing
`logged`, and a park at `RobotConfig.Match.PARK_RED`. A fix that isn't about
one auto's route goes in `MatchAuto`. One `@Autonomous` class per alliance and routine; the BLUE one
subclasses the RED one and overrides `initialAlliance` only. Pick a CELL by
where it is (`GoalAim.cellOnHalf`), never by `Cell.far` alone: the rotation
turns RED's audience CELL into BLUE's far one.

## Naming op-modes

Currently enabled: Red Auto No Flower and Blue Auto No Flower (`opmodes/RedAutoNoFlower.kt`), Audience Red/Blue 3Tip Assumption and Far Red/Blue 3Tip Assumption (`opmodes/AudienceRed3TipAuto.kt`, `opmodes/FarRed3TipAuto.kt` on `ThreeTipAuto`: a shot waits until our partner has tipped the HIVE our way, and at 15 s (`ThreeTipConfig.blindShotAtMs`) shoots blind from odometry instead, and any burst feeds at 5 s (`forceFeedMs`) on target or not, but never over `maxShotOffDeg` off; the park starts at 27 s (`parkAtMs`), or 25.5 s for Audience Red and Far Blue, whose park is longer (`audienceParkAtMs`); Audience Red and Far Blue open as No Flower does (`MatchAuto.gardenOpening`: preload, GARDEN, tip check, GARDEN shot if not tipped) and wait for the tip only after it; each Blue auto is its Red one turned 180°; the Blue 3Tips are named for where they start, so Far Blue 3Tip is Audience Red 3Tip turned and Audience Blue 3Tip is Far Red 3Tip turned), Red Solo Maxxing (`opmodes/RedSoloMaxxingAuto.kt`, RED only; it never waits for a tip or shoots blind: `gardenOpening`, then both FLOWERS on our half with a volley after each, taken to whichever CELL the camera last showed raised (`farRaised`, watched all along, whoever tips it) and shot only once it shows there; then it parks at `PARK_RED`. It skips nothing for time, so a full run can pass 30 s and be stopped on the way; a load it can't shoot in 4 tries goes to the park with it), Red Solo 3 Tip and Blue Solo 3 Tip (`opmodes/RedSolo3TipAuto.kt`: three tips counting on every ball going in and our partner not shooting; nothing checks the HIVE. A CELL tips with two volleys, or one on top of the 3 NECTAR the audience CELL starts with, so: our preload at the audience CELL, the GARDEN and far FLOWER at the far one, our partner's preloads, lined up along the far wall like a second GARDEN, and the red FLOWER at the audience one. It fills the 30 s, so its volleys and pickups are cut in `Solo3TipConfig` and it ends at its last shot, not at `PARK_RED`), Simple Far Preshoot and Simple Audience Preshoot Blue (`opmodes/SimpleFarPreshootAuto.kt`: shoot the preload from the start (22.7, 133.3), waiting for the tip as the 3Tips do, then park in a line at (8.6, 120.1); the Blue one is it turned) and Red Teleop and Blue Teleop (`opmodes/AllianceTeleOp.kt`; Red was Super Drive), plus Flower Test (`opmodes/diagnostics/FlowerTestTeleOp.kt`) for finding the FLOWER servo positions, Aperture Test (`opmodes/diagnostics/ApertureTestTeleOp.kt`: Circle opens, Cross closes), Turret Limits (`opmodes/diagnostics/TurretLimitsTeleOp.kt`: servos off, encoder angle and the extremes reached by hand) Turret Servo Test (`opmodes/diagnostics/TurretServoTestTeleOp.kt`: the turret alone, right stick; Cross runs the automatic servo calibration: zero, servo current both / left / right, scale, step speeds, as log events) and Servo Zeroer (`opmodes/diagnostics/ServoZeroerTeleOp.kt`: both turret servos to 0.5 for meshing, sticks move each, dpad both) and Hood Control (`opmodes/diagnostics/HoodControlTeleOp.kt`: the hood servo alone, left stick Y free over 0–1, dpad fine, Triangle to `HOOD_MAX`, Cross to `HOOD_MIN`); every other op-mode is `@Disabled` while it is finalized (2026-12-16).
AutoTune is a web page, not a Driver Station op-mode. `opmodes/skeletons/` holds `@Disabled` op-modes; keep them disabled unless the
user asks.

No team or season prefix. `"Match"` or `"Diagnostics"` groups. Title Case, no
`TeleOp`/`Auto` suffix. Alliance variants end in the alliance
(`"Far Side RED"`). Class names keep their suffix.

## Things not to do unless explicitly asked

- Don't rename hardware-map strings (`frontLeftMotor`, `pinpoint`, …).
- Don't move files between `java/` and `kotlin/` source roots.
- Don't bump FTC SDK, Pedro, Ivy, Kotlin, AGP, Sloth or Panels versions.
  When asked to, work through **Library workarounds** as part of the bump.
- Don't edit the copied AutoTune procedures; re-copy them from the Quickstart.
- Don't add wrappers, DSLs or aliases over Ivy or Pedro APIs. `logged` is the
  single sanctioned command wrapper; don't grow it into a framework.
- Don't invent game-specific mechanisms or put season code in `core/`.
- Don't enable disabled op-modes, change field dimensions or symmetry, or
  rewrite vision algorithms.

## Workflow

`make deploy` chooses between these two from what changed since the last deploy.

- **Full install** (`make install`): first deploy of a session, and after
  changing dependencies, the manifest, `res/`, or anything
  outside TeamCode.
- **Hot reload** (`make hot`, `./gradlew deploySloth`): ordinary TeamCode
  iteration, including `pedro/Constants.java`.

### Post-match debugging (the AI runs this)

While the user is testing, keep `make watch` running in the background; it pulls and
sums up each run as it ends.

When the user is plugged into the hub and reports a match problem, run
**`make pull-logs 2`**, then
`python3 tools/logs/analyze_wpilog.py --json robot-logs/<file>`, anchor on the stated symptom, and drill into channels with
narrow queries (`--where`, `--stats`, `--from`/`--to`; see
[Logging](LOGGING.md#narrow-queries)). Dump a whole series
(`--json --channel <name,name>`) only when those don't explain it.
The auton run is usually the second pulled file. For "what was it doing":
read `commandFailures`, then the `commandExecutions` overlapping the symptom
time, then `--channel commands/active,driveMode,pose --from <s> --to <s>` around it. State the
coverage: an absent command may simply be unlogged. When a log doesn't
determine the cause, give ranked hypotheses and the one channel or
reproduction that decides it. Times count from the op-mode start (init is
negative); see [Logging](LOGGING.md#post-match-debugging) for the
bundle's fields and the full workflow.

## Running the project

```
JAVA_HOME="/Users/maximilianreich/Library/Java/JavaVirtualMachines/corretto-17.0.13/Contents/Home" \
  ./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
python3 -m unittest tools/logs/test_analyze_wpilog.py tools/logs/test_watch_logs.py tools/blackbox/test_log_viewer.py tools/blackbox/test_traction.py tools/blackbox/test_battery.py tools/blackbox/test_match_video.py
```
