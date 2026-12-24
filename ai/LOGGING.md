# Logging

Logging is automatic. Students expose public read-only subsystem state and use
logged command factories and autonomous steps; Robot owns recording, timing,
events, hub power and command history. Ivy remains the only scheduler.

## Compatibility rules

- Never rename a channel read by `tools/`: lookups use exact names and a rename
  silently empties graphs or removes fault flags. Preserve explicit channel
  layouts for drive, localizer and Limelight.
- Never remove, bypass or weaken `logged(...)`. It implements command fault
  containment: only the failing command ends, its requirements receive
  `onCommandFault()`, and a parent sequential continues to its next step.
  Keep wrappers in subsystem factories and around autonomous steps; preserve
  `LoggedCommand` exception handling in `core/logging/CommandHistory.kt`.

### Tool lookup contract

Audited against `tools/logs` and `tools/blackbox` (Python plus viewer JavaScript).
Alongside arbitrary channels users select, built-in lookups depend on:

- `Drive/motors/power`, `Drive/motors/velocityTps`, and
  `Drive/motors/<leftFront|rightFront|leftRear|rightRear>/currentAmps`;
  `Drive/odometryFallback` and `Localizer/faulted`.
- Any subsystem's `connected` channel (`Limelight/connected`).
- `hubs/control/currentAmps`,
  `hubs/control/volts`; `pose`, `velocity`, `driveMode`, `battery`,
  `gamepad1/axes`, `gamepad1/buttons`, `gamepad2/axes`, `gamepad2/buttons`.
- `follow/translationalErrorIn`, `follow/headingErrorRad`, `loop/totalNanos`,
  `loop/windowMaxTotalNanos`, `loop/windowMax/<phase>Nanos`;
  `events`, `commands/events`, `commands/active`, `commands/lost`.
- `Shooter/rpm`, `Shooter/targetRpm`, `Transfer/velocityTps`, `Transfer/apertureOpen`
  (`Transfer/blockerOpen` before 2026-12-21):
  Black Box's Shooter preset.
- Older logs: `loop/<phase>Nanos`, `commands/running`, `Hive/RED/state`, `Hive/BLUE/state`.
  `BlackBox/traction/*` and `BlackBox/battery/*` are
  derived by tools, rather than emitted by the robot.

The analyzer and viewer anchor on the exact `start` event, and the viewer on
exact `stop`; the viewer also recognizes the `LOOP OVERRUN` prefix. Fault classification searches for
`FAULT`, `CRASH`, `FAIL`/`FAILED`/`FAILURE`, `LOST`, `INCOMPLETE`, `DISABLED`
and `OVERRUN`. Keep the robot's `LOCALIZER FAULT`, `COMMAND FAULT`,
`SUBSYSTEM FAULT`, `TELEMETRY FAULT`, `LOOP CRASHED`, `LOOP OVERRUN`,
`SUBSYSTEM LOGGING DISABLED` and `HISTORY INCOMPLETE` messages unchanged.
Older logs also carry `HIVE TIP` and `ballVision` settings events.

## Flight recorder and WPILOG channels

`FlightRecorder` writes `/sdcard/FIRST/logs/<OpMode>-<timestamp>-<n>.wpilog`
(30 files kept). Channels (sampled at ≤ 100 Hz unless noted; every loop while `robot.logEveryLoop`, which Shot Tuning sets during a burst):

| Channel | Type | Meaning |
|---|---|---|
| `Field/Robot` | `struct:Pose2d` | Pose in the FTC field frame for AdvantageScope's 2D field: metres about the centre, axes and heading turned a quarter turn (display only) |
| `pose` | `double[]` | `[x in, y in, heading rad]`, raw Pedro frame |
| `velocity` | `double[]` | `[vx in/s, vy in/s, omega rad/s]`, field frame |
| `driveMode` | string | `IDLE`, `TELEOP`, `FOLLOWING`, `HOLDING`, `ROBOT_CENTRIC_FALLBACK` |
| `follow/translationalErrorIn`, `follow/headingErrorRad` | double | Foresight errors, only while following/holding |
| `gamepad1/axes`, `gamepad2/axes` | `double[]` | `[lx, ly(+up), rx, ry(+up), L2, R2]` after deadband |
| `gamepad1/buttons`, `gamepad2/buttons` | int64 | bits: Cross Circle Square Triangle L1 R1 up down left right Options Create L3 R3 Touchpad |
| `battery` | double | volts: the Control Hub's input voltage from `Robot.hubPower` |
| `loop/hz` | double | loops per second: 1 / `loop/totalNanos`, 0 on the first loop; logs before 2026-12-22 don't have it |
| `loop/totalNanos`, `loop/windowMaxTotalNanos`, `loop/windowMax/<phase>Nanos` | int64 | this loop's time, and the longest loop and longest run of each phase since the last sample. Phases are logged as peaks only |
| `<Subsystem>/loop/periodicNanos`, `<Subsystem>/loop/writeHardwareNanos`, `loop/hubPowerNanos` | int64 | each subsystem's read and write time, and the hub current/voltage sample. Before 2026-12-23 a hub's bulk read was charged to the first subsystem that read it that loop |
| `loop/bulkRead/<hub>Nanos` | int64 | each hub's bulk read (`<hub>` as in `hubs/<hub>`), done once per loop ahead of the subsystems' reads, so it is in no subsystem's time; part of the periodic phase |
| `Drive/loop/pinpointNanos` | int64 | the Pinpoint's I²C read inside `follower.update()`, so part of `Drive/loop/writeHardwareNanos`; 0 in the robot-centric fallback, which doesn't read it |
| `<Subsystem>/…` | any | `SubsystemBase.logState` channels |
| `Drive/motors/power`, `Drive/motors/velocityTps` | `double[]` | every tick, `[leftFront, rightFront, leftRear, rightRear]` (Pedro's mixer order): the power Pedro commanded (0 once the drivetrain stops) and the encoder velocity in ticks/s from the bulk read |
| `Drive/motors/<wheel>/currentAmps` | double | one motor sampled every 200 ms round-robin (each every 800 ms), logged once at the next sample; `getCurrent` is a real Lynx transaction |
| `hubs/<hub>/currentAmps`, `hubs/<hub>/volts` | double | `<hub>` is `control` or `expansion<address>`: each hub's input current and voltage, read back to back by `Robot.hubPower`, one hub every 50 ms round-robin, logged once at the next sample; a 0 V reading (the hub after stop) is dropped. Counts everything the hub powers; Black Box's battery analysis uses it. The Control Hub's voltage also feeds `battery` |
| `Transfer/velocityTps` | double | feeder motor's measured velocity, encoder ticks/s |
| `Intake/velocityTps` | double | intake motor's measured velocity, encoder ticks/s |
| `Transfer/shot` | string | the shot under way: `normal`, `kingshot` or `forced` (fed at its time limit); empty between shots |
| `Transfer/waitingOn` | string | why that shot isn't feeding, in the words of the `BURST` lines below (`robot moving, turret`); empty when nothing holds it. After it has fed, `turret` means a swing paused the feed |
| `Transfer/skipping` | string | for a `kingshot` or `forced` shot, what a normal shot would still wait on; empty from when a normal one would have fed. Black Box rebuilds these three for logs from before 2026-12-22 |
| `Transfer/aperturePosition` | double | the **commanded** servo position; the aperture has no position feedback |
| `Limelight/tags/id`, `tags/txDegrees`, `tags/tyDegrees` | `double[]` | every AprilTag in the latest fresh result (empty when stale) |
| `Limelight/tags/xInches`, `tags/yInches`, `tags/zInches` | `double[]` | each tag's centre from the Full 3D solve, camera space (+x right, +y down, +z out); NaN without Full 3D |
| `Limelight/tags/diagonalDeg` | `double[]` | each tag's corner 0 → 2 diagonal in the image, degrees (image y down); far from `GoalAimConfig.uprightDiagonalDeg` means upside down (a lowered CELL) |
| `Limelight/frameAgeMs`, `Limelight/frameIntervalMs` | double | age of the latest frame's image (capture + processing latency + time since it arrived; NaN when stale) and the time between the last two new frames |
| `Turret/config/<name>` | double | the `TurretConfig` calibration in use (forwardPosition, degPerPosition, maxTurretDegPerS, servoLagMs, cameraDeadbandDeg, goalStillDegPerS, leadEnabled, leadMs, maxLeadDeg, encoderReversed) and `encoderFullScaleVolts` (`RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS`), so a log shows what Panels had set |
| `Turret/targetDeg`, `Turret/angleDeg`, `Turret/servoPosition` | double | commanded angle (CCW from the robot's front, includes `leadDeg`), the real angle the aim uses (`measuredDeg`, or the servo model without a working encoder), and the first servo's commanded position |
| `Turret/encoderVolts`, `Turret/encoderRawDeg`, `Turret/measuredDeg` | double | the ELC encoder's analog voltage, that voltage as the encoder's own 0–360° (over `encoderFullScaleVolts`), and the turret angle: `targetDeg` at the last stop plus the encoder's turn since; NaN without an encoder and until the first stop (it keeps going through an `encoderFault`). A sweep's `encoderVolts` peak just before the wrap is the real full-scale voltage |
| `Turret/offAimDeg`, `Turret/nearAim` | double, boolean | how far the turret is off where it should point, goal known or not (NaN while zeroing), and whether that is within `TurretConfig.maxShotOffDeg`; while `nearAim` is false the aperture stays shut |
| `Turret/stopErrorDeg` | double | at the turret's last stop, `measuredDeg` minus `targetDeg` before the measured angle took the target; over 3° the servos didn't land where told or the encoder slipped. NaN before the second stop |
| `Turret/trimDeg` | double | added to `targetDeg` in the servo command so the encoder reaches the target (drag and backlash); 0 when `trimEnabled` is off |
| `Shooter/smoothedRpm` | double | `rpm` smoothed over `rpmSmoothingMs`; `atSpeed` compares it to the target |
| `Turret/encoderFault` | boolean | whether the turret isn't following (possible jam; clears when the encoder moves) |
| `Turret/goalTxDeg`, `Turret/goalAngleDeg`, `Turret/aimErrorDeg` | double | the camera's tx, the goal's angle after the image-delay correction, and goal minus `angleDeg`; NaN without a goal |
| `Turret/goalRateDegPerS` | double | how fast the goal's field direction moves as the camera sees it (robot heading taken out), smoothed |
| `Turret/leadDeg` | double | how far ahead of the aim the servos are sent because the goal is moving, degrees CCW (at most ±`maxLeadDeg`; 0 in `MANUAL` and when not tracking). `targetDeg` − `leadDeg` is the aim; `aimErrorDeg` and `onTarget` ignore the lead |
| `Turret/aimMode` | string | `MANUAL` (operator stick) / `CAMERA` / `HOLD` / `NONE` |
| `events` | string | explicit events with their own timestamps (not sampled); strictly increasing, a same-microsecond event moves 1 µs later |
| `commands/events` | string | lifecycle records of `logged` commands, own timestamps, strictly increasing (see below) |
| `commands/active` | string | traced executions open after each record, `#id name` per line, `(suspended)` suffix |
| `commands/lost` | int64 | records dropped from the bounded queue; 0 at open, rewritten when it grows |

Subsystem state logging is automatic: public read-only scalar getters declared on
the subsystem class become property-name channels. Double, Float, Int, Long,
Boolean, String and enum getters are supported; enums use their names and nulls
are skipped. Private, internal, inherited, static, synthetic and publicly
writable state is excluded. Discovery uses cached Java reflection, without
kotlin-reflect. `getPower` becomes `power`, and `isReady` becomes `ready`.
Every matching getter runs up to 100 times a second, so keep them cheap. A
getter that throws an Exception is dropped for the rest of the op-mode and
recorded once as `SUBSYSTEM LOGGING DISABLED: <Subsystem>/<channel>: …`; the
other getters keep logging. An Error disables all of that subsystem's channels
(the recorder's `logState` policy below); the loop keeps running either way.
Override `logState(log)` only for arrays or specific channel names;
an override replaces the automatic logging. Record events with `Events.record("text")`. `put` also takes a `DoubleArray` for one row of
parallel values (a per-frame detection list); its length may change per tick,
and it is written immediately, so a cached array can be passed again.

Failure isolation: an I/O failure disables the recorder for the run; a
non-I/O exception in one subsystem's `logState` disables that subsystem's
channels and records why; anything else escaping the recorder closes it. The
loop keeps running.

### Command history

```kotlin
fun raise(): Command = logged("Lift raise", Command.build().requiring(this).setDone { atTop })
drive.followCommand(path, name = "Drive to bar")   // drive factories are already logged
```

- `logged` returns a `LoggedCommand` that forwards requirements, priority, the
  three behaviours and normal return values to the wrapped command. Exceptions
  are contained by the command fault policy; Errors still propagate. Schedule, cancel, bind and compare **the returned instance**;
  Ivy never sees the inner one. `logged` on a logged command renames it.
  `SubsystemBase.defaultCommand` takes any `Command` and sets CANCEL on the
  builder inside a `LoggedCommand`.
- Records: `START #id name`, `FINISH` (its `done` returned true, not
  arrival), `INTERRUPT`, `SUSPEND`/`RESUME` (Ivy's SUSPEND behaviour; resume is
  seen at the next `execute`), `FAIL #id name in <start|execute|done|end>:
  <Exception>: <message>`, `FAIL #- name …` when a command threw outside a traced
  run, and `ABORT #id name: command fault | op-mode stop | restarted without an
  end` for runs Ivy dropped without `end`.
- Ivy quirks handled: `end` without `start` and a second `end` record nothing;
  `loop`/`repeat` restarting the same instance is a new id; `Scheduler.reset`
  skips `end`, so `Robot` closes open runs with ABORT **after** subsystems are
  halted (fault policy) or stopped (op-mode stop). ABORT never calls command
  code.
- `CommandHistory` is static like Ivy's scheduler and reset by every `Robot`.
  Its open runs (≤ 64) are the truth; each change is timestamped on the robot
  clock and queued (≤ 512) with the resulting active set, then written by the
  recorder each loop and at close. Overflow and tracing errors increment
  `lost` and write `HISTORY INCOMPLETE: N command records lost`; the command
  itself is unaffected by tracing failures. Command exceptions follow the
  fault policy above.
- **Coverage is instrumented commands only.** A logged group does not expose
  unlogged children. There are no blocked-schedule events and no interruption
  causes: Ivy's public API does not reveal them. Never describe
  `commands/events` as a complete command history.
- Instrumented today: the five drive factories (default names `Drive
  teleop`, `Drive follow`, `Drive hold`, `Drive turn`, `Drive robot-centric
  fallback`), TeleOpBase's default `Drive teleop`, `Drive robot-centric
  fallback` and `Reset heading`,
  Example Auto's routine and steps. Instrument new mechanism commands and autonomous steps the same way;
  don't wrap trivial `instant`s or marker internals.
- `#id` numbers each run from 1 per op-mode, so two runs of the same command,
  or two commands with the same name, stay apart.
- **FINISH means the command's own `done` returned true**, not that the robot
  arrived: a hold that timed out, or a path at its parametric end, also
  finishes. Check pose and `follow/*` for arrival.
- **FAIL** is the command whose `start`, `execute`, `done` or `end` threw; a
  parent sequential continues after that child ends. **ABORT** is
  bookkeeping for commands that were still running when the fault policy or
  the op-mode stop cleared Ivy: they did not fail, and their end handlers did
  not run.
- Nothing records why a command was interrupted (driver takeover, a group's
  timeout, cancel) or that a schedule was rejected: Ivy doesn't say. Read the
  surrounding records and `events`.

## Events

`Events` is static like Ivy's Scheduler and CommandHistory. Robot resets its
sink at construction, wires it when the recorder opens, and clears it at close
or stop. `Robot.recordEvent` delegates to `Events.record`. Tests without a Robot
can set the internal sink and reset it in setup/teardown. Event text is a tool
interface: preserve parsed prefixes such as `LOCALIZER FAULT`, `LOOP OVERRUN`
and `TELEMETRY FAULT` verbatim.

### Shots

`Burst` logs every shot it starts (teleop and autos). Black Box's Events → **Shots** shows
these lines and the `MADE`/`HIGH`/`LOW` marks, matching `BURST <n>` and `MADE <n>`:

```
BURST 12 distance=44.2 rpm=2186 target=2170 hood=0.056 aimError=-0.73 source=camera waited=1.9s (turret 1.6s, flywheel fast 0.3s)
BURST 12 done: fed 1.2s, aim off up to 4.1°, rpm down to 2010
BURST 13 distance=51.0 rpm=2230 target=2227 hood=0.056 aimError=5.10 source=camera override waited=2.0s (turret 1.9s) presses=4, kingshot after 1.9s
BURST 14 not fed: never ready to fire, waited=4.0s (no goal 4.0s)
```

- The first line is written as the feed starts. The reasons are how long each
  condition was unmet, longest first: `turret`, `flywheel slow`, `flywheel fast`,
  `robot moving`, `no goal`, `goal not centred`, `pose unknown`, `outside shoot zones`
  (a press out there logs `BURST refused: outside the shoot zones` instead). Two at once both
  count, so they can add up to more than the wait. An override waits only for
  the flywheel and a turret far off its aim.
- `done` covers the feed only (`cut off` if something stopped it): the furthest
  `aimErrorDeg` and the lowest `rpm`. Whether the balls went in isn't measured;
  `robot-logs/shots.json` has it for matches read off a video (format in `viewer/shots.mjs`).
- `presses` counts the shoot buttons pressed while it waited, on either gamepad;
  the wait is from the first. `kingshot after`: when gamepad2 R2 turned a normal
  shot into an override (`commands/events` still calls it `Burst`). Presses that
  do nothing (while it feeds, or a normal one while an override waits) aren't counted.
- `BURST <n> cancelled after 0.6s (turret 0.6s)`: another command replaced it before it fed.
- A burst still running when the op-mode stops logs no last line: Ivy's reset
  skips `end`.
- Before 2026-12-22 only the first line (without `waited`) and `not fed` existed.
  Shot Tuning has its own burst lines.

## Hub power sampling

`Robot.hubPower` reads one hub every 50 ms, round-robin, current and voltage
back to back. The Control Hub voltage supplies `battery` and drive voltage
compensation. Each sample is logged once; 0 V after stop is dropped.
`hubs/<hub>/currentAmps` includes everything powered by that hub, while drive
motor current uses a separate 200 ms round-robin (800 ms per motor).
Black Box's battery analysis uses hub samples; traction uses drive power,
encoder velocity and motor current. These slow Lynx transactions stay out
of student code.

## Review a WPILOG in Black Box

Run `make viewer` and open `http://127.0.0.1:8008`. Choose an already-pulled
run or **Open WPILOG** to inspect another file. Field playback, graphs,
commands, events and gamepads share one time cursor. The field reads raw
Pedro `pose` in inches/radians: origin at the audience-left corner, +X right,
+Y away, heading counterclockwise. No AdvantageScope coordinate conversion
is needed. Robot logging remains compatible with both viewers.

Black Box runs locally with Python 3.10+ and no extra dependencies.
`make export MATCH="Playoff 3"` writes a labelled match to one read-only HTML file in
`robot-logs/shared/`, for someone without this repo.
See [Black Box](../tools/blackbox/README.md) for controls, limits and tests.

## Download a WPILOG and open it in AdvantageScope

1. Connect to the Control Hub over USB or join its Wi-Fi.
2. `make pull-logs 2` pulls the newest match's logs into `robot-logs/`;
   `make pull-logs` copies all of them. `make viewer` summarizes them.
3. Open the `.wpilog` in AdvantageScope (File → Open Log).
4. **2D field:** drag `Field/Robot` onto a 2D Field tab with an FTC field
   (default *Center/Rotated* coordinates). It is already in the FTC frame:
   Pedro's (0, 0) draws at the bottom-left corner as seen from the audience,
   and heading 0 points right along the audience wall. Don't drag `pose`:
   AdvantageScope reads its inches as metres. **Graphs:** use `pose` (inches),
   `velocity`, `driveMode`, `follow/translationalErrorIn`, `battery`,
   `loop/totalNanos`, and your subsystem channels. `events` is the timeline.
5. **What was the robot trying to do?** Open `commands/events` in a table
   (or drag it onto a line graph) next to `driveMode`, `pose` and motor
   channels, and scrub to the moment in question; `commands/active` shows
   every traced command running then. Black Box (`make viewer`) lists each execution
   with start, end and outcome, and failures first.

## Post-match debugging

`robot-logs/labels.json`, when there is one, holds what the team labelled in Black Box:
which logs belong to which match, with notes on what happened. Read it before judging a run.
`robot-logs/shots.json` holds which balls went in, by log and burst, for the matches read off
video with the `match-shots` skill; a burst it doesn't list is unknown, not a miss.

For HIVE tips use what Black Box works out from `Limelight/tags/*` (`analyze` in
`tools/blackbox/hive.py`), in teleop too, not the autos' `HIVE TIP` events and
`Hive/<RED|BLUE>/state`, which only change at their tip checks.

`make pull-logs [N]` pulls the newest N (default all 30 the hub keeps);
`make watch` (`tools/logs/watch_logs.py`) stays connected and, when a log stops growing,
pulls it and prints a few lines with Black Box's problems (logs already on the hub are left alone);
`make viewer` opens Black Box; `python3 tools/logs/analyze_wpilog.py --json`
emits the JSON bundle (default: newest log under `robot-logs/`). It reports `commandHistoryCoverage`:
`"all scheduled"` (pre-Ivy logs, `commands/running`), `"none"` (Ivy logs before
command tracing) or `"instrumented"` (current logs, `logged` commands only,
with `commandExecutions`, `commandFailures`, `commandActive` and
`commandHistoryIntact`/`commandHistoryLostRecords`). All its times, like Black Box's, count from the
op-mode start (`clock`, `opModeStartLogSec`; init is negative), so a time the user reads off
Black Box matches the bundle. With no file the analyzer reads the newest log,
usually the TeleOp; for an auton problem pass the auto's log
(`robot-logs/*Auto*.wpilog`) explicitly. A loop crash's stack trace is in
`events`. When a log doesn't determine the cause, give ranked hypotheses and
the one channel or reproduction that decides it.

### Narrow queries

These print only the answer, as one line of JSON, in Black Box's times:

```sh
python3 tools/logs/analyze_wpilog.py --where 'battery<11' --where 'Shooter/atSpeed=false' <log>
python3 tools/logs/analyze_wpilog.py --channel battery,Turret/aimErrorDeg --stats <log>
python3 tools/logs/analyze_wpilog.py --channel 'pose[0],driveMode' --from 20 --to 25 <log>
```

- `--where` returns the periods when every condition held (`< <= > >= = !=`;
  booleans and strings take `=` and `!=`). NaN never matches. A number holds
  until its next sample, at most 1 s (2.5 s for `currentAmps`); a string holds
  until it changes.
- `--stats` gives count, NaN count, min, mean, median and max over the samples.
- `--from`/`--to` limit `--channel`, `--stats` and `--where`.
- `name[i]` picks one element of an array channel.

### Assistant workflow

While the user is testing with the hub connected, keep `make watch` running in the
background: it prints each run as it ends, with the path of the pulled log. The user
starts and stops op-modes; deploy only when they say the robot is stopped.

When the user is plugged into the hub and reports a match problem, run
**`make pull-logs 2`**, then
`python3 tools/logs/analyze_wpilog.py --json robot-logs/<file>`, anchor on the stated symptom, and drill into channels with
[narrow queries](#narrow-queries). Dump a whole series
(`--json --channel <name,name>`) only when those don't explain it.
The auton run is usually the second pulled file. For "what was it doing":
read `commandFailures`, then the `commandExecutions` overlapping the symptom
time, then `--channel commands/active,driveMode,pose --from <s> --to <s>` around it. State the
coverage: an absent command may simply be unlogged.

### Watching the robot on AdvantageScope's 2D field

Drag **`Field/Robot`** onto the 2D Field tab and pick an FTC field; its default
coordinate system (**Center/Rotated**) is the one the channel is written for.
`Field/Robot` is a WPILib `Pose2d` struct in the FTC field frame: metres about
the field centre, a quarter turn from Pedro's axes
(`WpiStruct` in `core/logging/WpiLog.kt`). Graph `pose` (raw Pedro inches)
when comparing against `Constants.java`; never put `pose` on the field, where
its inches are read as metres.

**Which way is which.** Pedro's frame is fixed by the audience: (0, 0) is the
corner on the audience's left, +X runs right along the audience wall, +Y runs
away from the audience. The FTC frame is fixed by the red wall: +Y points from
the red wall to the blue wall, and AdvantageScope draws it with the audience
at the bottom of the screen. In BIOBUZZ the red wall is on the audience's left
(the alliances are swapped from the usual layout), so the two frames differ by
one quarter turn counter-clockwise. With the usual layout (red on the right)
it is clockwise: change `WpiStruct` when the game launches, along with
`Alliance.mirror`. On screen a BIOBUZZ log shows Pedro (0, 0) at the bottom-left
corner and heading 0 pointing right; before this rotation existed the robot
drew at the top-left facing down.

**Verify the axes once on a real field.** Park the robot in Pedro's origin
corner (audience side, red side in BIOBUZZ) facing along the audience wall,
start a teleop, drive one tile forward. The drawn robot must sit in the
bottom-left corner pointing right and move right. A quarter-turn error means
the turn in `WpiStruct` is wrong for this field; anything else is the
localizer. The rotation is display only — autonomous start poses, paths and
`Alliance` stay in Pedro's frame and need no change when it changes.

### Flight recorder validation

Three separate levels; passing one says nothing about the next.

1. **Decoder (host, automated).** `FlightRecorderDriveIntegrationTest` runs
   teleop, a path, a driver takeover, a command fault, an explicit event, pose
   and heading changes and shutdown through the real `Robot`, Ivy and Pedro
   drive, decodes the WPILOG, and checks every `Field/Robot` sample against
   `(-(y − c) · 0.0254, (x − c) · 0.0254, heading + π/2)` of its `pose` sample
   (`c = FIELD_CENTRE_INCHES` for BIOBUZZ), the
   last sample against the last real pose, event order and the channel set,
   and the command history of that session: exact `commands/events` order and
   ids, strictly increasing timestamps aligned with `driveMode` and the
   `COMMAND FAULT` event, the active set during the nested route and the
   takeover, and nothing active or lost at the end. `CommandHistoryTest` covers
   the Ivy lifecycle cases (cancel before start, deadline double end, suspend,
   repeat, identical names, faults, stop, bounded loss, recorder failure).
   To keep that log, run the test with an output directory outside the repo
   (`--rerun`, because Gradle does not see the variable change):

   ```sh
   WPILOG_SAMPLE_DIR=../biobuzz-command-history-validation ./gradlew :TeamCode:testDebugUnitTest \
     --tests '*FlightRecorderDriveIntegrationTest' --rerun
   python3 tools/logs/analyze_wpilog.py ../biobuzz-command-history-validation/IntegrationSample.wpilog
   ```
2. **AdvantageScope GUI (manual).** Open `IntegrationSample.wpilog` in
   AdvantageScope (File → Open Log). Expected:
   - The sidebar lists `Field/Robot` with `translation`/`rotation` children,
     `pose`, `driveMode`, `events`, `follow/*`, `gamepad1/*`, `loop/*`,
     `Drive/*`, `Localizer/*`.
   - Add a **2D Field** tab, pick an FTC field, keep **Center/Rotated**, and
     drag `Field/Robot` on. Scrub the timeline (values are the FTC frame,
     BIOBUZZ quarter turn applied): the robot starts at (0.41, −1.63) m
     facing 90° (Pedro (8, 56) in), near the left wall below the centre
     line with the arrow pointing right; moves to (0.38, −1.32) m; turns to
     120° at (0.56, −1.07) m; and ends at (0.81, 0.46) m facing 180°
     (Pedro (90, 40) in). It does not jump to the field centre at the end.
   - A **Line Graph** of `driveMode` and the `events` list show TELEOP →
     FOLLOWING → TELEOP → IDLE → TELEOP and the four events `init
     IntegrationTest`, `COMMAND FAULT: …`, `marker`, `stop` in that order.
   - Add a **Table** tab with `commands/events`, `commands/active` and
     `driveMode`. Fourteen `commands/events` rows, none missing: `START #1
     Driver sticks` at 0.010 s; `INTERRUPT #1`, `START #2 Route`, `START #3
     Follow line` at 0.040 s (the first FOLLOWING row); `INTERRUPT #3`,
     `INTERRUPT #2 Route`, `START #4 Driver takeover` at 0.080 s; `INTERRUPT
     #4`, `START #5 Driver sticks` at 0.090 s; `INTERRUPT #5`, `START #6
     Faulty step`, `FAIL #6 Faulty step in execute: IllegalStateException:
     boom` at 0.100 s (with `COMMAND FAULT` in `events`); `START #7 Driver
     sticks` at 0.110 s; `ABORT #7 Driver sticks: op-mode stop` at 0.120 s.
     `commands/active` reads `#2 Route` / `#3 Follow line` while following,
     `#4 Driver takeover` during the takeover, and is empty at the end;
     `commands/lost` is 0.
3. **Hardware (manual).** Park the robot at a known field pose, init an
   op-mode, drive one tile forward and turn 90°, stop, pull the log, and
   confirm the 2D field shows the same start, direction and end (see "Verify
   the axes" above). In Drive Only, press Triangle while driving and confirm
   `commands/events` shows `START … Reset heading` and its `FINISH`.

### Symptom triage

| Symptom | First evidence to check |
|---|---|
| Op-mode stopped | Driver Station exception, `LOOP CRASHED` event, loop phase maxima, minimum battery |
| A mechanism stopped / auto skipped a step | `COMMAND FAULT` or `SUBSYSTEM FAULT` event and the Health counts; the `FAIL` record in `commands/events` names the traced command and phase |
| All mechanisms twitched off / auto stopped mid-routine | `COMMAND FAULT: … (commands cleared, subsystems halted)`: something threw outside every `logged()` step |
| Auto did the wrong step / stopped early | `commands/events` and `commands/active` around the moment (only `logged` steps appear); FINISH of a hold may be its timeout |
| Path "finished" short of the target | `follow/translationalErrorIn` at the end; follow ends at the parametric end, add `holdCommand` |
| Auton wrong only on BLUE | Headings not through `Alliance.mirror`, or `PoseFactory.mirrorX` used (it reflects; this season rotates) |
| Paths refuse to start | `ROBOT_CENTRIC_FALLBACK` after a localizer fault |
| Auton drifted | `follow/translationalErrorIn`: small error means localization; large means following |
| Sudden pose jump | `pose` and `velocity` around the jump; `Localizer/faulted`, `Localizer/fault` and `LOCALIZER FAULT` events |
| Field-centric wrong | `TELEOP POSE` event and `Localizer/poseSource`: ASSUMED_PARK means auto handed nothing over (`NO POSE HANDOFF` in its log: stopped while still driving); square up facing away from the wall and press Triangle |
| Driving robot-centric unexpectedly | `LOCALIZER FAULT` event, `Drive/odometryFallback` |
| Loop rate collapsed | Phase maxima: `writeHardware` usually Pinpoint, `telemetry` Panels, `periodic` season I/O |
| Tuned config reverted | Registration, public primitive `@JvmField`, config schema |
| Pinpoint unhealthy | Init Health status (`waiting for start pose` = pose write not landing), I²C cable, robot still at power-up (IMU calibration) |
| Tag diagnostic shows nothing | Limelight health (`disconnected` / `no fresh result`), `Limelight/tags/id`, pipeline 0 is AprilTags with the right family and ID filter |

- Repeated `LOOP OVERRUN` events matter; one at init/stop is usually warm-up.
- Swap a battery below 12.0 V resting. Normal operation should not sag below ~10 V.

## Hardware recording checklist

Hardware checks remain unverified.

- [ ] `IntegrationSample.wpilog` passes the AdvantageScope GUI checks under
      "Flight recorder validation".
- [ ] A 2-minute teleop log opens in AdvantageScope; `Field/Robot` draws the
      robot in the right place and orientation on the FTC field, starting from
      a known parked pose (axis check above: Pedro's origin corner draws
      bottom-left, heading 0 points right).
- [ ] `pose`, `velocity`, `driveMode`, `follow/*`, `battery`, `gamepad1/*`,
      `loop/*`, `Drive/*`, `Localizer/*` and season subsystem channels plot
      with sensible values; events line up with what happened.
- [ ] `make pull-logs 2` pulls the newest Auto + TeleOp logs and Black Box summarises them.
- [ ] A teleop log with a driver takeover shows `Drive teleop` interrupted and
      resumed in `commands/events`, `commands/lost` stays 0, and the analyzer
      reports `instrumented commands only`.
- [ ] Log size stays bounded (a host test run wrote ~24 kB/s at 50 Hz) and the file is intact
      after stopping normally and after a battery pull.
- [ ] Pose handoff drill ([Operations](OPERATIONS.md), step 4): teleop after Red Auto starts
      at the parked pose (`TELEOP POSE: … from auto`); a second teleop assumes the park pose.
- [ ] The last `Field/Robot` sample of a stopped log is where the robot
      actually stopped, not the field origin.
