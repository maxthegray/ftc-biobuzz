# Shooter, Shot Test, Match Teleop and Tag Pose Fix — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the flywheel + hood shooter, a shot test op-mode that logs data for the shot model, distance-based shooting, the Match RED/BLUE teleop, and the teleop tag pose fix (later item #110) on top of a turret-encoder placeholder.

**Architecture:** Everything follows the repo's subsystem pattern (`periodic` reads, commands decide, `writeHardware` writes; Ivy commands wrapped in `logged`). Pure math lives in small host-testable objects (`ShotModel`, `vision/TagFix`). The turret encoder doesn't exist yet: `TurretSubsystem.angleRad` is null until `RobotConfig.Turret.ENCODER` is set, and everything that needs the turret angle (the pose fix) refuses cleanly while it is null.

**Tech Stack:** Kotlin, FTC SDK 11.2.1, Ivy 1.1.1 scheduler, Pedro Pathing 3.0.1, Panels `@Configurable`, JUnit host tests with `core/sim` fakes.

**Spec:** this conversation's decisions, recorded below under *Decisions*. Read `AI-GUIDE.md` completely before starting (the repo's `CLAUDE.md` requires it).

## Decisions (the spec)

- Turret: two goBILDA 5-turn Super Speed servos switched to **continuous rotation**, plus a shaft encoder (not fitted yet). Current camera tracking (`TurretSubsystem.track`, `TurretTracker`) stays as is.
- Hardware names follow the user's untracked `opmodes/diagnostics/ShooterTestTeleOp.kt`: turret servos `turretLeft`, `turretRight`; flywheel `shooter_motor`; hood servo `hoodServo` (the Driver Station config's `servo` gets renamed). Leave `ShooterTestTeleOp.kt` untracked and untouched; it drives the turret in position mode and is obsolete once the servos are CR (mention this in the final summary).
- Flywheel: one goBILDA 6000 rpm motor, 28 encoder ticks per output rev, motor-to-flywheel ratio placeholder 1.0.
- Hood: adjustable, **varies with distance in matches**. Servo position range 0.0–0.3 (from the Shooter Test).
- Shot model: distance → (RPM, hood) by linear interpolation over a measured table; empty table until shot data exists.
- Distance input: `GoalSighting.distanceIn` / `TurretSubsystem.goalDistanceIn` (horizontal, turret axis to the CELL's tag-row middle; only when `centred`).
- Pose fix (#110): uses the CELL's fitted tag-row middle (needs ≥2 tags of one CELL, `centred`), never single tags or tag rotations. Needs the turret angle, so it only works once the encoder exists.
- Shooting rule stays: never feed without a camera goal (`turret.onTarget`).

## Global Constraints

- Build and test: `JAVA_HOME="/Users/maximilianreich/Library/Java/JavaVirtualMachines/corretto-17.0.13/Contents/Home" ./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug` must pass after every task.
- Code root: `TeamCode/src/main/kotlin/org/firstinspires/ftc/teamcode/` (written `tc/` below); tests under `TeamCode/src/test/kotlin/org/firstinspires/ftc/teamcode/` (`test/`).
- AI-GUIDE rules: `periodic()` reads, commands decide, `writeHardware()` writes; every command `requiring(this)` and wrapped in `logged(name, …)`; end handlers only make things safe; no priorities; PS5 button names only; tunables are `@Configurable` objects with `@JvmField var`; public read-only scalar state is logged automatically.
- No unnecessary comments; KDoc on public API in the repo's existing style.
- Commits: local only, never push, **no AI attribution lines** (user memory). One commit per task.
- Keep the AI-GUIDE "Currently enabled" op-mode list, `dutchdocs/OPERATIONS.md` install checklist and `dutchdocs/DEVELOPMENT.md` mechanism section in sync with each task.
- Don't touch `ShooterTestTeleOp.kt`. Don't rename existing hardware strings except `RobotConfig.Turret.SERVOS` (`turretServo` → `turretLeft`, `turretRight`), which the user approved.

## Review Focus

1. **Shot model asked outside its table** (too close / too far): expect `null`, and shooting holds the last valid shot rather than spinning to garbage. Tested in Task 1.
2. **Goal not centred** (one tag, Full 3D off): `distanceIn` is null; the shooter keeps its last valid target, or the `ShooterConfig` defaults if it never had one. Tested in Task 3.
3. **Encoder missing** (`ENCODER == null`): `turret.angleRad` is null and Square reports "no turret angle" instead of fixing the pose. Tested in Task 5.
4. **Teleop on an assumed park pose**: no tag fix (manual or automatic) until Triangle is pressed. Tested in Task 5.
5. **Battery sag during spin-up**: the flywheel feedforward is voltage-compensated; NaN battery volts fall back to uncompensated. Tested in Task 1.

---

### Task 1: Shooter subsystem (flywheel + hood) and the shot model

**Files:**
- Modify: `tc/RobotConfig.kt` (add `object Shooter`; set `Turret.SERVOS = listOf("turretLeft", "turretRight")`)
- Modify: `tc/subsystems/ShooterSubsystem.kt` (replace the placeholder; keep `ShotModel` in this file)
- Test: `test/subsystems/ShooterSubsystemTest.kt`, `test/subsystems/ShotModelTest.kt`; update `test/core/logging/AutomaticStateLogTest.kt` (shooter channels)

**Interfaces:**
- Produces:
  - `RobotConfig.Shooter`: `MOTORS = listOf("shooter_motor")`, `HOOD_SERVO = "hoodServo"`, `TICKS_PER_MOTOR_REV = 28.0`, `FLYWHEEL_REVS_PER_MOTOR_REV = 1.0`, `HOOD_MIN = 0.0`, `HOOD_MAX = 0.3`.
  - `class ShooterSubsystem(private val clock: Clock = Clock.SYSTEM, private val batteryVolts: () -> Double = { Double.NaN }) : SubsystemBase("Shooter")`
    - read-only state: `targetRpm: Double` (0 when idle), `rpm: Double` (flywheel, measured), `power: Double`, `hood: Double` (commanded servo position), `atSpeed: Boolean`.
    - `fun spin(shot: () -> Shot?): Command` — logged "Shooter spin"; each tick takes `shot()`; a non-null shot becomes the target (rpm + hood clamped to `HOOD_MIN..HOOD_MAX`); null keeps the previous target; if there has never been one, uses `Shot(ShooterConfig.defaultRpm, ShooterConfig.defaultHood)`. Ends safe: power 0, `targetRpm` 0, hood unchanged.
    - default command: idle (power 0, target 0).
  - `data class Shot(val rpm: Double, val hood: Double)`
  - `object ShotModel { val table: MutableList<ShotPoint>; fun shotFor(distanceIn: Double): Shot? }` with `data class ShotPoint(val distanceIn: Double, val rpm: Double, val hood: Double)`. `table` starts empty. Remove the old `rpmForDistance`.
  - `@Configurable object ShooterConfig`: `kV = 1.0 / 6000.0` (power per flywheel RPM at 12 V), `kS = 0.0`, `kP = 0.0005` (power per RPM of error), `atSpeedRpm = 100.0`, `atSpeedMs = 100.0`, `nominalVolts = 12.0`, `defaultRpm = 3000.0`, `defaultHood = 0.15`.

- [ ] **Step 1: Write the failing tests**

`ShotModelTest`:
- `anEmptyTableHasNoShot`: `ShotModel.shotFor(60.0)` is null.
- `interpolatesBetweenPoints`: table `(40, 2800, 0.10), (80, 3600, 0.20)`; `shotFor(60.0) == Shot(3200.0, 0.15)` (1e-9).
- `exactPointsAndUnsortedTables`: table given out of order still returns `Shot(2800.0, 0.10)` at 40.
- `outsideTheTableIsNull`: `shotFor(39.9)` and `shotFor(80.1)` are null; NaN is null.
- Each test sets and clears `ShotModel.table` (`@After` clears it).

`ShooterSubsystemTest` (pattern: `IntakeSubsystemTest`; `MotorProbe` reports `velocity` in ticks/s, `ServoProbe` for the hood, `FakeClock`, `ConfigSnapshot(ShooterConfig)`):
- `idleByDefault`: default command → power 0, `targetRpm` 0.
- `feedforwardPlusProportional`: spin to `Shot(3000.0, 0.2)`, motor velocity = 2900 rpm in ticks/s, battery 12 V → power = `kV*3000 + kS + kP*100` (with kS = 0: 0.5 + 0.05), hood servo = 0.2.
- `voltageCompensated`: same at 10 V → feedforward part scaled by 12/10 (P part not scaled); NaN volts → uncompensated.
- `powerIsClampedToForwardOnly`: target 0 or measured above target never gives negative power (power in 0..1).
- `nullShotHoldsTheLastTarget` and `noShotEverUsesTheDefaults`.
- `hoodIsClampedToItsRange`: `Shot(3000.0, 0.9)` → servo 0.3.
- `atSpeedNeedsToStayInsideTheBand`: inside `atSpeedRpm` for < `atSpeedMs` → false; after → true; leaving the band → false.
- `faultsAndStopCutPower`.

- [ ] **Step 2: Run tests, expect FAIL** (unresolved `ShooterSubsystem` members / `ShotModel.shotFor`).

- [ ] **Step 3: Implement.** Flywheel motors: `DcMotorEx`, `RUN_WITHOUT_ENCODER` (own control), `FLOAT` zero-power behaviour, all at one power; RPM read in `periodic()` from the first motor's `velocity` → `ticks/s / TICKS_PER_MOTOR_REV * 60 * FLYWHEEL_REVS_PER_MOTOR_REV`. Power = `(kV*target + kS*sign(target)) * nominalVolts/volts + kP*(target - rpm)`, clamped to `0.0..1.0`, and 0 when target is 0. Hood: `Servo`, position written in `writeHardware()`. `health()`: target/actual RPM. Update `AutomaticStateLogTest` expectations for `ShooterSubsystem` (no more `configured`).

- [ ] **Step 4: Run tests, expect PASS** (full build command).

- [ ] **Step 5: Docs + commit.** `DEVELOPMENT.md` mechanisms: replace "Shooter is still an unconfigured skeleton" with the API above; note the hood and the table. Commit: `Build the flywheel and hood shooter and the shot table`.

---

### Task 2: Shot Test op-mode

**Files:**
- Create: `tc/opmodes/diagnostics/ShotTestTeleOp.kt` (`@TeleOp(name = "Shot Test", group = "Diagnostics")`)
- Modify: `AI-GUIDE.md` (enabled list), `dutchdocs/OPERATIONS.md` (install list + a "Shot Test" section after §9)

**Interfaces:**
- Consumes: Task 1 `ShooterSubsystem`, `Shot`; existing `TurretSubsystem.track`, `LimelightSubsystem`, `TransferSubsystem.feed()`, `IntakeSubsystem`, `GoalAim.goal`, `TeleOpBase` (`drive`, `localizer`, `operator`, `robot.recordEvent`).
- Produces: flight-log events `SHOT FIRED distance=<in> rpm=<target> actual=<rpm> hood=<pos> onTarget=<b> atSpeed=<b>`, `SHOT MADE`, `SHOT MISSED` (exact prefixes; the shot model is fitted from these).

- [ ] **Step 1: Implement** (op-modes have no host tests in this repo; the build is the check). Extends `TeleOpBase` with `startsAtFieldPose = false` (driver drives on gamepad1). Registers Limelight, turret (default command = `track` on whichever alliance's goal is visible, as in `TurretTestTeleOp`, turn rate from `drive.velocity.omega`), shooter (constructor `batteryVolts = { robot.hubPower.batteryVolts }`), transfer, intake. Operator (gamepad2):
  - Triangle: toggle the flywheel (`shooter.spin { Shot(testRpm, testHood) }` ↔ idle).
  - Dpad up/down: `testRpm` ±100; R1/L1: ±10. Dpad right/left: `testHood` ±0.005 (clamped to the hood range).
  - Cross: feed one ball = `race(transfer.feed(), waitMs(ShotTestConfig.feedMs))` with `intake.collect()` in parallel; record `SHOT FIRED …` at the press.
  - Circle: record `SHOT MADE`; Square: record `SHOT MISSED`.
  - `@Configurable object ShotTestConfig { feedMs = 400.0 }`, in the same file.
  - Telemetry: distance (`turret.goalDistanceIn`), centred, onTarget, target/actual RPM, hood, atSpeed, shots fired/made/missed counts.

- [ ] **Step 2: Build passes.**

- [ ] **Step 3: Docs + commit.** OPERATIONS section: how to collect data (4–5 distances, several RPM/hood pairs each, mark every shot) and that `make pull-logs` then the events give `(distance, rpm, hood, made)` rows to fill `ShotModel.table`. Commit: `Add the Shot Test op-mode`.

---

### Task 3: Distance-based shooting

**Files:**
- Modify: `tc/subsystems/ShooterSubsystem.kt` (one function), `tc/subsystems/TurretSubsystem.kt` (nothing new expected; use `goalDistanceIn`)
- Test: `test/subsystems/ShooterSubsystemTest.kt`

**Interfaces:**
- Consumes: Task 1 `spin`, `ShotModel.shotFor`; `TurretSubsystem.goalDistanceIn` (NaN when not centred).
- Produces: `fun ShooterSubsystem.forDistance(distanceIn: () -> Double): Command` = `spin { distanceIn().takeIf { it.isFinite() }?.let(ShotModel::shotFor) }` with log name "Shooter for distance"; `fun readyToFire(shooter: ShooterSubsystem, turret: TurretSubsystem): Boolean = shooter.atSpeed && turret.onTarget` (top-level in `ShooterSubsystem.kt`).

- [ ] **Step 1: Failing tests:** `forDistanceFollowsTheTable` (table 40→2800/0.1, 80→3600/0.2; distance 60 → target 3200, hood 0.15); `forDistanceHoldsTheLastShotWhenTheGoalIsNotCentred` (NaN after 60 → target stays 3200); `forDistanceUsesTheDefaultsUntilTheFirstShot` (NaN from the start → `ShooterConfig.defaultRpm/defaultHood`); `readyToFireNeedsBoth`.
- [ ] **Step 2: Run, expect FAIL.**
- [ ] **Step 3: Implement** the two functions.
- [ ] **Step 4: Run, expect PASS.**
- [ ] **Step 5: Commit:** `Shoot by distance from the shot table`.

---

### Task 4: Match teleop (Match RED / Match BLUE)

**Files:**
- Create: `tc/opmodes/MatchTeleOp.kt` (`@TeleOp(name = "Match RED", group = "Match") open class MatchTeleOp : TeleOpBase()`, and `class MatchTeleOpBlue : MatchTeleOp()` overriding only `initialAlliance` = BLUE, named "Match BLUE")
- Modify: `AI-GUIDE.md` (enabled list), `dutchdocs/DEVELOPMENT.md` (button table), `dutchdocs/OPERATIONS.md` (install list)

**Interfaces:**
- Consumes: Tasks 1–3; `GoalAim.goal(alliance, limelight.tags)` (**own alliance only**), `TeleOpBase`.
- Produces: the op-mode only. Task 5 adds Square to it.

- [ ] **Step 1: Implement.** Registers Limelight, turret, shooter, transfer, intake. Turret default: `track(goal = { GoalAim.goal(alliance, limelight.tags) }, …)`. Bindings — driver (gamepad1) keeps `TeleOpBase`'s drive controls; operator (gamepad2):

| Control | Action |
|---|---|
| R1 (hold) | collect: `parallel(intake.collect(), transfer.stage())` |
| L1 (hold) | eject: `parallel(intake.eject(), transfer.reverse())` |
| Triangle | toggle flywheel pre-spin: `shooter.forDistance { turret.goalDistanceIn }` ↔ idle |
| R2 > 0.5 (hold) | shoot: `parallel(shooter.forDistance { turret.goalDistanceIn }, sequential(waitUntil { readyToFire(shooter, turret) }, parallel(transfer.feed(), intake.collect())))` |

  Use `operator.trigger { operator.r2 > 0.5 }.whileTrue(...)` and `operator.button(...).whileTrue(...)`. Telemetry: goal (centred, distance), onTarget, shooter target/actual, readyToFire, `localizer.poseSource`.
- [ ] **Step 2: Build passes.**
- [ ] **Step 3: Docs + commit.** Commit: `Add the Match RED/BLUE teleop`.

---

### Task 5: Turret encoder placeholder and the teleop tag pose fix (#110)

**Files:**
- Modify: `tc/RobotConfig.kt` (`Turret.ENCODER: String? = null`, `Turret.ENCODER_TICKS_PER_TURRET_REV = 8192.0` placeholder, `Turret.ENCODER_REVERSED = false`)
- Modify: `tc/subsystems/TurretSubsystem.kt` (angle read), `tc/subsystems/LocalizerSubsystem.kt` (`PoseSource.TAGS`, health text), `tc/opmodes/MatchTeleOp.kt` (Square + automatic fix), `AI-GUIDE.md` (replace "**Tags are never used for localization.**" with the fix's rules), `dutchdocs/DEVELOPMENT.md`, `dutchdocs/OPERATIONS.md`
- Create: `tc/vision/TagFix.kt`
- Test: `test/vision/TagFixTest.kt`, `test/subsystems/TurretEncoderTest.kt`

**Interfaces:**
- Consumes: `CameraPoint` (`x` right, `y` down, `z` out, inches; `.heightIn`), `GoalSighting.centred`, `RobotConfig.Turret` mount constants (`AXIS_FORWARD_IN`, `LENS_FORWARD_OF_AXIS_IN`, `LENS_HEIGHT_IN`, `CAMERA_PITCH_UP_DEG`), `GoalAim.pivot(alliance)`, `LocalizerSubsystem.setPose`, `poseSource`.
- Produces:
  - `TurretSubsystem(clock: Clock = Clock.SYSTEM, encoderName: String? = RobotConfig.Turret.ENCODER)` (new constructor parameter, so tests can inject an encoder).
  - `TurretSubsystem.angleRad: Double?` — CCW from the robot's front, zero = turret facing forward at INIT (the turret must start every match facing forward); null while `ENCODER == null`. Read in `periodic()` from `DcMotorEx.currentPosition` on the named motor port. `TurretSubsystem.stillForMs: Double` — how long `angleRad` has moved less than 0.5°; 0 when null.
  - `GoalSighting` gains `middle: CameraPoint?` (the fitted row middle; null when not centred) — set in `GoalAim.cellSighting`.
  - `GoalAim.goals(tags: List<TagSighting>): List<Pair<Cell, GoalSighting>>` — every CELL (both alliances) with visible tags; `enum class Cell(val alliance: Alliance, val far: Boolean)` with `RED_FAR(30..33)`, `RED_AUDIENCE(34..37)`, `BLUE_AUDIENCE(38..41)`, `BLUE_FAR(42..45)`. `GoalAim.goal(alliance, tags)` keeps its behaviour, built on `goals`.
  - `object TagFix`:
    - `data class FieldPoint(val x: Double, val y: Double, val heightIn: Double)`; `fun rowMiddle(cell: Cell): FieldPoint` — field position of a raised CELL's tag-row middle: x = `GoalAim.pivot(cell.alliance).x()`, y = field centre ± `RAISED_ROW_FROM_PIVOT_IN` (+ for far), height `RAISED_ROW_HEIGHT_IN`. Constants (placeholders, from the manual geometry; #102 tape-measures them): `RAISED_ROW_FROM_PIVOT_IN = 17.1`, `RAISED_ROW_HEIGHT_IN = 50.5`. Derivation to put in KDoc: raised opening 15.8 in from the pivot at 59.55 in; tag row 7.1874 in along the face towards the field centre and 5.622 in out of the face, face tilted 30°, gives +1.3 in horizontally and −9.0 in vertically.
    - `fun robotPosition(middle: CameraPoint, cell: Cell, headingRad: Double, turretRad: Double): Pair<Double, Double>` — camera → turret (pitch, lens offset) → robot (turret angle, axis offset) → field (heading); returns the robot's field x/y.
    - `fun evaluate(input: TagFix.Input): TagFix.Result` with `Input(goals: List<Pair<Cell, GoalSighting>>, pose: Pose, speedInPerS: Double, turnDegPerS: Double, turretRad: Double?, turretStillMs: Double)` and `sealed` `Result`: `Fix(x, y, cells)` or `Rejected(reason: String)`. Reasons, checked in this order, exact text: `"no turret angle"`, `"robot moving"` (speed ≥ 2 in/s or turn ≥ 10°/s), `"turret moving"` (still < 300 ms), `"no raised tag in view"` (no centred goal whose middle height is within 4 in of `RAISED_ROW_HEIGHT_IN` and horizontal distance ≤ 120 in), `"tags disagree"` (kept positions spread > 3 in from their median). A fix is the median of the kept positions.
  - `LocalizerSubsystem.PoseSource.TAGS`; health no longer warns after a fix.
  - Match teleop: driver **Square** = try for up to 2 s, apply the first `Fix` (`instant { localizer.setPose(Pose(x, y, drive.pose.heading())); localizer.poseSource = TAGS }.requiring(drive)`), record event `POSE FIX x=… y=… from=<cells>`; rumble 2 blips on a fix, 1 on giving up; telemetry shows the last `Rejected.reason`. While `poseSource == ASSUMED_PARK` and Triangle hasn't been pressed this run, Square does nothing and shows `"press Triangle first"`. After Triangle on an assumed park pose, an automatic attempt runs until the first `Fix`, applies it once, then stops. Never in auto, never continuous.

- [ ] **Step 1: Failing tests.**
  `TurretEncoderTest`: `noEncoderMeansNoAngle` (`ENCODER` null → `angleRad` null, `stillForMs` 0); `ticksBecomeRadians` (with a test-only encoder name injected through the constructor `TurretSubsystem(clock, encoderName = "enc")`, 2048 ticks at 8192/rev → π/2; reversed flips sign); `stillTimerResetsOnMotion`.
  `TagFixTest` (build synthetic sightings by placing the robot at a known pose, computing the row middle's camera-space point with the inverse of `robotPosition`):
  - `rowMiddleTable`: RED far middle = (58.0, 70.75 + 17.1, 50.5); BLUE audience = (83.5, 70.75 − 17.1, 50.5).
  - `recoversAKnownPose` for three poses × turret angles (e.g. (40, 30, 90°) turret −30°, (100, 110, 200°) turret 45°, (70, 20, 0°) turret 120°): within 1e-6 in.
  - `rejectsWithoutTurretAngle`, `rejectsWhileMoving` (2.0 in/s exactly is moving), `rejectsWhileTurretSettling` (299 ms), `rejectsLoweredCell` (middle 8 in too low), `rejectsFarTags` (121 in), `rejectsDisagreement` (two cells 4 in apart), `acceptsAgreement` (two cells 2 in apart → median).
  - Teleop gating (pure function `TagFix.allowed(poseSource, trianglePressed): String?` returning `"press Triangle first"` or null): `assumedParkNeedsTriangle`, `autoHandoffDoesNot`.
- [ ] **Step 2: Run, expect FAIL.**
- [ ] **Step 3: Implement** in the order: encoder read → `GoalSighting.middle` + `GoalAim.goals`/`Cell` → `TagFix` → `PoseSource.TAGS` → Match teleop wiring. `GoalAim.goal` tests must still pass unchanged.
- [ ] **Step 4: Run, expect PASS** (full build).
- [ ] **Step 5: Docs + commit.** AI-GUIDE vision bullet: tags fix x/y only in teleop, on Square or once after Triangle on an assumed park, from the fitted row middle with the encoder's turret angle; never in auto, never continuous, heading stays on the Pinpoint. OPERATIONS: the encoder placeholder (`ENCODER` name, ticks per turret rev, turret must face forward at INIT) and the #113 robot check. Commit: `Add the turret encoder placeholder and the teleop tag pose fix`.

---

## After all tasks

- Run the Python and viewer suites too: `python3 -m unittest tools/logs/test_analyze_wpilog.py tools/maxscope/test_log_viewer.py tools/maxscope/test_traction.py tools/maxscope/test_battery.py` and `node --test tools/maxscope/viewer/core.test.mjs`.
- Later list (`later` CLI, from the repo): note on #28 (shooter code done; wiring + gains on the robot left), #48 (Shot Test written), #33 (Match teleop written; layout above), #110 (code done; needs encoder name/ticks and #102/#112/#113). Close none of them; each still needs the robot.
