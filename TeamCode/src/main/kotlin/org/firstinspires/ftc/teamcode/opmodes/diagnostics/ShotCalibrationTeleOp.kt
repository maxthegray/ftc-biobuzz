package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import java.util.Locale
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase
import org.firstinspires.ftc.teamcode.opmodes.feedWhile
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * Shooter and feeder testing, and shot data to fit `shotRpm` and `shotHood`.
 *
 * Operator (gamepad2), the shooter:
 *  - **Left stick X**: turn the turret.
 *  - **Cross**: camera tracking on / off (off at start; the stick overrides it
 *    while held). Off, the turret stays put relative to the robot.
 *  - **Triangle**: flywheel on / off at the test RPM and hood.
 *  - **Dpad up / down**: test RPM +/- 100. **R1 / L1**: +/- 10.
 *  - **Dpad right / left**: hood +/- 0.05, flywheel on or off.
 *  - **R2**: one burst, [calibrationShot], with the times and feeder speed in
 *    [ShotCalibrationConfig]. **L2**: stop it. **Touchpad** left / right half:
 *    its feed (`feedMs`) -/+ 250 ms; `openMs` keeps its margin for the spin-up.
 *  - **Circle** / **Square**: the next ball was made / missed. Press once per
 *    ball in the order they fired; logs `SHOT MADE` / `SHOT MISSED` with the
 *    burst and ball number.
 *
 * Driver (gamepad1) drives as usual, plus the feeder and intake, each on its
 * own velocity:
 *  - **Cross**: intake on / off. **Dpad up / down**: its speed +/- 100 rpm.
 *  - **Square**: feeder on / off. **R1 / L1**: its speed +/- 100 rpm.
 *    Negative speeds run backwards.
 *  - **L2**: blocker open / closed.
 *  - **Touchpad**: note the latest burst, for whatever you want to remember about it (`SHOT NOTE`).
 * A burst takes over the shooter, feeder and intake; when it ends the feeder
 * and intake go back to their own settings, and the flywheel stops.
 *
 * Every loop of a burst is logged: `Shooter/rpm`, `Transfer/velocityTps`,
 * `Transfer/blockerPosition` (commanded) and the rest. Each burst starts at a
 * `SHOT FIRED` event with its settings.
 */
@TeleOp(name = "Shot Calibration", group = "Diagnostics")
class ShotCalibrationTeleOp : TeleOpBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var shot: Command
    private lateinit var flywheel: Command
    private lateinit var manualAim: Command
    private lateinit var cameraAim: Command
    private var tracking = false
    private var intakeOn = false
    private var intakeRpm = ShotCalibrationConfig.intakeRpm
    private var feederOn = false
    private var feederRpm = ShotCalibrationConfig.feedTps * 60.0 / RobotConfig.Transfer.TICKS_PER_REV
    private var blockerOpen = false

    private var testRpm = ShooterConfig.defaultRpm
    private var testHood = ShooterConfig.defaultHood
    private var burst = 0

    /** This burst's marked balls in order: O made, X missed. */
    private var results = ""
    private var notes = 0

    override val diagnosticStartPose: Pose get() = Pose.zero()

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms

    override fun configureTeleop() {
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        transfer = robot.register(TransferSubsystem(robot.clock))
        intake = robot.register(IntakeSubsystem())
        val goalLocks = Alliance.entries.map { GoalLock(it, robot.clock) }

        val stick = { -operator.leftStickX }
        manualAim = turret.track(
            goal = { null },
            captureNanos = { limelight.captureNanos },
            robotHeading = { 0.0 },
            robotVelocity = { null },
            manual = stick,
        )
        cameraAim = trackGoal(
            turret,
            limelight,
            goal = { tags, yaw -> goalLocks.map { it.goal(tags, yaw) to it.locked }.firstOrNull { it.second != null }?.first },
            manual = stick,
            override = { true },
        )
        turret.defaultCommand = manualAim
        operator.button(Button.CROSS).onTrue(
            instant {
                tracking = !tracking
                // A default command gives way on conflict, so scheduling it would cancel it: end the old one instead.
                val old = turret.defaultCommand
                turret.defaultCommand = if (tracking) cameraAim else manualAim
                old?.let { Scheduler.cancel(it) }
            },
        )

        shooter.defaultCommand = shooter.holdHood { testHood }
        flywheel = shooter.spin { Shot(testRpm, testHood) }
        operator.button(Button.TRIANGLE).onTrue(
            instant { if (Scheduler.isScheduled(flywheel)) Scheduler.cancel(flywheel) else Scheduler.schedule(flywheel) },
        )

        operator.button(Button.DPAD_UP).onTrue(instant { testRpm += 100.0 })
        operator.button(Button.DPAD_DOWN).onTrue(instant { testRpm = (testRpm - 100.0).coerceAtLeast(0.0) })
        operator.button(Button.R1).onTrue(instant { testRpm += 10.0 })
        operator.button(Button.L1).onTrue(instant { testRpm = (testRpm - 10.0).coerceAtLeast(0.0) })
        operator.button(Button.DPAD_RIGHT).onTrue(instant { nudgeHood(HOOD_STEP) })
        operator.button(Button.DPAD_LEFT).onTrue(instant { nudgeHood(-HOOD_STEP) })

        shot = calibrationShot(robot.clock, shooter, transfer, intake) { Shot(testRpm, testHood) }
        operator.trigger { operator.r2 > 0.5 }.onTrue(instant { recordFired() }).onTrue(shot)
        operator.trigger { operator.l2 > 0.5 }.onTrue(instant { Scheduler.cancel(shot) })
        operator.button(Button.TOUCHPAD).onTrue(
            instant { changeFeedMs(if (operator.raw.touchpad_finger_1_x < 0f) -FEED_MS_STEP else FEED_MS_STEP) },
        )
        operator.button(Button.CIRCLE).onTrue(instant { mark(made = true) })
        operator.button(Button.SQUARE).onTrue(instant { mark(made = false) })

        intake.defaultCommand = intake.spinAt { if (intakeOn) intakeRpm * RobotConfig.Intake.TICKS_PER_REV / 60.0 else 0.0 }
        transfer.defaultCommand = transfer.manual(
            tps = { if (feederOn) feederRpm * RobotConfig.Transfer.TICKS_PER_REV / 60.0 else 0.0 },
            open = { blockerOpen },
        )
        driver.button(Button.CROSS).onTrue(instant { intakeOn = !intakeOn })
        driver.button(Button.DPAD_UP).onTrue(instant { intakeRpm += RPM_STEP })
        driver.button(Button.DPAD_DOWN).onTrue(instant { intakeRpm -= RPM_STEP })
        driver.button(Button.SQUARE).onTrue(instant { feederOn = !feederOn })
        driver.button(Button.R1).onTrue(instant { feederRpm += RPM_STEP })
        driver.button(Button.L1).onTrue(instant { feederRpm -= RPM_STEP })
        driver.trigger { driver.l2 > 0.5 }.onTrue(instant { blockerOpen = !blockerOpen })
        driver.button(Button.TOUCHPAD).onTrue(instant { note() })
    }

    override fun onLoop() {
        robot.logEveryLoop = Scheduler.isScheduled(shot)
        telemetryBag.section("Shooter") {
            put("flywheel", if (Scheduler.isScheduled(flywheel)) "on" else "off")
            put("test rpm", testRpm, decimals = 0)
            put("target rpm", shooter.targetRpm, decimals = 0)
            put("actual rpm", shooter.rpm, decimals = 0)
            put("at speed", shooter.atSpeed)
            put("hood", shooter.hood, decimals = 3)
            put("tracking", if (tracking) "on" else "off")
            put("turret deg", turret.angleDeg, decimals = 1)
            put("goal distance in", turret.goalDistanceIn, decimals = 1)
            put("burst length ms", ShotCalibrationConfig.feedMs, decimals = 0)
            put("burst", if (robot.logEveryLoop) "$burst firing" else "$burst")
            put("results (O made, X missed)", results)
        }
        telemetryBag.section("Feeder") {
            put("on", feederOn)
            put("target rpm", transfer.targetTps * 60.0 / RobotConfig.Transfer.TICKS_PER_REV, decimals = 0)
            put("actual rpm", transfer.velocityTps * 60.0 / RobotConfig.Transfer.TICKS_PER_REV, decimals = 0)
            put("blocker", if (transfer.blockerOpen) "open" else "closed")
        }
        telemetryBag.section("Intake") {
            put("on", intakeOn)
            put("target rpm", intake.targetTps * 60.0 / RobotConfig.Intake.TICKS_PER_REV, decimals = 0)
            put("actual rpm", intake.velocityTps * 60.0 / RobotConfig.Intake.TICKS_PER_REV, decimals = 0)
        }
    }

    /** Lengthens the feed by [deltaMs]; the blocker stays open the same margin longer, for the spin-up. */
    private fun changeFeedMs(deltaMs: Double) {
        val spinUpMs = ShotCalibrationConfig.openMs - ShotCalibrationConfig.feedMs
        ShotCalibrationConfig.feedMs = (ShotCalibrationConfig.feedMs + deltaMs).coerceAtLeast(FEED_MS_STEP)
        ShotCalibrationConfig.openMs = ShotCalibrationConfig.feedMs + spinUpMs
    }

    private fun nudgeHood(delta: Double) {
        testHood = (testHood + delta).coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
    }

    private fun recordFired() {
        burst++
        results = ""
        notes = 0
        robot.recordEvent(
            String.format(
                Locale.US,
                "SHOT FIRED burst=%d distance=%.1f rpm=%.0f hood=%.3f feedTps=%.0f openMs=%.0f feedMs=%.0f onTarget=%b",
                burst,
                turret.goalDistanceIn,
                testRpm,
                testHood,
                ShotCalibrationConfig.feedTps,
                ShotCalibrationConfig.openMs,
                ShotCalibrationConfig.feedMs,
                turret.onTarget,
            ),
        )
    }

    private fun mark(made: Boolean) {
        if (burst == 0 || results.length == BALLS_PER_BURST) return
        results += if (made) "O" else "X"
        robot.recordEvent("SHOT ${if (made) "MADE" else "MISSED"} burst=$burst ball=${results.length}")
    }

    private fun note() {
        if (burst == 0) return
        notes++
        robot.recordEvent("SHOT NOTE burst=$burst")
    }

    private companion object {
        const val BALLS_PER_BURST = 4
        const val HOOD_STEP = 0.05
        const val RPM_STEP = 100.0
        const val FEED_MS_STEP = 250.0
    }
}

/**
 * One calibration shot: opens the blocker and spins the flywheel to [shot]; once the
 * flywheel is at speed, runs the feeder and intake for [ShotCalibrationConfig.feedMs]
 * without pausing between balls. Everything stops and the blocker closes
 * [ShotCalibrationConfig.openMs] after the start, fed or not.
 */
internal fun calibrationShot(
    clock: Clock,
    shooter: ShooterSubsystem,
    transfer: TransferSubsystem,
    intake: IntakeSubsystem,
    shot: () -> Shot,
): Command {
    var startNs = 0L
    var feedNs: Long? = null
    fun msSince(ns: Long) = (clock.nanos() - ns) / 1e6
    fun feeding(): Boolean {
        if (feedNs == null && shooter.atSpeed && transfer.blockerSettled) feedNs = clock.nanos()
        return feedNs?.let { msSince(it) < ShotCalibrationConfig.feedMs } ?: false
    }
    return logged(
        "Calibration shot",
        sequential(
            instant { startNs = clock.nanos(); feedNs = null },
            race(
                waitUntil { msSince(startNs) >= ShotCalibrationConfig.openMs },
                shooter.spin(shot),
                transfer.openAndFeed(::feeding) { ShotCalibrationConfig.feedTps },
                feedWhile(::feeding, intake.collect()),
            ),
        ),
    )
}

/** Shot Calibration settings, live-editable in Panels. Not tuned yet. */
@Configurable
object ShotCalibrationConfig {
    /** How long after Cross the blocker stays open and the flywheel powered. */
    @JvmField var openMs = 4000.0

    /** How long the feeder runs once the flywheel is at speed; cut short when [openMs] ends. */
    @JvmField var feedMs = 1000.0

    /** Feeder motor velocity during a burst, encoder ticks/s; also where gamepad1's feeder speed starts. */
    @JvmField var feedTps = 2000.0

    /** Where gamepad1's intake speed starts, rpm (about 2000 free). */
    @JvmField var intakeRpm = 1000.0
}
