package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import java.util.Locale
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.feedWhile
import org.firstinspires.ftc.teamcode.subsystems.AimMode
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.shotHood
import org.firstinspires.ftc.teamcode.subsystems.shotRpm
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * Shot data for fitting `shotRpm` and `shotHood`; the robot cannot drive. The
 * turret tracks either alliance's goal so the camera gives the distance.
 * Gamepad1:
 *  - **Triangle**: flywheel on / off at the test RPM and hood.
 *  - **Dpad up / down**: RPM +/- 50.
 *  - **Dpad right / left**: hood +/- 0.01.
 *  - **Cross**: burst. Opens the aperture once the flywheel is at speed and
 *    runs the feeder and intake at full power for [ShotTuningConfig.feedMs].
 *    **Circle**: abort it.
 *  - **Square**: mark the last burst as all four balls in (`MADE` event).
 *  - **R1 / L1** (held): intake forward / backward at full power.
 *  - **R2 / L2** (held): feeder forward / backward at full power, aperture
 *    closed, to prime balls. A burst overrides these while it runs.
 *  - **Left stick X**: turn the turret while no goal is in view (or tracking is off).
 *  - **L3** (left stick press): goal tracking on / off (on at start). Off, the
 *    turret holds where it points and only the stick turns it.
 *  - **R3** (right stick press): set the test RPM and hood to the fitted
 *    `shotRpm` / `shotHood` for the camera's distance, to check the fit.
 *
 * After a burst the screen shows its report until the next one: the measured
 * flywheel RPM the moment feeding started (`rpm`; `target` is the set RPM), the camera's
 * distance and the turret's aim error in the half second before feeding,
 * the distance range while feeding, and whether the goal stayed in view. The
 * same goes into the log as a `BURST` event, and every loop of a burst is
 * logged.
 */
@TeleOp(name = "Shot Tuning", group = "Diagnostics")
class ShotTuningTeleOp : OpModeBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var flywheel: Command
    private lateinit var burstCommand: Command

    private var testRpm = ShooterConfig.defaultRpm
    private var testHood = ShooterConfig.defaultHood

    private var burst = 0
    private var startNs = 0L
    private var feedNs: Long? = null
    private val before = ArrayDeque<Sample>()
    private var report: Report? = null
    private var current: Report? = null
    private var bursting = false
    private var tracking = true

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.mechanisms + Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    override fun configure() {
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        transfer = robot.register(TransferSubsystem(robot.clock))
        intake = robot.register(IntakeSubsystem())
        val goalLocks = Alliance.entries.map { GoalLock(it, robot.clock) }

        turret.defaultCommand = turret.track(
            goal = { yaw -> if (!tracking) null else goalLocks.map { it.goal(limelight.tags, yaw) to it.locked }.firstOrNull { it.second != null }?.first },
            captureNanos = { limelight.captureNanos },
            robotHeading = { 0.0 },
            robotVelocity = { null },
            manual = { -driver.leftStickX },
        )

        shooter.defaultCommand = shooter.holdHood { testHood }
        flywheel = shooter.spin { Shot(testRpm, testHood) }
        driver.button(Button.TRIANGLE).onTrue(
            instant { if (Scheduler.isScheduled(flywheel)) Scheduler.cancel(flywheel) else Scheduler.schedule(flywheel) },
        )
        driver.button(Button.DPAD_UP).onTrue(instant { testRpm += RPM_STEP })
        driver.button(Button.DPAD_DOWN).onTrue(instant { testRpm = (testRpm - RPM_STEP).coerceAtLeast(0.0) })
        driver.button(Button.DPAD_RIGHT).onTrue(instant { nudgeHood(HOOD_STEP) })
        driver.button(Button.DPAD_LEFT).onTrue(instant { nudgeHood(-HOOD_STEP) })

        burstCommand = burst()
        driver.button(Button.CROSS).onTrue(burstCommand)
        driver.button(Button.CIRCLE).onTrue(instant { Scheduler.cancel(burstCommand) })
        driver.button(Button.SQUARE).onTrue(instant(::markMade))
        driver.button(Button.L3).onTrue(instant { tracking = !tracking })
        driver.button(Button.R3).onTrue(instant(::loadFitted))

        intake.defaultCommand = intake.manual { direction(driver.held(Button.R1), driver.held(Button.L1)) }
        transfer.defaultCommand = transfer.manual(power = { direction(driver.r2 > 0.5, driver.l2 > 0.5) }, open = { false })
    }

    private fun direction(forward: Boolean, backward: Boolean): Double = when {
        forward == backward -> 0.0
        forward -> 1.0
        else -> -1.0
    }

    private fun msSince(ns: Long) = (robot.clock.nanos() - ns) / 1e6

    private fun feeding(): Boolean {
        if (feedNs == null && shooter.atSpeed) feedNs = robot.clock.nanos().also { startFeed() }
        return feedNs?.let { msSince(it) < ShotTuningConfig.feedMs } ?: false
    }

    private fun burstDone(): Boolean = feedNs?.let { msSince(it) >= ShotTuningConfig.feedMs + ShotTuningConfig.tailMs }
        ?: (msSince(startNs) >= ShotTuningConfig.spinUpTimeoutMs)

    private fun burst(): Command = logged(
        "Tuning burst",
        sequential(
            instant {
                burst++
                startNs = robot.clock.nanos()
                feedNs = null
                current = null
            },
            race(
                waitUntil(::burstDone),
                shooter.spin { Shot(testRpm, testHood) },
                transfer.feed(ready = ::feeding),
                feedWhile(::feeding, intake.collect()),
            ),
        ),
    )

    private fun startFeed() {
        val distances = before.map { it.distanceIn }.filter { it.isFinite() }
        val errors = before.map { it.aimErrorDeg }.filter { it.isFinite() }
        current = Report(
            burst = burst,
            rpm = shooter.rpm,
            targetRpm = testRpm,
            hood = testHood,
            distanceIn = median(distances),
            aimErrorDeg = median(errors),
            minDistanceIn = Double.NaN,
            maxDistanceIn = Double.NaN,
            inView = true,
        )
    }

    private fun finishBurst() {
        val done = current
        if (done == null) {
            report = Report(burst, Double.NaN, testRpm, testHood, Double.NaN, Double.NaN, Double.NaN, Double.NaN, false, fed = false)
            robot.recordEvent("BURST $burst not fed: flywheel never reached speed")
            return
        }
        report = done
        robot.recordEvent(
            String.format(
                Locale.US,
                "BURST %d rpm=%.0f target=%.0f hood=%.3f distance=%.1f range=%.1f-%.1f aimError=%.2f inView=%b",
                done.burst, done.rpm, done.targetRpm, done.hood, done.distanceIn, done.minDistanceIn, done.maxDistanceIn,
                done.aimErrorDeg, done.inView,
            ),
        )
        current = null
    }

    private fun markMade() {
        val shown = report ?: return
        if (!shown.fed || shown.made || Scheduler.isScheduled(burstCommand)) return
        shown.made = true
        robot.recordEvent(
            String.format(
                Locale.US,
                "MADE %d rpm=%.0f target=%.0f hood=%.3f distance=%.1f aimError=%.2f",
                shown.burst, shown.rpm, shown.targetRpm, shown.hood, shown.distanceIn, shown.aimErrorDeg,
            ),
        )
    }

    override fun onLoop() {
        val now = robot.clock.nanos()
        val distance = turret.goalDistanceIn
        val aimError = turret.aimErrorDeg
        val running = Scheduler.isScheduled(burstCommand)
        if (bursting && !running) finishBurst()
        bursting = running
        robot.logEveryLoop = running

        if (current == null) {
            before.addLast(Sample(now, distance, aimError))
            while (before.isNotEmpty() && (now - before.first().ns) / 1e6 > BEFORE_MS) before.removeFirst()
        }
        current?.let { live ->
            if (feedNs != null && msSince(feedNs!!) < ShotTuningConfig.feedMs + ShotTuningConfig.tailMs) {
                if (turret.aimMode != AimMode.CAMERA) live.inView = false
                if (distance.isFinite()) {
                    live.minDistanceIn = if (live.minDistanceIn.isNaN()) distance else minOf(live.minDistanceIn, distance)
                    live.maxDistanceIn = if (live.maxDistanceIn.isNaN()) distance else maxOf(live.maxDistanceIn, distance)
                }
            }
        }
        show()
    }

    private fun show() {
        telemetryBag.section("Shot") {
            put("flywheel", if (Scheduler.isScheduled(flywheel)) "on" else "off")
            put("tracking", if (tracking) "on (L3)" else "off (L3)")
            put("test rpm", testRpm, decimals = 0)
            put("hood", testHood, decimals = 3)
            put("actual rpm", shooter.rpm, decimals = 0)
            put("at speed", shooter.atSpeed)
            put("distance in", turret.goalDistanceIn, decimals = 1)
            turret.goalDistanceIn.takeIf { it.isFinite() }?.let {
                put("fitted (R3)", String.format(Locale.US, "rpm %.0f  hood %.3f", shotRpm(it), shotHood(it)))
            }
            put("aim error deg", turret.aimErrorDeg, decimals = 2)
            put("turret", turret.aimMode.name)
        }
        val shown = report ?: return
        telemetryBag.section("Burst ${shown.burst}") {
            if (!shown.fed) {
                put("result", "not fed: flywheel never reached speed")
                return@section
            }
            put("set", String.format(Locale.US, "rpm %.0f  hood %.3f", shown.targetRpm, shown.hood))
            put("rpm at feed", shown.rpm, decimals = 0)
            put("distance in", String.format(Locale.US, "%.1f (%.1f-%.1f)", shown.distanceIn, shown.minDistanceIn, shown.maxDistanceIn))
            put("aim error deg", shown.aimErrorDeg, decimals = 2)
            put("goal in view", shown.inView)
            put("all 4 made", if (shown.made) "yes (marked)" else "Square to mark")
        }
    }

    private fun loadFitted() {
        val d = turret.goalDistanceIn
        if (!d.isFinite()) return
        testRpm = Math.round(shotRpm(d) / RPM_STEP) * RPM_STEP
        testHood = shotHood(d).coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
    }

    private fun nudgeHood(delta: Double) {
        testHood = (testHood + delta).coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
    }

    private class Sample(val ns: Long, val distanceIn: Double, val aimErrorDeg: Double)

    private class Report(
        val burst: Int,
        val rpm: Double,
        val targetRpm: Double,
        val hood: Double,
        val distanceIn: Double,
        val aimErrorDeg: Double,
        var minDistanceIn: Double,
        var maxDistanceIn: Double,
        var inView: Boolean,
        val fed: Boolean = true,
        var made: Boolean = false,
    )

    private companion object {
        const val HOOD_STEP = 0.01
        const val RPM_STEP = 50.0
        const val BEFORE_MS = 500.0

        fun median(values: List<Double>): Double =
            if (values.isEmpty()) Double.NaN else values.sorted().let { (it[(it.size - 1) / 2] + it[it.size / 2]) / 2.0 }
    }
}

/** Shot Tuning settings, live-editable in Panels. Not tuned yet. */
@Configurable
object ShotTuningConfig {
    /** How long the feeder and intake run once the flywheel is at speed. */
    @JvmField var feedMs = 1200.0

    /** Keep spinning and watching this long after the feed stops. */
    @JvmField var tailMs = 400.0

    /** Give up if the flywheel isn't at speed this long after Cross. */
    @JvmField var spinUpTimeoutMs = 4000.0
}
