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
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * Shot data for fitting `shotRpm` and `shotHood`; the robot cannot drive. The
 * turret tracks either alliance's goal so the camera gives the distance.
 * Gamepad1:
 *  - **Triangle**: flywheel on / off at the test RPM and hood.
 *  - **Dpad up / down**: RPM +/- 50.
 *  - **Dpad right / left**: hood +/- 0.01.
 *  - **Cross**: burst. Opens the blocker once the flywheel is at speed and
 *    runs the feeder and intake at full power for [ShotTuningConfig.feedMs].
 *    **Circle**: abort it.
 *  - **Square**: mark the last burst as all four balls in (`MADE` event).
 *  - **R1 / L1** (held): intake forward / backward at full power.
 *  - **R2 / L2** (held): feeder forward / backward at full power, blocker
 *    closed, to prime balls. A burst overrides these while it runs.
 *  - **Left stick X**: turn the turret while no goal is in view.
 *
 * After a burst the screen shows its report until the next one: the camera's
 * distance and the turret's aim error in the half second before feeding,
 * the distance range while feeding, whether the goal stayed in view, and each
 * ball's flywheel RPM and aim error just before it hit the flywheel (see
 * [BallDips]). The same goes into the log as `BURST` and `BALL` events, and
 * every loop of a burst is logged.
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
    private var dips = BallDips()
    private val before = ArrayDeque<Sample>()
    private var report: Report? = null
    private var current: Report? = null
    private var bursting = false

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
            goal = { yaw -> goalLocks.map { it.goal(limelight.tags, yaw) to it.locked }.firstOrNull { it.second != null }?.first },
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
                dips = BallDips()
                current = null
            },
            race(
                waitUntil(::burstDone),
                shooter.spin { Shot(testRpm, testHood) },
                transfer.feed(::feeding),
                feedWhile(::feeding, intake.collect()),
            ),
        ),
    )

    private fun startFeed() {
        val distances = before.map { it.distanceIn }.filter { it.isFinite() }
        val errors = before.map { it.aimErrorDeg }.filter { it.isFinite() }
        current = Report(
            burst = burst,
            rpm = testRpm,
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
            report = Report(burst, testRpm, testHood, Double.NaN, Double.NaN, Double.NaN, Double.NaN, false, fed = false)
            robot.recordEvent("BURST $burst not fed: flywheel never reached speed")
            return
        }
        report = done
        robot.recordEvent(
            String.format(
                Locale.US,
                "BURST %d rpm=%.0f hood=%.3f distance=%.1f range=%.1f-%.1f aimError=%.2f inView=%b balls=%s",
                done.burst, done.rpm, done.hood, done.distanceIn, done.minDistanceIn, done.maxDistanceIn,
                done.aimErrorDeg, done.inView, done.balls.joinToString(",") { "%.0f".format(Locale.US, it.rpm) },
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
                "MADE %d rpm=%.0f hood=%.3f distance=%.1f aimError=%.2f",
                shown.burst, shown.rpm, shown.hood, shown.distanceIn, shown.aimErrorDeg,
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
                dips.update(shooter.rpm, aimError)?.let { ball ->
                    live.balls += ball
                    robot.recordEvent(
                        String.format(Locale.US, "BALL %d %d rpm=%.0f aimError=%.2f", burst, live.balls.size, ball.rpm, ball.aimErrorDeg),
                    )
                }
            }
        }
        show()
    }

    private fun show() {
        telemetryBag.section("Shot") {
            put("flywheel", if (Scheduler.isScheduled(flywheel)) "on" else "off")
            put("test rpm", testRpm, decimals = 0)
            put("hood", testHood, decimals = 3)
            put("actual rpm", shooter.rpm, decimals = 0)
            put("at speed", shooter.atSpeed)
            put("distance in", turret.goalDistanceIn, decimals = 1)
            put("aim error deg", turret.aimErrorDeg, decimals = 2)
            put("turret", turret.aimMode.name)
        }
        val shown = report ?: return
        telemetryBag.section("Burst ${shown.burst}") {
            if (!shown.fed) {
                put("result", "not fed: flywheel never reached speed")
                return@section
            }
            put("set", String.format(Locale.US, "rpm %.0f  hood %.3f", shown.rpm, shown.hood))
            put("distance in", String.format(Locale.US, "%.1f (%.1f-%.1f)", shown.distanceIn, shown.minDistanceIn, shown.maxDistanceIn))
            put("aim error deg", shown.aimErrorDeg, decimals = 2)
            put("goal in view", shown.inView)
            put("all 4 made", if (shown.made) "yes (marked)" else "Square to mark")
            if (shown.balls.isEmpty()) put("balls", "none detected")
            shown.balls.forEachIndexed { i, ball ->
                put("ball ${i + 1}", String.format(Locale.US, "%.0f rpm  aim %.2f", ball.rpm, ball.aimErrorDeg))
            }
        }
    }

    private fun nudgeHood(delta: Double) {
        testHood = (testHood + delta).coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
    }

    private class Sample(val ns: Long, val distanceIn: Double, val aimErrorDeg: Double)

    private class Report(
        val burst: Int,
        val rpm: Double,
        val hood: Double,
        val distanceIn: Double,
        val aimErrorDeg: Double,
        var minDistanceIn: Double,
        var maxDistanceIn: Double,
        var inView: Boolean,
        val fed: Boolean = true,
        var made: Boolean = false,
        val balls: MutableList<BallDips.Ball> = mutableListOf(),
    )

    private companion object {
        const val HOOD_STEP = 0.01
        const val RPM_STEP = 50.0
        const val BEFORE_MS = 500.0

        fun median(values: List<Double>): Double =
            if (values.isEmpty()) Double.NaN else values.sorted().let { (it[(it.size - 1) / 2] + it[it.size / 2]) / 2.0 }
    }
}

/**
 * Finds each ball in the flywheel's RPM: a ball hitting the wheel drops it by
 * more than [ShotTuningConfig.dropRpm] below the highest RPM since it was
 * armed. The ball's RPM is that peak, the speed just before the hit, with the
 * aim error at that moment. It re-arms once the RPM climbs
 * [ShotTuningConfig.rearmRpm] above the dip's lowest point.
 */
class BallDips {
    data class Ball(val rpm: Double, val aimErrorDeg: Double)

    private var armed = true
    private var peakRpm = Double.NaN
    private var peakAimErrorDeg = Double.NaN
    private var troughRpm = Double.NaN

    fun update(rpm: Double, aimErrorDeg: Double): Ball? {
        if (!rpm.isFinite()) return null
        if (!armed) {
            troughRpm = minOf(troughRpm, rpm)
            if (rpm < troughRpm + ShotTuningConfig.rearmRpm) return null
            armed = true
            peakRpm = Double.NaN
        }
        if (peakRpm.isNaN() || rpm >= peakRpm) {
            peakRpm = rpm
            peakAimErrorDeg = aimErrorDeg
            return null
        }
        if (rpm >= peakRpm - ShotTuningConfig.dropRpm) return null
        armed = false
        troughRpm = rpm
        return Ball(peakRpm, peakAimErrorDeg)
    }
}

/** Shot Tuning settings, live-editable in Panels. Not tuned yet. */
@Configurable
object ShotTuningConfig {
    /** How long the feeder and intake run once the flywheel is at speed. */
    @JvmField var feedMs = 900.0

    /** Keep spinning and watching this long after the feed stops, for the last ball. */
    @JvmField var tailMs = 400.0

    /** Give up if the flywheel isn't at speed this long after Cross. */
    @JvmField var spinUpTimeoutMs = 4000.0

    /** A drop this far below the peak is a ball. */
    @JvmField var dropRpm = 30.0

    /** After a ball, the RPM must climb this far above the dip's bottom before the next one counts. */
    @JvmField var rearmRpm = 50.0
}
