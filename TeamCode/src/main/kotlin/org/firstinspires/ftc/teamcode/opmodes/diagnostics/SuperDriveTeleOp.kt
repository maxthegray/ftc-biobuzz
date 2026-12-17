package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import java.util.Locale
import kotlin.math.abs
import kotlin.math.pow
import kotlin.math.sign
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase
import org.firstinspires.ftc.teamcode.opmodes.feedWhile
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.AimMode
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem.PoseSource
import org.firstinspires.ftc.teamcode.subsystems.OdometryGoalSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TagFixSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.readyToFire
import org.firstinspires.ftc.teamcode.subsystems.shotHood
import org.firstinspires.ftc.teamcode.subsystems.shotRpm
import org.firstinspires.ftc.teamcode.vision.Cell
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * One person drives and tests the fitted `shotRpm` / `shotHood`. Field-centric
 * driving with [TeleOpBase]'s sticks, **Triangle** heading reset and **Circle**
 * field-centric toggle, but no precision mode; the turret tracks either
 * alliance's goal, and while it sees none sweeps back and forth over ±180° at
 * [TurretConfig.scanDegPerS] to find one. Gamepad1:
 *  - **R1 / L1** (held): intake forward / backward at full power.
 *  - **R2 / L2** (held): feeder forward / backward at full power, blocker closed.
 *  - **Cross**: burst at the fitted shot for the goal distance. Feeds once
 *    `readyToFire` (at speed, on a centred goal) for [ShotTuningConfig.feedMs].
 *  - **Dpad right / up / down**: mark the last burst made / too high / too low
 *    (`MADE`, `HIGH`, `LOW` events; the latest mark counts).
 *
 * Each fed burst logs `BURST <n> distance rpm target hood aimError` at feed
 * start, with `rpm` measured; every loop of a burst is logged.
 *
 * The HIVE tags correct the odometry's x/y ([TagFixSubsystem]) whenever the
 * robot and turret are nearly still. On the park guess (no auto handoff),
 * square up and press Triangle first.
 *
 * [OdometryGoalSubsystem] remembers where the camera last saw the goal. With
 * the goal out of view for [SCAN_DELAY_MS] the turret aims there instead of
 * sweeping (it sweeps only with nothing remembered). Only with the Limelight
 * disconnected does a burst shoot by odometry: its distance, and ready once
 * the turret is on the remembered goal, and only with a known pose. Once the
 * pose is known, Cross does nothing outside [RobotConfig.Match.SHOOT_ZONES].
 */
@TeleOp(name = "Super Drive", group = "Diagnostics")
class SuperDriveTeleOp : TeleOpBase() {

    override val precisionOnR2: Boolean get() = false

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var tagFix: TagFixSubsystem
    private lateinit var odometryGoal: OdometryGoalSubsystem
    private lateinit var burstCommand: Command

    private var burst = 0
    private var startNs = 0L
    private var feedNs: Long? = null
    private var fed: String? = null
    private var mark: String? = null
    private var bursting = false
    private var scanDirection = 1.0
    private var goalSeenNs = 0L
    private var lockedCell: Cell? = null
    private var shotSource = "camera"

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    override fun configureTeleop() {
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        transfer = robot.register(TransferSubsystem(robot.clock))
        intake = robot.register(IntakeSubsystem())
        tagFix = robot.register(TagFixSubsystem(limelight, turret, drive, localizer, robot.clock) { headingKnown })
        odometryGoal = robot.register(OdometryGoalSubsystem(turret, drive, tagFix) { lockedCell })
        val goalLocks = Alliance.entries.map { GoalLock(it, robot.clock) }

        turret.defaultCommand = trackGoal(turret, limelight, { tags, yaw ->
            val (goal, cell) = goalLocks.map { it.goal(tags, yaw) to it.locked }.firstOrNull { it.second != null } ?: (null to null)
            lockedCell = cell
            goal
        }, manual = ::scan, odometryGoal = ::odometryAim)
        intake.defaultCommand = intake.manual { direction(driver.held(Button.R1), driver.held(Button.L1)) }
        transfer.defaultCommand = transfer.manual(power = { direction(driver.r2 > 0.5, driver.l2 > 0.5) }, open = { false })

        burstCommand = burst()
        driver.button(Button.CROSS).onTrue(
            instant {
                if (outsideShootZones()) robot.recordEvent("BURST refused: outside the shoot zones") else Scheduler.schedule(burstCommand)
            },
        )
        driver.button(Button.TRIANGLE).onTrue(instant { odometryGoal.forget() })
        driver.button(Button.DPAD_RIGHT).onTrue(instant { mark("MADE") })
        driver.button(Button.DPAD_UP).onTrue(instant { mark("HIGH") })
        driver.button(Button.DPAD_DOWN).onTrue(instant { mark("LOW") })
    }

    /**
     * The stick that sweeps the turret across the field at
     * [TurretConfig.scanDegPerS], reversing near ±180° or the end of its reach.
     * It holds the goal's last direction for [SCAN_DELAY_MS] after losing it,
     * and while a swing hasn't landed.
     */
    private fun scan(): Double {
        if (turret.goalTxDeg.isFinite()) goalSeenNs = robot.clock.nanos()
        val swinging = abs(turret.targetDeg - turret.leadDeg - turret.angleDeg) > SWINGING_DEG
        if (msSince(goalSeenNs) < SCAN_DELAY_MS || swinging || odometryGoal.bearingDeg.isFinite()) return 0.0
        val reach = turret.reachDeg()
        if (turret.angleDeg >= minOf(reach.endInclusive, 180.0) - SCAN_MARGIN_DEG) scanDirection = -1.0
        if (turret.angleDeg <= maxOf(reach.start, -180.0) + SCAN_MARGIN_DEG) scanDirection = 1.0
        val turnDegPerS = drive.liveVelocity?.omega?.takeIf { it.isFinite() }?.let { Math.toDegrees(it) } ?: 0.0
        val degPerS = scanDirection * TurretConfig.scanDegPerS - turnDegPerS
        return sign(degPerS) * (abs(degPerS) / TurretConfig.manualDegPerS).coerceAtMost(1.0).pow(1.0 / TurretConfig.manualExponent)
    }

    /** Where odometry puts the remembered goal, once the camera has lost it for [SCAN_DELAY_MS]; else NaN. */
    private fun odometryAim(): Double = if (msSince(goalSeenNs) < SCAN_DELAY_MS) Double.NaN else odometryGoal.bearingDeg

    private fun msSince(ns: Long) = (robot.clock.nanos() - ns) / 1e6

    private val cameraOff: Boolean get() = !limelight.connected

    /** A tag fix has placed the robot, or auto handed its pose over: the field position can be trusted. */
    private val poseKnown: Boolean get() = tagFix.snapped || localizer.poseSource == PoseSource.AUTO

    private fun outsideShootZones(): Boolean = poseKnown && RobotConfig.Match.SHOOT_ZONES.none { drive.pose in it }

    private fun shotDistance(): Double = if (cameraOff) odometryGoal.distanceIn else turret.goalDistanceIn

    private fun ready(): Boolean = when {
        outsideShootZones() -> false
        cameraOff -> poseKnown && shooter.atSpeed && turret.aimMode == AimMode.ODOMETRY && turret.onTarget && odometryGoal.distanceIn.isFinite()
        else -> readyToFire(shooter, turret)
    }

    private fun feeding(): Boolean {
        if (feedNs == null && ready()) feedNs = robot.clock.nanos().also { startFeed() }
        return feedNs?.let { msSince(it) < ShotTuningConfig.feedMs } ?: false
    }

    private fun burstDone(): Boolean = feedNs?.let { msSince(it) >= ShotTuningConfig.feedMs + ShotTuningConfig.tailMs }
        ?: (msSince(startNs) >= ShotTuningConfig.spinUpTimeoutMs)

    private fun burst(): Command = logged(
        "Super Drive burst",
        sequential(
            instant {
                burst++
                startNs = robot.clock.nanos()
                feedNs = null
                fed = null
                mark = null
            },
            race(
                waitUntil(::burstDone),
                shooter.forDistance(::shotDistance),
                transfer.feed(::feeding),
                feedWhile(::feeding, intake.collect()),
            ),
        ),
    )

    private fun startFeed() {
        val distance = shotDistance()
        shotSource = if (cameraOff) "odometry" else "camera"
        fed = String.format(
            Locale.US,
            "%d distance=%.1f rpm=%.0f target=%.0f hood=%.3f aimError=%.2f source=%s",
            burst, distance, shooter.rpm, shooter.targetRpm, shotHood(distance), turret.aimErrorDeg, shotSource,
        )
        robot.recordEvent("BURST $fed")
    }

    private fun mark(what: String) {
        val last = fed ?: return
        if (Scheduler.isScheduled(burstCommand)) return
        mark = what
        robot.recordEvent("$what $last")
    }

    override fun onLoop() {
        val running = Scheduler.isScheduled(burstCommand)
        if (bursting && !running && feedNs == null) robot.recordEvent("BURST $burst not fed: never ready to fire")
        bursting = running
        robot.logEveryLoop = running

        val distance = shotDistance()
        telemetryBag.section("Shot") {
            put("distance in", distance, decimals = 1)
            put("from", if (cameraOff) "odometry (camera off)" else "camera")
            put("camera / odometry in", String.format(Locale.US, "%.1f / %.1f", turret.goalDistanceIn, odometryGoal.distanceIn))
            put("remembered goal", odometryGoal.cell)
            put("in a shoot zone", if (!poseKnown) "pose not known" else (!outsideShootZones()).toString())
            put("fitted rpm", if (distance.isFinite()) shotRpm(distance) else Double.NaN, decimals = 0)
            put("fitted hood", if (distance.isFinite()) shotHood(distance) else Double.NaN, decimals = 3)
            put("actual rpm", shooter.rpm, decimals = 0)
            put("ready to fire", ready())
            put("turret", turret.aimMode.name)
        }
        telemetryBag.section("Pose") {
            val pose = drive.pose
            put("odometry", String.format(Locale.US, "(%.1f, %.1f) %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())))
            put("tag fix", if (tagFix.x.isFinite()) String.format(Locale.US, "(%.1f, %.1f) from %d tags", tagFix.x, tagFix.y, tagFix.tags) else "none")
            put("tag fix status", tagFix.status)
            put("off by in", tagFix.residualIn, decimals = 1)
            put("lowered off by in", tagFix.loweredResidualIn, decimals = 1)
            put("heading off by °", tagFix.headingErrorDeg, decimals = 1)
        }
        telemetryBag.section("Last burst") {
            put("burst", fed ?: if (burst == 0) "none" else "$burst not fed")
            put("mark", mark ?: "dpad right made / up high / down low")
        }
    }

    private fun direction(forward: Boolean, backward: Boolean): Double = when {
        forward == backward -> 0.0
        forward -> 1.0
        else -> -1.0
    }

    private companion object {
        const val SCAN_MARGIN_DEG = 10.0
        const val SCAN_DELAY_MS = 300.0
        const val SWINGING_DEG = 90.0
    }
}
