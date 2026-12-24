package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import java.util.Locale
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.AimMode
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem.PoseSource
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TagFixSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.goalMissing
import org.firstinspires.ftc.teamcode.subsystems.offSpeed
import org.firstinspires.ftc.teamcode.subsystems.shotHood
import org.firstinspires.ftc.teamcode.subsystems.shotRpm
import org.firstinspires.ftc.teamcode.vision.GoalAim
import org.firstinspires.ftc.teamcode.vision.GoalLock
import org.firstinspires.ftc.teamcode.vision.TagFixConfig

/**
 * The match teleop, one driver, for [initialAlliance]: [RedTeleOp] and
 * [BlueTeleOp] are the same but for the alliance. Field-centric driving with
 * [TeleOpBase]'s sticks, **Triangle** heading reset and **Circle**
 * field-centric toggle, but no precision mode; the turret tracks our
 * alliance's goal, and with nothing seen or remembered holds its direction.
 * Gamepad1:
 *  - **R1**: toggle the FLOWER mechanism up / down (collecting); it starts up. Once the
 *    intake has run forward with it down, it goes up [FLOWER_UP_DELAY_MS] after the intake stops.
 *  - **R2 / L2** (held): feeder and intake forward / backward at full power, aperture closed; during a burst too, except R2 while it waits to feed.
 *  - **Cross**: burst at the fitted shot for the goal distance. Feeds once
 *    `readyToFire` (at speed, on a centred goal) for [ShotTuningConfig.feedMs].
 *    Doesn't start feeding while the robot moves; the controller buzzes until
 *    it stops, and twice when the burst is done. Once feeding, it keeps
 *    feeding (aperture open) for as long as the button is held.
 *  - **Dpad right / up / down**: mark the last burst made / too high / too low
 *    (`MADE`, `HIGH`, `LOW` events; the latest mark counts).
 *
 * Gamepad2 **right stick X** turns the turret, overriding the camera while held; gamepad2 buzzes when the camera picks up our goal after a
 * second or more without it.
 * Gamepad2 **Triangle** or **L2** bursts, as gamepad1's Cross; gamepad2 **R2** is the override burst: it feeds as soon as the flywheel is at speed, moving or not, aimed or not
 * unless the turret is over [TurretConfig.maxShotOffDeg] off its aim (swinging around): then the aperture stays shut for every shot. Gamepad2 **Cross** toggles keeping the flywheel spinning for the shot
 * distance between bursts (on at start), up to [ShooterConfig.preSpinMaxRpm], so a burst needn't spin up from rest.
 * The two gamepads share one burst ([Burst.press]): a press while it waits joins it, the override turning it into one; a press while it feeds,
 * or a normal one while an override waits, does nothing; and it feeds for as long as any shot button on either is held.
 * Gamepad2 **Square** (held) runs the intake forward; **Circle** (held) runs the intake and feeder backward with the aperture open.
 * If a localizer fault makes driving robot-centric for the rest of the run, gamepad1 gives one long buzz and the screen says so.
 * Gamepad2 **Dpad right / R1 / L1** mark the last burst made / too high / too low,
 * as gamepad1's dpad.
 *
 * Each fed burst logs `BURST <n> distance rpm target hood aimError` at feed
 * start, with `rpm` measured; every loop of a burst is logged.
 *
 * The HIVE tags place the robot ([TagFixSubsystem]) the first time it is
 * parked in view of them, then again only when it is parked and well off. On
 * the park guess (no auto handoff), square up and press Triangle first.
 *
 * A goal that leaves the view is remembered for [TurretConfig.rememberMs]: the
 * turret and flywheel follow where it must be now, but a burst still waits to
 * see it. The operator turning the turret, or the robot crossing to the other
 * CELL's half, drops it. With no goal seen for [ODOMETRY_DELAY_MS] or remembered,
 * the turret aims by odometry at our CELL on the robot's half, assumed raised, as
 * in auto, once the pose is known (a tag fix snap or the auto handoff); before that it holds. Only
 * with the Limelight disconnected does a burst shoot by odometry: that CELL's
 * distance, and ready once the turret is on it. A Pinpoint fault or a pose
 * off the field makes the pose unknown again. With the camera's distance
 * missing, the flywheel spins for that CELL's distance from a known pose,
 * else keeps its last speed.
 *
 * Outside [RobotConfig.Match.SHOOT_ZONES] the shot buttons do nothing but
 * say so, except the override ([outsideShootZones]).
 */
abstract class AllianceTeleOp : TeleOpBase() {

    override val precisionOnR2: Boolean get() = false

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var flower: FlowerSubsystem
    private lateinit var tagFix: TagFixSubsystem
    private lateinit var goalLock: GoalLock
    private lateinit var burst: Burst
    private lateinit var burstCommand: Command
    private lateinit var overrideCommand: Command
    private lateinit var driverBuzz: DriverBuzz

    private var mark: String? = null
    private var markedBurst = 0
    private var goalSeenNs = 0L
    private var intakedSinceDown = false
    private var intakeStoppedNs: Long? = null

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.flower + Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    override fun configureTeleop() {
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        transfer = robot.register(TransferSubsystem(robot.clock) { turret.nearAim })
        intake = robot.register(IntakeSubsystem())
        flower = robot.register(FlowerSubsystem())
        tagFix = robot.register(TagFixSubsystem(limelight, turret, drive, localizer, robot.clock) { headingKnown })
        goalLock = GoalLock(alliance, robot.clock)
        driverBuzz = DriverBuzz(driver.raw, robot.clock)

        turret.defaultCommand = trackGoal(turret, limelight, { tags, yaw ->
            goalLock.goal(tags, yaw)
        }, manual = ::operatorTurn, override = { abs(operatorTurn()) > TurretConfig.manualDeadband }, odometryGoal = ::odometryAim, remember = ::rememberGoal)
        intake.defaultCommand = intake.manual(::intakeByHand)
        transfer.defaultCommand = transfer.manual(power = ::feederByHand, open = { operator.held(Button.CIRCLE) })

        burst = Burst(
            robot, shooter, transfer, intake, turret, ::shotDistance, { blockers(override = false).map { it.first } },
            feederByHand = ::feederByHand,
            intakeByHand = ::intakeByHand,
        ) { if (cameraOff) "odometry" else "camera" }
        val shootHeld = { shotHeld() || operator.r2 > 0.5 }
        burstCommand = burst.command(held = shootHeld)
        overrideCommand = burst.command(override = true, held = shootHeld)
        driver.button(Button.CROSS).onTrue(instant(::shoot))
        operator.button(Button.TRIANGLE).onTrue(instant(::shoot))
        operator.trigger { operator.l2 > 0.5 }.onTrue(instant(::shoot))
        operator.trigger { operator.r2 > 0.5 }.onTrue(instant { burst.press(overrideCommand, override = true) })
        val idle = shooter.defaultCommand
        val spin = shooter.preSpin(::shotDistance)
        shooter.defaultCommand = spin
        driver.button(Button.R1).onTrue(flower.toggle())
        operator.button(Button.CROSS).onTrue(
            logged(
                "Flywheel spin toggle",
                instant {
                    val off = shooter.defaultCommand
                    shooter.defaultCommand = if (off === spin) idle else spin
                    if (off != null && Scheduler.isScheduled(off)) Scheduler.cancel(off)
                },
            ),
        )
        driver.button(Button.DPAD_RIGHT).onTrue(instant { mark("MADE") })
        driver.button(Button.DPAD_UP).onTrue(instant { mark("HIGH") })
        driver.button(Button.DPAD_DOWN).onTrue(instant { mark("LOW") })
        operator.button(Button.DPAD_RIGHT).onTrue(instant { mark("MADE") })
        operator.button(Button.R1).onTrue(instant { mark("HIGH") })
        operator.button(Button.L1).onTrue(instant { mark("LOW") })
    }

    /** A normal shot button is down, on either gamepad. */
    private fun shotHeld() = driver.held(Button.CROSS) || operator.held(Button.TRIANGLE) || operator.l2 > 0.5

    private fun shoot() {
        if (outsideShootZones()) robot.recordEvent("BURST refused: outside the shoot zones") else burst.press(burstCommand)
    }

    private fun outsideShootZones(): Boolean = outsideShootZones(drive.pose, poseKnown, tagFix.residualIn)

    /** Gamepad2 right stick X, CCW positive: turns the turret, over the camera too. */
    private fun operatorTurn(): Double = -operator.rightStickX

    private var goalBuzzNs = 0L

    /** A short buzz on gamepad2 when the camera picks up our goal after at least [GOAL_BUZZ_GAP_MS] without it. */
    private fun buzzOnGoal() {
        if (!turret.goalTxDeg.isFinite()) return
        if (msSince(goalBuzzNs) > GOAL_BUZZ_GAP_MS) operator.raw.rumble(250)
        goalBuzzNs = robot.clock.nanos()
    }

    /** Where odometry puts our CELL, once the camera has lost the goal for [ODOMETRY_DELAY_MS]; else NaN. */
    private fun odometryAim(): Double {
        if (turret.goalTxDeg.isFinite()) goalSeenNs = robot.clock.nanos()
        return if (msSince(goalSeenNs) < ODOMETRY_DELAY_MS) Double.NaN else odometryBearingDeg()
    }

    /** Until the robot crosses to the other CELL's half (from a known pose): that one comes into view next, about 30° away. */
    private fun rememberGoal(): Boolean =
        !cameraOff && (!poseKnown || goalLock.lastCell == GoalAim.cellOnHalf(drive.pose, alliance))

    private fun msSince(ns: Long) = (robot.clock.nanos() - ns) / 1e6

    private fun intakeForward() = driver.r2 > 0.5 || operator.held(Button.SQUARE)

    private fun backward() = driver.l2 > 0.5 || operator.held(Button.CIRCLE)

    private fun intakeByHand(): Double = direction(intakeForward(), backward())

    private fun feederByHand(): Double = direction(driver.r2 > 0.5, backward())

    /** Raises the flower [FLOWER_UP_DELAY_MS] after the intake stops, once it has run forward with the flower down. */
    private fun raiseFlowerAfterIntake() {
        if (!flower.collecting) {
            intakedSinceDown = false
            intakeStoppedNs = null
        } else if (intakeForward()) {
            intakedSinceDown = true
            intakeStoppedNs = null
        } else if (intakedSinceDown) {
            val stopped = intakeStoppedNs ?: robot.clock.nanos().also { intakeStoppedNs = it }
            if (msSince(stopped) >= FLOWER_UP_DELAY_MS) {
                intakedSinceDown = false
                Scheduler.schedule(flower.up())
            }
        }
    }

    private val cameraOff: Boolean get() = !limelight.connected

    /** A tag fix has placed the robot or auto handed its pose over, the Pinpoint hasn't faulted since, and the pose is on the field. */
    private val poseKnown: Boolean get() = (tagFix.snapped || localizer.poseSource == PoseSource.AUTO) && !drive.odometryFallback && onField()

    private fun onField(): Boolean {
        val field = 0.0..RobotConfig.Field.LENGTH_INCHES
        return drive.pose.x() in field && drive.pose.y() in field
    }

    /** The camera's distance, else our CELL's from a known pose, else NaN (the flywheel keeps its last speed). */
    private fun shotDistance(): Double =
        turret.goalDistanceIn.takeIf { it.isFinite() && !cameraOff } ?: if (poseKnown) odometryDistanceIn() else Double.NaN

    /** From the turret axis to our CELL on the robot's half, assumed raised (as in auto). */
    private fun odometryDistanceIn(): Double {
        val (x, y) = axis()
        val goal = GoalAim.odometryGoal(drive.pose, alliance)
        return hypot(goal.x() - x, goal.y() - y)
    }

    /** Bearing from the robot's heading to that CELL from the turret axis, degrees; NaN until the pose is known. */
    private fun odometryBearingDeg(): Double {
        if (!poseKnown) return Double.NaN
        val (x, y) = axis()
        val goal = GoalAim.odometryGoal(drive.pose, alliance)
        return (Math.toDegrees(atan2(goal.y() - y, goal.x() - x) - drive.pose.heading()) + 180.0).mod(360.0) - 180.0
    }

    private fun axis(): Pair<Double, Double> {
        val pose = drive.pose
        val h = pose.heading()
        return pose.x() + RobotConfig.Turret.AXIS_FORWARD_IN * cos(h) to pose.y() + RobotConfig.Turret.AXIS_FORWARD_IN * sin(h)
    }

    private fun ready(): Boolean = blockers(override = false).isEmpty()

    /** What keeps a burst from feeding, as its events name it and as the headline shows it; an [override] burst waits only for the flywheel. */
    private fun blockers(override: Boolean): List<Pair<String, String>> = buildList {
        if (!override && outsideShootZones()) add("outside shoot zones" to OUTSIDE)
        if (!override && moving()) add("robot moving" to "MOVING")
        if (!override && cameraOff && !poseKnown) add("pose unknown" to "POSE NOT KNOWN (camera off)")
        if (!shooter.atSpeed) add(shooter.offSpeed to String.format(Locale.US, "FLYWHEEL %.0f / %.0f RPM", shooter.rpm, shooter.targetRpm))
        if (!turret.nearAim) add("turret" to turretOff())
        if (override) return@buildList
        if (cameraOff && turret.aimMode != AimMode.ODOMETRY) add("turret" to "TURRET NOT ON ODOMETRY AIM")
        if (turret.nearAim && !turret.onTarget) add("turret" to "TURRET NOT ON TARGET")
        if (!cameraOff && !turret.goalCentred) {
            add(turret.goalMissing to if (turret.goalTxDeg.isFinite()) "GOAL NOT CENTRED" else "NO GOAL IN VIEW")
        }
    }

    private fun turretOff(): String =
        if (turret.offAimDeg.isNaN()) "TURRET ZEROING" else String.format(Locale.US, "TURRET %.0f° OFF", abs(turret.offAimDeg))

    /**
     * Big at the top: that driving is robot-centric after a localizer fault,
     * and while a burst runs SHOOTING once it has fed, else what it waits on;
     * or that the shot being pressed for is refused outside the shoot zones.
     */
    private fun headline() {
        val shooting = bursting() && burst.fed != null && turret.nearAim
        val shot = when {
            !bursting() -> if (shotHeld() && outsideShootZones()) listOf(OUTSIDE) else emptyList()
            shooting -> listOf("SHOOTING")
            burst.fed != null -> listOf(turretOff())
            else -> blockers(burst.overriding).map { it.second }
        }
        val lines = if (drive.odometryFallback) listOf("ODOMETRY LOST: DRIVING ROBOT-CENTRIC") + shot else shot
        if (lines.isNotEmpty()) telemetryBag.headline(lines, if (shooting) "#00c853" else "#ff1744")
    }

    private fun bursting(): Boolean = Scheduler.isScheduled(burstCommand) || Scheduler.isScheduled(overrideCommand)

    private fun mark(what: String) {
        val last = burst.fed ?: return
        if (bursting()) return
        mark = what
        markedBurst = burst.count
        robot.recordEvent("$what $last")
    }

    override fun onLoop() {
        val bursting = bursting()
        robot.logEveryLoop = bursting
        driverBuzz.update(bursting, moving(), drive.odometryFallback)
        buzzOnGoal()
        raiseFlowerAfterIntake()
        headline()

        val distance = shotDistance()
        telemetryBag.section("Shot") {
            put("distance in", distance, decimals = 1)
            put("from", if (cameraOff) "odometry (camera off)" else "camera")
            put("camera / odometry in", String.format(Locale.US, "%.1f / %.1f", turret.goalDistanceIn, odometryDistanceIn()))
            put("odometry aim", if (poseKnown) "our ${if (alliance.mirror(drive.pose).y() > RobotConfig.Field.LENGTH_INCHES / 2.0) "far" else "audience"} CELL" else "pose not known: holding")
            put("fitted rpm", if (distance.isFinite()) shotRpm(distance) else Double.NaN, decimals = 0)
            put("fitted hood", if (distance.isFinite()) shotHood(distance) else Double.NaN, decimals = 3)
            put("actual rpm", shooter.rpm, decimals = 0)
            put("flywheel kept spinning (gamepad2 Cross)", shooter.targetRpm > 0.0)
            put("ready to fire", ready())
            put("outside the shoot zones", outsideShootZones())
            put("moving (won't feed)", moving())
            put("turret", turret.aimMode.name)
            put("flower (gamepad1 R1)", if (flower.collecting) "down" else "up")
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
            put("burst", burst.fed ?: if (burst.count == 0) "none" else "${burst.count} not fed")
            put("mark", mark.takeIf { markedBurst == burst.count } ?: "dpad right made / up high / down low")
        }
    }

    private fun direction(forward: Boolean, backward: Boolean): Double = when {
        forward == backward -> 0.0
        forward -> 1.0
        else -> -1.0
    }

    /** Faster than [STILL_IN_PER_S] or turning faster than [STILL_DEG_PER_S]; a burst won't start feeding. */
    private fun moving(): Boolean {
        val v = drive.liveVelocity ?: return false
        return hypot(v.vx, v.vy) > STILL_IN_PER_S || abs(Math.toDegrees(v.omega)) > STILL_DEG_PER_S
    }

    private companion object {
        const val OUTSIDE = "OUTSIDE SHOOT ZONE"
        const val GOAL_BUZZ_GAP_MS = 1000.0
        const val STILL_IN_PER_S = 2.0
        const val STILL_DEG_PER_S = 10.0
        const val ODOMETRY_DELAY_MS = 300.0
        const val FLOWER_UP_DELAY_MS = 1000.0
    }
}

/**
 * [pose] is outside [RobotConfig.Match.SHOOT_ZONES] and can be trusted: it is
 * known, and the tags in view don't put the robot [TagFixConfig.offByIn] or
 * more away ([tagsOffByIn]; NaN with none). In log 20261220-121431 auto's
 * handoff was 53 in off until the first tag fix, right as the driver shot.
 */
internal fun outsideShootZones(pose: Pose, poseKnown: Boolean, tagsOffByIn: Double): Boolean =
    poseKnown && !(tagsOffByIn >= TagFixConfig.offByIn) && RobotConfig.Match.SHOOT_ZONES.none { pose in it }

@TeleOp(name = "Red Teleop", group = "Match")
class RedTeleOp : AllianceTeleOp()

@TeleOp(name = "Blue Teleop", group = "Match")
class BlueTeleOp : AllianceTeleOp() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}
