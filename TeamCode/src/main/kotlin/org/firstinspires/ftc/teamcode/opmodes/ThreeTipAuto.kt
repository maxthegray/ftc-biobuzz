package org.firstinspires.ftc.teamcode.opmodes

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.lazy
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.deadline
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.hardware.AnalogInput
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.subsystems.AimMode
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.HiveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.offSpeed
import org.firstinspires.ftc.teamcode.subsystems.shotBlockers
import org.firstinspires.ftc.teamcode.vision.Cell
import org.firstinspires.ftc.teamcode.vision.GoalAim
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * The 3tip-assumption autos: we assume our partner tips the HIVE our way, so
 * a shot that needs it waits until our CELL on the robot's half has stayed in
 * view for [ThreeTipConfig.settleMs]. Not tipped by [ThreeTipConfig.blindShotAtMs]
 * and it shoots blind: the camera is ignored, and the turret, flywheel and hood
 * aim at our CELL from the odometry pose. A burst still not ready
 * [ThreeTipConfig.forceFeedMs] after it starts feeds anyway, unless the turret is far off its aim (see [Burst]). Each pickup ends with a [slowPush]. At [parkAtMs] whatever is running stops and
 * the robot parks from where it is. Shots and the turret work as in [RedAuto].
 */
abstract class ThreeTipAuto : OpModeBase() {

    protected lateinit var drive: MecanumDriveSubsystem
    private lateinit var localizer: LocalizerSubsystem
    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    protected lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    protected lateinit var flower: FlowerSubsystem
    private lateinit var hive: HiveSubsystem
    // Picked on dpad left/right during init.
    private var startDelaySec = 0
    private lateinit var auto: AutoRoutine
    private lateinit var burst: Burst
    private var routineStartNs = 0L
    private var seenSinceNs: Long? = null
    private var blind = false

    override val initialAlliance: Alliance get() = Alliance.RED

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.flower +
            Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    protected val poses get() = alliance.poses()
    protected abstract val start: Pose
    protected abstract val park: Pose
    protected abstract val routineName: String

    /** Routine time at which anything still running stops and the robot parks, ms. */
    protected open val parkAtMs: Double get() = ThreeTipConfig.parkAtMs

    /** Everything before the park; the deadline can cut it short. */
    protected abstract fun steps(): List<Command>

    /** From the robot's pose [here], so a deadline park starts mid-routine. */
    protected abstract fun parkPath(here: Pose): Path

    override fun configure() {
        val follower = Constants.create(hardwareMap) { robot.hubPower.batteryVolts }
        drive = robot.register(MecanumDriveSubsystem(follower))
        localizer = robot.register(
            LocalizerSubsystem(
                follower,
                isFollowing = drive::isFollowing,
                onFault = { auto.cancel() },
                onStatusFault = {},
                startingPose = start,
                handoffAlliance = alliance,
            ),
        )
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        transfer = robot.register(TransferSubsystem(robot.clock) { turret.nearAim })
        intake = robot.register(IntakeSubsystem())
        flower = robot.register(FlowerSubsystem())
        hive = robot.register(HiveSubsystem())

        val goalLock = GoalLock(alliance, robot.clock)
        turret.defaultCommand = turret.track(
            goal = { yaw -> if (blind) null else goalLock.goal(limelight.tags, yaw) },
            captureNanos = { limelight.captureNanos },
            robotHeading = { drive.pose.heading() },
            robotVelocity = { drive.liveVelocity },
            odometryGoal = { Math.toDegrees(GoalAim.odometryBearingRad(drive.pose, alliance)) },
        )
        shooter.defaultCommand = shooter.forDistance(::goalDistance)
        burst = Burst(robot, shooter, transfer, intake, turret, ::goalDistance, ::waitingOn) { if (blind) "odometry" else "camera" }
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop, ::buildRoutine)
    }

    private fun waitingOn(): List<String> = if (!blind) shotBlockers(shooter, turret) else buildList {
        if (!shooter.atSpeed) add(shooter.offSpeed)
        if (turret.aimMode != AimMode.ODOMETRY || !turret.onTarget) add("turret")
    }

    private fun goalDistance(): Double = turret.goalDistanceIn.takeIf { it.isFinite() } ?: run {
        val goal = GoalAim.odometryGoal(drive.pose, alliance)
        hypot(goal.x() - drive.pose.x(), goal.y() - drive.pose.y())
    }

    protected val slow get() = Constants.foresightConfig.maxPathSpeed.at(RedAutoConfig.gardenSweepSpeed)

    protected fun spun(command: Command): Command = deadline(command, shooter.forDistance(::goalDistance))

    /**
     * [spun] for a step that drives to a shot, at [ShooterSubsystem.preSpin]'s limited speed, so
     * the flywheel isn't still coasting down from a longer distance when it gets there.
     */
    private fun preSpun(command: Command): Command = deadline(command, shooter.preSpin(::goalDistance))

    /** Follows [path], [preSpun]. */
    protected fun drive(path: Path, name: String): Command = preSpun(drive.followCommand(path, name = name))

    /** Follows [path], then [slowPush]es, with the intake collecting and the transfer staging throughout. */
    protected fun collecting(path: Path, name: String): Command = deadline(
        sequential(drive.followCommand(path, name = name), slowPush(drive, name)),
        parallel(intake.collect(), transfer.stage(), shooter.preSpin(::goalDistance)),
    )

    /** Our CELL on the robot's half of the field: the one we shoot at from here. */
    private fun ourCell(): Cell = GoalAim.cellOnHalf(drive.pose, alliance)

    private fun ourCellSeen(): Boolean = GoalAim.cellTags(ourCell(), limelight.tags).isNotEmpty()

    private fun settled(): Boolean {
        val now = robot.clock.nanos()
        seenSinceNs = if (ourCellSeen()) seenSinceNs ?: now else null
        return seenSinceNs?.let { (now - it) / 1e6 >= ThreeTipConfig.settleMs } ?: false
    }

    /**
     * Waits until our CELL on the robot's half has stayed in view for
     * [ThreeTipConfig.settleMs]: the HIVE tipped our way and stopped rocking.
     * Losing the tags restarts the count. At [ThreeTipConfig.blindShotAtMs]
     * it stops waiting and the shot goes [blind].
     */
    private fun waitForTip(name: String): Command = logged(
        "Wait for tip $name",
        sequential(
            instant {
                seenSinceNs = null
                if (!ourCellSeen()) {
                    hive.seen(alliance, far = !ourCell().far)
                    robot.recordEvent("HIVE TIP: wrong way, waiting to shoot $name")
                }
            },
            race(
                sequential(
                    waitUntil(::settled),
                    instant {
                        hive.seen(alliance, far = ourCell().far)
                        robot.recordEvent("HIVE TIP: our way, shooting $name")
                    },
                ),
                sequential(
                    waitUntil { msSinceStart() >= ThreeTipConfig.blindShotAtMs },
                    instant {
                        blind = true
                        robot.recordEvent("HIVE TIP: not seen, shooting $name blind from odometry")
                    },
                ),
            ),
        ),
    )

    protected fun shootAt(at: Pose, name: String, waitForTip: Boolean = true): Command = logged(
        "Shoot $name",
        sequential(
            spun(drive.holdCommand(at, name = "Settle to shoot $name")),
            if (waitForTip) spun(waitForTip(name)) else instant {},
            burst.command(forceAtTimeout = true, timeoutMs = ThreeTipConfig.forceFeedMs),
            instant { blind = false },
        ),
    )

    private fun msSinceStart() = (robot.clock.nanos() - routineStartNs) / 1e6

    private fun buildRoutine(): Command = logged(
        "$routineName routine",
        sequential(
            instant { routineStartNs = robot.clock.nanos() },
            race(
                sequential(logged("Start delay", waitMs(startDelaySec * 1000.0)), *steps().toTypedArray()),
                logged("Park deadline", waitUntil { msSinceStart() >= parkAtMs }),
            ),
            flower.up(),
            lazy { drive.followCommand(parkPath(drive.pose), name = "Park") },
            drive.holdCommand(park, name = "Settle in park"),
            instant { robot.recordEvent("AUTO: complete") },
        ),
    )

    override fun onInitLoop() {
        if (driver.pressed(Button.DPAD_RIGHT)) startDelaySec = (startDelaySec + 1).coerceAtMost(10)
        if (driver.pressed(Button.DPAD_LEFT)) startDelaySec = (startDelaySec - 1).coerceAtLeast(0)
        telemetryBag.section("Auto") { put("start delay s", startDelaySec) }
    }

    override fun onStart() = auto.start()

    override fun onLoop() {
        auto.update()
        telemetryBag.section("Auto") {
            put("alliance", alliance.name)
            put("pose", drive.pose)
            put("mode", drive.driveModeName)
            put("routine running", auto.running)
            put("our CELL", ourCell().name)
            put("our CELL seen", ourCellSeen())
            put("goal distance in", turret.goalDistanceIn, decimals = 1)
            put("ready to fire", waitingOn().isEmpty())
            put("blind (odometry) shot", blind)
        }
    }
}

@Configurable
object ThreeTipConfig {
    /** How long our CELL's tags must stay in view after a tip before shooting, ms. */
    @JvmField var settleMs = 1000.0

    /** Routine time at which a shot still waiting for the tip goes blind, from odometry, ms. */
    @JvmField var blindShotAtMs = 15_000.0

    /** A burst not ready to fire this long after it starts feeds anyway, on target or not (never over `TurretConfig.maxShotOffDeg` off), ms. */
    @JvmField var forceFeedMs = 5_000.0

    /** Routine time at which anything still running stops and the robot parks, ms: the far-side park (39 in) takes about 1.6 s. */
    @JvmField var parkAtMs = 27_000.0

    /** The same for Audience Red and Far Blue 3Tip, whose park (up to 93 in) should take about 3 s. */
    @JvmField var audienceParkAtMs = 25_500.0
}
