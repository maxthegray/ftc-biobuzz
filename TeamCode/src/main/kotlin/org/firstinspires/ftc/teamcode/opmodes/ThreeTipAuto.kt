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
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.HiveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.readyToFire
import org.firstinspires.ftc.teamcode.vision.Cell
import org.firstinspires.ftc.teamcode.vision.GoalAim
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * The 3tip-assumption autos: we assume our partner tips the HIVE our way, so
 * a shot that needs it waits until our CELL on the robot's half has stayed in
 * view for [ThreeTipConfig.settleMs]. Each pickup ends with a slow push into
 * the wall/FLOWER. At [ThreeTipConfig.parkAtMs] whatever is running stops and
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

    override val initialAlliance: Alliance get() = Alliance.RED

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.flower +
            Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    protected val poses get() = alliance.poses()
    protected abstract val start: Pose
    protected abstract val park: Pose
    protected abstract val routineName: String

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
        transfer = robot.register(TransferSubsystem(robot.clock))
        intake = robot.register(IntakeSubsystem())
        flower = robot.register(FlowerSubsystem())
        hive = robot.register(HiveSubsystem())

        val goalLock = GoalLock(alliance, robot.clock)
        turret.defaultCommand = turret.track(
            goal = { yaw -> goalLock.goal(limelight.tags, yaw) },
            captureNanos = { limelight.captureNanos },
            robotHeading = { drive.pose.heading() },
            robotVelocity = { drive.liveVelocity },
            odometryGoal = { Math.toDegrees(GoalAim.odometryBearingRad(drive.pose, alliance)) },
        )
        shooter.defaultCommand = shooter.forDistance(::goalDistance)
        burst = Burst(robot, shooter, transfer, intake, turret, ::goalDistance, { readyToFire(shooter, turret) })
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop, ::buildRoutine)
    }

    private fun goalDistance(): Double = turret.goalDistanceIn.takeIf { it.isFinite() } ?: run {
        val goal = GoalAim.odometryGoal(drive.pose, alliance)
        hypot(goal.x() - drive.pose.x(), goal.y() - drive.pose.y())
    }

    protected val slow get() = Constants.foresightConfig.maxPathSpeed.at(RedAutoConfig.gardenSweepSpeed)

    protected fun spun(command: Command): Command = deadline(command, shooter.forDistance(::goalDistance))

    /** [path] with the flywheel kept at speed. */
    protected fun drive(path: Path, name: String): Command = spun(drive.followCommand(path, name = name))

    /** The path, then a slow push forward for [ThreeTipConfig.pushMs], the intake running throughout. */
    protected fun collecting(path: Path, name: String): Command = deadline(
        sequential(
            drive.followCommand(path, name = name),
            race(drive.pushCommand(ThreeTipConfig.pushPower, name = "$name push"), waitMs(ThreeTipConfig.pushMs)),
        ),
        parallel(intake.collect(), transfer.stage(), shooter.forDistance(::goalDistance)),
    )

    /** Our CELL on the robot's half of the field: the one we shoot at from here. */
    private fun ourCell(): Cell {
        val far = drive.pose.y() > RobotConfig.Field.LENGTH_INCHES / 2.0
        return Cell.entries.first { it.alliance == alliance && it.far == far }
    }

    private fun ourCellSeen(): Boolean = GoalAim.cellTags(ourCell(), limelight.tags).isNotEmpty()

    private fun settled(): Boolean {
        val now = robot.clock.nanos()
        seenSinceNs = if (ourCellSeen()) seenSinceNs ?: now else null
        return seenSinceNs?.let { (now - it) / 1e6 >= ThreeTipConfig.settleMs } ?: false
    }

    /**
     * Waits until our CELL on the robot's half has stayed in view for
     * [ThreeTipConfig.settleMs]: the HIVE tipped our way and stopped rocking.
     * Losing the tags restarts the count.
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
            waitUntil(::settled),
            instant {
                hive.seen(alliance, far = ourCell().far)
                robot.recordEvent("HIVE TIP: our way, shooting $name")
            },
        ),
    )

    protected fun shootAt(at: Pose, name: String, waitForTip: Boolean = true): Command = logged(
        "Shoot $name",
        sequential(
            spun(drive.holdCommand(at, name = "Settle to shoot $name")),
            if (waitForTip) spun(waitForTip(name)) else instant {},
            burst.command(),
        ),
    )

    private fun msSinceStart() = (robot.clock.nanos() - routineStartNs) / 1e6

    private fun buildRoutine(): Command = logged(
        "$routineName routine",
        race(
            sequential(
                instant { routineStartNs = robot.clock.nanos() },
                race(
                    sequential(logged("Start delay", waitMs(startDelaySec * 1000.0)), *steps().toTypedArray()),
                    logged("Park deadline", waitUntil { msSinceStart() >= ThreeTipConfig.parkAtMs }),
                ),
                flower.up(),
                lazy { drive.followCommand(parkPath(drive.pose), name = "Park") },
                drive.holdCommand(park, name = "Settle in park"),
                instant { robot.recordEvent("AUTO: complete") },
            ),
            logged("Routine time limit", waitMs(29_000.0)),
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
            put("ready to fire", readyToFire(shooter, turret))
        }
    }
}

@Configurable
object ThreeTipConfig {
    /** Forward power of the slow push into the wall or FLOWER at the end of each pickup. */
    @JvmField var pushPower = 0.2

    /** How long that push lasts, ms. */
    @JvmField var pushMs = 1500.0

    /** How long our CELL's tags must stay in view after a tip before shooting, ms. */
    @JvmField var settleMs = 1000.0

    /** Routine time at which anything still running stops and the robot parks, ms. */
    @JvmField var parkAtMs = 28_000.0
}
