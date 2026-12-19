package org.firstinspires.ftc.teamcode.opmodes

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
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
 * RED auto from the audience side (3tip first.pp), assuming our partner tips
 * the HIVE back to us: the preload tips it, then every later volley waits
 * until our audience CELL's tags have been in view again (tipped back) for
 * [AudienceRed3TipConfig.settleMs] before it fires. Shoot the preload, sweep the GARDEN, shoot, collect at the RED
 * alliance FLOWER, shoot, park. Each pickup ends with a slow push into the
 * wall/FLOWER. At [AudienceRed3TipConfig.parkAtMs] whatever is running stops
 * and the robot parks from where it is. Shots and the turret work as in [RedAuto].
 */
@Autonomous(name = "Audience Red 3Tip Assumption", group = "Match")
class AudienceRed3TipAuto : OpModeBase() {

    private lateinit var drive: MecanumDriveSubsystem
    private lateinit var localizer: LocalizerSubsystem
    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var flower: FlowerSubsystem
    private lateinit var hive: HiveSubsystem
    // Picked on dpad left/right during init.
    private var startDelaySec = 0
    private lateinit var auto: AutoRoutine
    private lateinit var burst: Burst
    private var routineStartNs = 0L

    override val initialAlliance: Alliance get() = Alliance.RED

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.flower +
            Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    // Poses (x, y, heading°) in RED coordinates.
    private val poses get() = alliance.poses()
    private val start get() = poses.of(55.6, 8.8, 90.0)
    private val preloadShot get() = poses.of(56.1, 30.7, 90.0)
    private val toGarden get() = poses.of(22.9, 9.8, 180.0)
    private val gardenSweep get() = poses.of(9.4, 9.4, 180.0)
    private val gardenShot get() = poses.of(46.2, 21.9, 90.0)
    private val toFlower get() = poses.of(18.9, 46.3, 180.0)
    private val intoFlower get() = poses.of(10.0, 46.4, 180.0)
    private val flowerShot get() = poses.of(60.8, 21.4, 90.0)
    // Heading: the park curve's tangent at its end.
    private val park get() = poses.of(11.8, 94.5, 95.8)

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

    private val slow get() = Constants.foresightConfig.maxPathSpeed.at(RedAutoConfig.gardenSweepSpeed)

    private fun preloadShotPath(): Path = line(start, preloadShot).linear(start, preloadShot)
    private fun toGardenPath(): Path = line(preloadShot, toGarden).linear(preloadShot, toGarden)
    private fun gardenSweepPath(): Path = line(toGarden, gardenSweep).tangent().with(slow)
    private fun gardenShotPath(): Path = line(gardenSweep, gardenShot).linear(gardenSweep, gardenShot)
    private fun toFlowerPath(): Path = line(gardenShot, toFlower).linear(gardenShot, toFlower)
    private fun intoFlowerPath(): Path = line(toFlower, intoFlower).linear(toFlower, intoFlower).with(slow)
    private fun flowerShotPath(): Path = line(intoFlower, flowerShot).linear(intoFlower, flowerShot)

    /** From wherever the robot is, so a deadline park starts mid-routine. */
    private fun parkPath(): Path {
        val here = drive.pose
        return curve(here, poses.of(17.2, 41.0, 0.0), park).tangent()
    }

    private fun spun(command: Command): Command = deadline(command, shooter.forDistance(::goalDistance))

    private fun collect(): Command = parallel(intake.collect(), transfer.stage(), shooter.forDistance(::goalDistance))

    /** The path, then a slow push forward for [AudienceRed3TipConfig.pushMs], the intake running throughout. */
    private fun collecting(path: Path, name: String): Command = deadline(
        sequential(
            drive.followCommand(path, name = name),
            race(drive.pushCommand(AudienceRed3TipConfig.pushPower, name = "$name push"), waitMs(AudienceRed3TipConfig.pushMs)),
        ),
        collect(),
    )

    private fun audienceCellSeen(): Boolean {
        val audience = Cell.entries.first { it.alliance == alliance && !it.far }
        return GoalAim.cellTags(audience, limelight.tags).isNotEmpty()
    }

    /**
     * Waits until our audience CELL's tags have stayed in view for
     * [AudienceRed3TipConfig.settleMs]: the HIVE tipped back to our side and
     * stopped rocking. Losing them restarts the count.
     */
    private fun waitForTipBack(name: String): Command = logged(
        "Wait for tip back $name",
        sequential(
            instant {
                if (!audienceCellSeen()) {
                    hive.seen(alliance, far = true)
                    robot.recordEvent("HIVE TIP: tipped, waiting to shoot $name")
                }
            },
            instant { seenSinceNs = null },
            waitUntil(::settled),
            instant {
                hive.seen(alliance, far = false)
                robot.recordEvent("HIVE TIP: not tipped, shooting $name")
            },
        ),
    )

    private var seenSinceNs: Long? = null

    private fun settled(): Boolean {
        val now = robot.clock.nanos()
        seenSinceNs = if (audienceCellSeen()) seenSinceNs ?: now else null
        return seenSinceNs?.let { (now - it) / 1e6 >= AudienceRed3TipConfig.settleMs } ?: false
    }

    private fun shootAt(at: Pose, name: String, waitForTip: Boolean = true): Command = logged(
        "Shoot $name",
        sequential(
            spun(drive.holdCommand(at, name = "Settle to shoot $name")),
            if (waitForTip) spun(waitForTipBack(name)) else instant {},
            burst.command(),
        ),
    )

    private fun msSinceStart() = (robot.clock.nanos() - routineStartNs) / 1e6

    private fun buildRoutine(): Command = logged(
        "Audience Red 3Tip routine",
        race(
            sequential(
                instant { routineStartNs = robot.clock.nanos() },
                race(
                    sequential(
                        logged("Start delay", waitMs(startDelaySec * 1000.0)),
                        spun(drive.followCommand(preloadShotPath(), name = "To preload shot")),
                        shootAt(preloadShot, "preload", waitForTip = false),
                        spun(drive.followCommand(toGardenPath(), name = "To GARDEN")),
                        collecting(gardenSweepPath(), "Sweep GARDEN"),
                        spun(drive.followCommand(gardenShotPath(), name = "To GARDEN shot")),
                        shootAt(gardenShot, "GARDEN"),
                        flower.collect(),
                        spun(drive.followCommand(toFlowerPath(), name = "To FLOWER")),
                        collecting(intoFlowerPath(), "Into FLOWER"),
                        flower.up(),
                        spun(drive.followCommand(flowerShotPath(), name = "To FLOWER shot")),
                        shootAt(flowerShot, "FLOWER"),
                    ),
                    logged("Park deadline", waitUntil { msSinceStart() >= AudienceRed3TipConfig.parkAtMs }),
                ),
                flower.up(),
                lazy { drive.followCommand(parkPath(), name = "Park") },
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
            put("audience CELL seen", audienceCellSeen())
            put("goal distance in", turret.goalDistanceIn, decimals = 1)
            put("ready to fire", readyToFire(shooter, turret))
        }
    }
}

@Configurable
object AudienceRed3TipConfig {
    /** Forward power of the slow push into the wall or FLOWER at the end of each pickup. */
    @JvmField var pushPower = 0.2

    /** How long that push lasts, ms. */
    @JvmField var pushMs = 1500.0

    /** How long our audience CELL's tags must stay in view after a tip back before shooting, ms. */
    @JvmField var settleMs = 1000.0

    /** Routine time at which anything still running stops and the robot parks, ms. */
    @JvmField var parkAtMs = 28_000.0
}
