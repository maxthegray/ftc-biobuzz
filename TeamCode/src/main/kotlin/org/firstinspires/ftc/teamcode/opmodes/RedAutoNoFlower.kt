package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.conditional
import com.pedropathing.ivy.commands.Commands.instant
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
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.subsystems.AimMode
import org.firstinspires.ftc.teamcode.subsystems.HiveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.readyToFire
import org.firstinspires.ftc.teamcode.vision.GoalAim
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * Red Auto (and Blue Auto No Flower, turned onto BLUE) without the FLOWER pickup (finalnoflowerpushpathnamed.pp): shoot the
 * preload, sweep the GARDEN, swing out and back in facing the wall (Path 2,
 * Path 3; ending with a [slowPush] into the wall), drive back to the preload
 * spot and check whether the HIVE tipped. Not tipped: shoot the GARDEN balls
 * there to tip it. Then cross, push up the RED wall and back out; tipped, shoot them
 * from the far side. Park.
 * Shots and the turret work as in [RedAuto].
 */
@Autonomous(name = "Red Auto No Flower", group = "Match")
open class RedAutoNoFlower : OpModeBase() {

    private lateinit var drive: MecanumDriveSubsystem
    private lateinit var localizer: LocalizerSubsystem
    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var hive: HiveSubsystem
    // Picked on dpad left/right during init.
    private var startDelaySec = 0
    private var hiveTipped = false
    private var shotDone = false
    private lateinit var auto: AutoRoutine
    private lateinit var burst: Burst

    override val initialAlliance: Alliance get() = Alliance.RED

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    // Poses (x, y, heading°) in RED coordinates.
    private val poses get() = alliance.poses()
    private val start get() = poses.of(48.0, 9.0, 180.0)
    private val gardenSweep get() = poses.of(46.2, 8.74, 180.0)
    private val gardenTurn get() = poses.of(6.7, 18.2, 270.0)
    private val gardenWall get() = poses.of(6.74, 11.3, 270.0)
    private val crossToPush get() = poses.of(13.3, 67.0, 0.0)
    private val push get() = poses.of(12.62, 75.6, 0.0)
    private val backOut get() = poses.of(33.67, 75.88, 0.0)
    private val shootPose get() = poses.of(46.8, 119.2, 270.0)
    private val park get() = poses.of(11.1, 121.6, 0.0)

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
        hive = robot.register(HiveSubsystem())

        val goalLock = GoalLock(alliance, robot.clock)
        turret.defaultCommand = turret.track(
            goal = { yaw -> goalLock.goal(limelight.tags, yaw) },
            captureNanos = { limelight.captureNanos },
            robotHeading = { drive.pose.heading() },
            robotVelocity = { drive.liveVelocity },
            odometryGoal = { Math.toDegrees(GoalAim.odometryBearingRad(drive.pose, alliance)) },
            preferredDeg = { Math.toDegrees(GoalAim.odometryBearingRad(if (shotDone) shootPose else start, alliance)) },
        )
        shooter.defaultCommand = shooter.forDistance(::goalDistance)
        burst = Burst(robot, shooter, transfer, intake, turret, ::goalDistance, { readyToFire(shooter, turret) })
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop, ::buildRoutine)
    }

    private fun goalDistance(): Double = turret.goalDistanceIn.takeIf { it.isFinite() } ?: run {
        val goal = GoalAim.odometryGoal(drive.pose, alliance)
        hypot(goal.x() - drive.pose.x(), goal.y() - drive.pose.y())
    }

    private fun gardenSweepPath(): Path = line(start, gardenSweep).linear(start, gardenSweep)

    /** Swings back out and turns to face the wall (Path 2), at full speed. */
    private fun gardenTurnPath(): Path =
        curve(gardenSweep, poses.of(32.59, 42.2, 0.0), gardenTurn).linear(gardenSweep, gardenTurn)

    /** Into the wall facing it (Path 3), slowed to [RedAutoConfig.gardenSweepSpeed] for the intake. */
    private fun gardenWallPath(): Path = line(gardenTurn, gardenWall).linear(gardenTurn, gardenWall)
        .with(Constants.foresightConfig.maxPathSpeed.at(RedAutoConfig.gardenSweepSpeed))

    /** Back to where the preload was shot, the spot that sees our CELL raised at setup, to check the tip. */
    private fun toTipCheckPath(): Path =
        curve(gardenWall, poses.of(27.0, 26.0, 0.0), start).linear(gardenWall, start)

    private fun crossToPushPath(): Path =
        curve(start, poses.of(30.9, 34.5, 0.0), crossToPush).linear(start, crossToPush)

    private fun pushPath(): Path = line(crossToPush, push).linear(crossToPush, push)

    private fun backOutPath(): Path = line(push, backOut).tangent()

    private fun shootPosePath(): Path =
        curve(backOut, poses.of(18.63, 109.2, 0.0), shootPose).linear(backOut, shootPose)

    private fun parkPath(): Path =
        curve(shootPose, poses.of(28.7, 118.0, 0.0), park).linear(shootPose, park)

    /**
     * Runs [command] with the flywheel kept at speed. The routine holds the shooter
     * (its bursts need it), which blocks the shooter's default command until the end.
     */
    private fun spun(command: Command): Command = deadline(command, shooter.forDistance(::goalDistance))

    /** Follows [path], which runs into or along a wall, giving up after [RedAutoConfig.wallPathTimeoutMs]. */
    private fun intoWall(path: Path, name: String): Command =
        race(drive.followCommand(path, name = name), logged("$name timeout", waitMs(RedAutoConfig.wallPathTimeoutMs)))

    /** Runs [steps] in turn, then [slowPush]es, with the intake collecting and the transfer staging throughout. */
    private fun collecting(name: String, vararg steps: Command): Command = deadline(
        sequential(*steps, slowPush(drive, name)),
        parallel(intake.collect(), transfer.stage(), shooter.forDistance(::goalDistance)),
    )

    /** Holds at [at] until our CELL on its half (raised at setup) shows or [RedAutoConfig.tipCheckMs] passes; none means tipped. */
    private fun checkHiveTip(at: Pose): Command {
        val cell = GoalAim.cellOnHalf(at, alliance)
        val seen = { GoalAim.cellTags(cell, limelight.tags).isNotEmpty() }
        return logged(
            "Check HIVE tip",
            sequential(
                drive.holdCommand(at, name = "Settle to check tip"),
                race(waitUntil(seen), waitMs(RedAutoConfig.tipCheckMs)),
                instant {
                    hiveTipped = !seen()
                    hive.seen(alliance, far = cell.far != hiveTipped)
                    robot.recordEvent(if (hiveTipped) "HIVE TIP: tipped, GARDEN shot on the far side" else "HIVE TIP: not tipped, GARDEN shot here")
                },
            ),
        )
    }

    /**
     * Settles at [at], waits [settleMs] once the turret has zeroed (its first
     * swing starts then), and bursts; unready at the timeout, it feeds anyway
     * unless the turret is far off its aim (see [Burst]).
     */
    private fun shootAt(at: Pose, name: String, settleMs: Double = 0.0, burst: Command = this.burst.command(forceAtTimeout = true)): Command = logged(
        "Shoot $name",
        sequential(
            spun(drive.holdCommand(at, name = "Settle to shoot $name")),
            spun(logged("Settle wait", sequential(waitUntil { turret.aimMode != AimMode.ZEROING }, waitMs(settleMs)))),
            burst,
        ),
    )

    private fun buildRoutine(): Command = logged(
        "${alliance.name} Auto No Flower routine",
        race(
            sequential(
                instant { shotDone = false },
                logged("Start delay", waitMs(startDelaySec * 1000.0)),
                shootAt(
                    start,
                    "preload",
                    RedAutoConfig.preloadSettleMs,
                    burst.command(
                        feedMs = (ShotTuningConfig.feedMs - RedAutoConfig.preloadFeedCutMs).coerceAtLeast(0.0),
                        closeAfterFeed = true,
                        forceAtTimeout = true,
                    ),
                ),
                collecting(
                    "Sweep GARDEN",
                    drive.followCommand(gardenSweepPath(), name = "Sweep GARDEN"),
                    logged("GARDEN wait", waitMs(GARDEN_WAIT_MS)),
                    drive.followCommand(gardenTurnPath(), name = "GARDEN turn"),
                    intoWall(gardenWallPath(), "GARDEN wall"),
                ),
                spun(drive.followCommand(toTipCheckPath(), name = "To tip check")),
                spun(checkHiveTip(start)),
                conditional({ !hiveTipped }, shootAt(start, "GARDEN"), instant {}),
                instant { shotDone = true },
                spun(drive.followCommand(crossToPushPath(), name = "Cross to push")),
                spun(intoWall(pushPath(), "Push")),
                spun(drive.followCommand(backOutPath(), name = "Back out")),
                spun(drive.followCommand(shootPosePath(), name = "To shoot pose")),
                conditional({ hiveTipped }, shootAt(shootPose, "GARDEN on far side"), instant {}),
                drive.followCommand(parkPath(), name = "Park"),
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
            put("goal distance in", turret.goalDistanceIn, decimals = 1)
            put("ready to fire", readyToFire(shooter, turret))
        }
    }
}

@Autonomous(name = "Blue Auto No Flower", group = "Match")
class BlueAutoNoFlower : RedAutoNoFlower() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}

/** Pause after the first GARDEN sweep, as the .pp's 400 ms wait, before swinging out. */
private const val GARDEN_WAIT_MS = 400.0
