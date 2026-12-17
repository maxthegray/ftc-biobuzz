package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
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
 * The match auto for RED: shoot the preload, sweep the GARDEN, shoot, drive
 * into the far FLOWER, shoot, park in the LOADING ZONE. Pickup paths run the
 * intake and stage the balls; each place holds four, so a pickup is done when
 * its path is. Each shot drives to its shooting position, settles and fires
 * a [Burst], the same command as teleop's Cross: it feeds once
 * `readyToFire` (camera on a centred goal, at speed), or ends unfed after
 * `spinUpTimeoutMs` when the raised CELL can't be seen from there.
 *
 * The turret tracks our goal all match, pointing at our HIVE's pivot from
 * the pose until the camera sees it; the flywheel keeps spinning for the
 * camera's goal distance (the pivot's before that). Hands its final pose to
 * the teleop.
 */
@Autonomous(name = "Red Auto", group = "Match")
class RedAuto : OpModeBase() {

    private lateinit var drive: MecanumDriveSubsystem
    private lateinit var localizer: LocalizerSubsystem
    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    // Picked on dpad left/right during init.
    private var startDelaySec = 0
    private lateinit var auto: AutoRoutine
    private lateinit var burst: Burst

    override val initialAlliance: Alliance get() = Alliance.RED

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    // Poses (x, y, heading°) in RED coordinates.
    private val poses get() = alliance.poses()
    private val start get() = poses.of(48.0, 9.0, 180.0)
    private val gardenSweep get() = poses.of(10.0, 10.0, 180.0)
    private val crossToFarSide get() = poses.of(48.0, 124.0, 90.0)
    // Not 129: the FLOWER stopped the old test chassis at y ≈ 128.8, short of where Pedro ends the path.
    private val intoFarFlower get() = poses.of(48.0, 128.0, 90.0)
    private val parkInLoadingZone get() = alliance.mirror(RobotConfig.Match.PARK_RED)

    // Shooting positions. Placeholders: where each pickup ends.
    private val shootPreload get() = start
    private val shootGarden get() = gardenSweep
    private val shootFlower get() = intoFarFlower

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

        val goalLock = GoalLock(alliance, robot.clock)
        turret.defaultCommand = turret.track(
            goal = { yaw -> goalLock.goal(limelight.tags, yaw) },
            captureNanos = { limelight.captureNanos },
            robotHeading = { drive.pose.heading() },
            robotVelocity = { drive.liveVelocity },
            odometryGoal = { Math.toDegrees(GoalAim.pivotBearingRad(drive.pose, alliance)) },
        )
        shooter.defaultCommand = shooter.forDistance(::goalDistance)
        burst = Burst(robot, shooter, transfer, intake, turret, ::goalDistance, { readyToFire(shooter, turret) })
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop, ::buildRoutine)
    }

    /** The camera's goal distance, or the HIVE pivot's from the pose before it has one. */
    private fun goalDistance(): Double = turret.goalDistanceIn.takeIf { it.isFinite() } ?: run {
        val pivot = GoalAim.pivot(alliance)
        hypot(pivot.x() - drive.pose.x(), pivot.y() - drive.pose.y())
    }

    private fun gardenSweepPath(): Path = line(shootPreload, gardenSweep).linear(shootPreload, gardenSweep)

    private fun crossToFarSidePath(): Path = curve(
        shootGarden,
        poses.of(26.0, 40.0, 0.0),
        poses.of(24.0, 108.0, 0.0),
        crossToFarSide,
    ).linear(shootGarden, crossToFarSide)

    private fun intoFarFlowerPath(): Path = line(crossToFarSide, intoFarFlower).linear(crossToFarSide, intoFarFlower)

    private fun parkInLoadingZonePath(): Path = curve(
        shootFlower,
        poses.of(30.0, 126.0, 0.0),
        parkInLoadingZone,
    ).linear(shootFlower, parkInLoadingZone)

    /** Follows [path] with the intake collecting and the transfer staging, ending with the path. */
    private fun collecting(path: Path, name: String): Command =
        deadline(drive.followCommand(path, name = name), parallel(intake.collect(), transfer.stage()))

    /** Drives from [from] to the shooting position [at] (or just settles there), then fires a burst. */
    private fun shootAt(from: Pose, at: Pose, name: String): Command = logged(
        "Shoot $name",
        sequential(
            if (hypot(at.x() - from.x(), at.y() - from.y()) < 1.0) {
                drive.holdCommand(at, name = "Settle to shoot $name")
            } else {
                drive.followCommand(line(from, at).linear(from, at), holdEnd = true, name = "To shoot $name")
            },
            burst.command(),
        ),
    )

    private fun buildRoutine(): Command = logged(
        "Red Auto routine",
        race(
            sequential(
                logged("Start delay", waitMs(startDelaySec * 1000.0)),
                shootAt(start, shootPreload, "preload"),
                collecting(gardenSweepPath(), "Sweep GARDEN"),
                shootAt(gardenSweep, shootGarden, "GARDEN"),
                drive.followCommand(crossToFarSidePath(), name = "Cross to far side"),
                collecting(intoFarFlowerPath(), "Into far FLOWER"),
                shootAt(intoFarFlower, shootFlower, "FLOWER"),
                drive.followCommand(parkInLoadingZonePath(), name = "Park in LOADING ZONE"),
                drive.holdCommand(parkInLoadingZone, name = "Settle in LOADING ZONE"),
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
