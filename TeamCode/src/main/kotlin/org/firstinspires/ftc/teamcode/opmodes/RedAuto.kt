package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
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
import java.util.Locale
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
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
 * The match auto for RED: shoot the preload from the start, sweep the GARDEN
 * and shoot, drive into the far FLOWER and shoot, park in the LOADING ZONE.
 * Each place holds four balls, so a pickup is done when its path is.
 *
 * All match long the turret tracks our goal, and before the camera has seen
 * it points at our HIVE's pivot from the pose; the flywheel keeps spinning
 * for the camera's goal distance (the pivot's before that). A shot feeds for
 * [ShotTuningConfig.feedMs] once `readyToFire` (at speed, on a centred goal).
 * Only the camera's goal fires: the raised CELL can only be seen from one
 * side, so a shot that isn't ready within [SHOT_TIMEOUT_MS] is skipped and its
 * balls are kept for the next spot. Hands its final pose to the teleop.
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
    private var shot = 0
    private var feedNs: Long? = null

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
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop, ::buildRoutine)
    }

    /** The camera's goal distance, or the HIVE pivot's from the pose before it has one. */
    private fun goalDistance(): Double = turret.goalDistanceIn.takeIf { it.isFinite() } ?: run {
        val pivot = GoalAim.pivot(alliance)
        hypot(pivot.x() - drive.pose.x(), pivot.y() - drive.pose.y())
    }

    private fun gardenSweepPath(): Path = line(start, gardenSweep).linear(start, gardenSweep)

    private fun crossToFarSidePath(): Path = curve(
        gardenSweep,
        poses.of(26.0, 40.0, 0.0),
        poses.of(24.0, 108.0, 0.0),
        crossToFarSide,
    ).linear(gardenSweep, crossToFarSide)

    private fun intoFarFlowerPath(): Path = line(crossToFarSide, intoFarFlower).linear(crossToFarSide, intoFarFlower)

    private fun parkInLoadingZonePath(): Path = curve(
        intoFarFlower,
        poses.of(30.0, 126.0, 0.0),
        parkInLoadingZone,
    ).linear(intoFarFlower, parkInLoadingZone)

    /** Follows [path] with the intake collecting and the transfer staging, ending with the path. */
    private fun collecting(path: Path, name: String): Command =
        deadline(drive.followCommand(path, name = name), parallel(intake.collect(), transfer.stage()))

    private fun msSince(ns: Long) = (robot.clock.nanos() - ns) / 1e6

    private fun feeding(): Boolean {
        if (feedNs == null && readyToFire(shooter, turret)) {
            feedNs = robot.clock.nanos()
            robot.recordEvent(
                String.format(
                    Locale.US, "SHOT %d distance=%.1f rpm=%.0f target=%.0f aimError=%.2f",
                    shot, turret.goalDistanceIn, shooter.rpm, shooter.targetRpm, turret.aimErrorDeg,
                ),
            )
        }
        return feedNs?.let { msSince(it) < ShotTuningConfig.feedMs } ?: false
    }

    /** Feeds the whole mag once ready, or gives up after [SHOT_TIMEOUT_MS] without a goal (balls kept). */
    private fun shoot(name: String): Command =
        logged(
            name,
            sequential(
                instant {
                    shot++
                    feedNs = null
                },
                race(
                    waitUntil { feedNs?.let { msSince(it) >= ShotTuningConfig.feedMs + ShotTuningConfig.tailMs } ?: false },
                    sequential(
                        waitMs(SHOT_TIMEOUT_MS),
                        waitUntil { feedNs == null },
                        instant { robot.recordEvent("SHOT $shot skipped: never ready") },
                    ),
                    transfer.feed(::feeding),
                    feedWhile(::feeding, intake.collect()),
                ),
            ),
        )

    private fun buildRoutine(): Command = logged(
        "Red Auto routine",
        race(
            sequential(
                logged("Start delay", waitMs(startDelaySec * 1000.0)),
                shoot("Shoot preload"),
                collecting(gardenSweepPath(), "Sweep GARDEN"),
                drive.holdCommand(gardenSweep, name = "Settle in GARDEN"),
                shoot("Shoot GARDEN"),
                drive.followCommand(crossToFarSidePath(), name = "Cross to far side"),
                collecting(intoFarFlowerPath(), "Into far FLOWER"),
                drive.holdCommand(intoFarFlower, name = "Settle at far FLOWER"),
                shoot("Shoot FLOWER"),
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

    private companion object {
        const val SHOT_TIMEOUT_MS = 2_500.0
    }
}
