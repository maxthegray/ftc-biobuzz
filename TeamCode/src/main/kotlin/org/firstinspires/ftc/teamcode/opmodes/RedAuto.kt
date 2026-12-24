package org.firstinspires.ftc.teamcode.opmodes

import com.bylazar.configurables.annotations.Configurable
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
import org.firstinspires.ftc.teamcode.subsystems.readyToFire
import org.firstinspires.ftc.teamcode.subsystems.shotBlockers
import org.firstinspires.ftc.teamcode.vision.GoalAim
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * The match auto (Red Auto, and Blue Auto turned onto BLUE): shoot the preload, sweep the GARDEN, drive out and
 * check whether the preload tipped our HIVE, then:
 *  - not tipped (tags of our CELL raised at setup in view: RED audience, BLUE far): shoot the GARDEN balls
 *    there to tip it, then cross to the far side;
 *  - tipped (none of them in view; the other CELL is raised): cross to
 *    the far side and shoot them there.
 * Then drive slowly into the far FLOWER with the FLOWER mechanism collecting,
 * shoot, park in the LOADING ZONE. Pickups run the intake and stage the
 * balls; each ends with a [slowPush] into the wall or FLOWER. Each shot settles where it is and fires a [Burst], the same command as teleop's Cross: it feeds once
 * `readyToFire` (camera on a centred goal, at speed), or after `spinUpTimeoutMs` anyway, except
 * that a shot after the preload with no tags in view is skipped: the HIVE has tipped away.
 *
 * The turret tracks our goal all match, pointing from the pose at our CELL
 * on the robot's half of the field until the camera sees it; the flywheel
 * keeps spinning for the camera's goal distance (that CELL's before that). Hands its final pose to
 * the teleop.
 */
@Autonomous(name = "Red Auto", group = "Match")
open class RedAuto : OpModeBase() {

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
    private lateinit var hive: HiveSubsystem
    private lateinit var flower: FlowerSubsystem
    private var hiveTipped = false

    override val initialAlliance: Alliance get() = Alliance.RED

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.flower + Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    // Poses (x, y, heading°) in RED coordinates.
    private val poses get() = alliance.poses()
    private val start get() = poses.of(48.0, 9.0, 180.0)
    private val gardenSweep get() = poses.of(11.5, 9.1, 180.0)
    private val gardenShot get() = poses.of(46.9, 18.8, 90.0)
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
        transfer = robot.register(TransferSubsystem(robot.clock) { turret.nearAim })
        intake = robot.register(IntakeSubsystem())
        hive = robot.register(HiveSubsystem())
        flower = robot.register(FlowerSubsystem())

        val goalLock = GoalLock(alliance, robot.clock)
        turret.defaultCommand = turret.track(
            goal = { yaw -> goalLock.goal(limelight.tags, yaw) },
            captureNanos = { limelight.captureNanos },
            robotHeading = { drive.pose.heading() },
            robotVelocity = { drive.liveVelocity },
            odometryGoal = { Math.toDegrees(GoalAim.odometryBearingRad(drive.pose, alliance)) },
        )
        shooter.defaultCommand = shooter.forDistance(::goalDistance)
        burst = Burst(robot, shooter, transfer, intake, turret, ::goalDistance, { shotBlockers(shooter, turret) })
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop, ::buildRoutine)
    }

    /** The camera's goal distance, or [GoalAim.odometryDistanceIn] without one. */
    private fun goalDistance(): Double = turret.goalDistanceIn.takeIf { it.isFinite() } ?: GoalAim.odometryDistanceIn(drive.pose, alliance)

    /** Slowed to [RedAutoConfig.gardenSweepSpeed] so the intake picks up all four. */
    private fun gardenSweepPath(): Path = line(start, gardenSweep).linear(start, gardenSweep)
        .with(Constants.foresightConfig.maxPathSpeed.at(RedAutoConfig.gardenSweepSpeed))

    private fun toGardenShotPath(): Path = curve(
        gardenSweep,
        poses.of(21.9, 35.4, 0.0),
        gardenShot,
    ).linear(gardenSweep, gardenShot)

    private fun crossToFarSidePath(): Path = curve(
        gardenShot,
        poses.of(11.9, 38.3, 0.0),
        poses.of(24.0, 108.0, 0.0),
        crossToFarSide,
    ).linear(gardenShot, crossToFarSide)

    private fun intoFarFlowerPath(): Path = line(crossToFarSide, intoFarFlower).linear(crossToFarSide, intoFarFlower)
        .with(Constants.foresightConfig.maxPathSpeed.at(RedAutoConfig.gardenSweepSpeed))

    private fun parkInLoadingZonePath(): Path = curve(
        intoFarFlower,
        poses.of(30.0, 126.0, 0.0),
        parkInLoadingZone,
    ).linear(intoFarFlower, parkInLoadingZone)

    /**
     * Runs [command] with the flywheel kept at speed. The routine holds the shooter
     * (its bursts need it), which blocks the shooter's default command until the end.
     */
    private fun spun(command: Command): Command = deadline(command, shooter.forDistance(::goalDistance))

    /**
     * [spun] for a step that drives to a shot, at [ShooterSubsystem.preSpin]'s limited speed, so
     * the flywheel isn't still coasting down from a longer distance when it gets there.
     */
    private fun preSpun(command: Command): Command = deadline(command, shooter.preSpin(::goalDistance))

    /** Follows [path], then [slowPush]es, with the intake collecting and the transfer staging throughout. */
    private fun collecting(path: Path, name: String): Command = deadline(
        sequential(drive.followCommand(path, name = name), slowPush(drive, name)),
        parallel(intake.collect(), transfer.stage(), shooter.preSpin(::goalDistance)),
    )

    /** Holds at [gardenShot] until our CELL on its half (raised at setup) shows or [RedAutoConfig.tipCheckMs] passes; none means tipped. */
    private fun checkHiveTip(): Command {
        val cell = GoalAim.cellOnHalf(gardenShot, alliance)
        val seen = { cellSeen(gardenShot) }
        return logged(
            "Check HIVE tip",
            sequential(
                drive.holdCommand(gardenShot, name = "Settle to check tip"),
                race(waitUntil(seen), waitMs(RedAutoConfig.tipCheckMs)),
                instant {
                    hiveTipped = !seen()
                    hive.seen(alliance, far = cell.far != hiveTipped)
                    robot.recordEvent(if (hiveTipped) "HIVE TIP: tipped, GARDEN shot on the far side" else "HIVE TIP: not tipped, GARDEN shot here")
                },
            ),
        )
    }

    /** Our CELL on [at]'s half shows its tags the right way up: it is the raised one. */
    private fun cellSeen(at: Pose): Boolean = GoalAim.cellTags(GoalAim.cellOnHalf(at, alliance), limelight.tags).isNotEmpty()

    /**
     * Settles at [at], waits [settleMs] once the turret has zeroed (its first
     * swing starts then), and bursts. Unready at the timeout, it feeds anyway if [force]
     * (see [Burst]); with no tags in view the HIVE has tipped away, so it keeps the balls.
     */
    internal fun shootAt(at: Pose, name: String, settleMs: Double = 0.0, force: () -> Boolean = { cellSeen(at) }): Command = logged(
        "Shoot $name",
        sequential(
            spun(drive.holdCommand(at, name = "Settle to shoot $name")),
            spun(logged("Settle wait", sequential(waitUntil { turret.aimMode != AimMode.ZEROING }, waitMs(settleMs)))),
            burst.command(forceAtTimeout = force),
        ),
    )

    private fun buildRoutine(): Command = logged(
        "${alliance.name} Auto routine",
        sequential(
            logged("Start delay", waitMs(startDelaySec * 1000.0)),
            // Our CELL here is raised at setup, seen or not.
            shootAt(start, "preload", RedAutoConfig.preloadSettleMs, force = { true }),
            collecting(gardenSweepPath(), "Sweep GARDEN"),
            preSpun(drive.followCommand(toGardenShotPath(), name = "To GARDEN shot")),
            spun(checkHiveTip()),
            conditional(
                { hiveTipped },
                sequential(
                    preSpun(drive.followCommand(crossToFarSidePath(), name = "Cross to far side")),
                    shootAt(crossToFarSide, "GARDEN on far side"),
                ),
                sequential(
                    shootAt(gardenShot, "GARDEN"),
                    preSpun(drive.followCommand(crossToFarSidePath(), name = "Cross to far side")),
                ),
            ),
            flower.collect(),
            collecting(intoFarFlowerPath(), "Into far FLOWER"),
            flower.up(),
            shootAt(intoFarFlower, "FLOWER"),
            drive.followCommand(parkInLoadingZonePath(), name = "Park in LOADING ZONE"),
            drive.holdCommand(parkInLoadingZone, name = "Settle in LOADING ZONE"),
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
            put("goal distance in", turret.goalDistanceIn, decimals = 1)
            put("ready to fire", readyToFire(shooter, turret))
        }
    }
}

@Autonomous(name = "Blue Auto", group = "Match")
class BlueAuto : RedAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}

/** Red Auto and Blue Auto tuning, live-editable in Panels; takes effect at the next START. */
@Configurable
object RedAutoConfig {
    /** The GARDEN sweep's top speed, as a share of the drive's top speed. */
    @JvmField var gardenSweepSpeed = 0.4

    /** How long to look for our audience CELL's tags before calling the HIVE tipped, ms: 1000 called it tipped when it wasn't. */
    @JvmField var tipCheckMs = 2500.0

    /** Extra wait at the preload shot before the burst once the turret has zeroed, ms: the flywheel and turret had just started, and 3 of 4 missed. */
    @JvmField var preloadSettleMs = 1000.0

    /** The preload burst feeds this much shorter and closes the aperture when it stops, ms, to keep the last ball. */
    @JvmField var preloadFeedCutMs = 500.0

    /** Forward power of the slow push into the wall or FLOWER at the end of each pickup. */
    @JvmField var pushPower = 0.2

    /** How long that push lasts, ms. */
    @JvmField var pushMs = 1500.0
}

/** A slow push forward at [RedAutoConfig.pushPower] for [RedAutoConfig.pushMs], to finish a pickup against the wall or FLOWER. */
internal fun slowPush(drive: MecanumDriveSubsystem, name: String): Command =
    race(drive.pushCommand(RedAutoConfig.pushPower, name = "$name push"), waitMs(RedAutoConfig.pushMs))
