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
import com.qualcomm.robotcore.hardware.AnalogInput
import org.firstinspires.ftc.teamcode.RobotConfig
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
 * Base for the match autos: the whole robot, the start delay (dpad left/right
 * during init) and the steps they share. An auto adds its poses, paths and [steps].
 *
 * The turret tracks our goal all match, pointing from the pose at our CELL
 * on the robot's half of the field until the camera sees it; the flywheel
 * keeps spinning for the camera's goal distance (that CELL's before that).
 * The start pose is written to the Pinpoint at INIT (place the robot first).
 * Only a lost pose cancels the routine; Pinpoint status problems are just
 * logged. The final pose is handed to the teleop.
 */
abstract class MatchAuto : OpModeBase() {

    protected lateinit var drive: MecanumDriveSubsystem
        private set
    private lateinit var localizer: LocalizerSubsystem
    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    protected lateinit var flower: FlowerSubsystem
        private set
    protected lateinit var hive: HiveSubsystem
        private set
    protected lateinit var burst: Burst
        private set
    private lateinit var auto: AutoRoutine
    private var startDelaySec = 0

    /** What the last [checkHiveTip] saw. */
    protected var hiveTipped = false
        private set

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.mechanisms + Preflight.flower +
            Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    /** Maps poses (x, y, heading°) in RED coordinates onto our alliance. */
    protected val poses get() = alliance.poses()

    /** Names the routine in the log. */
    protected abstract val routineName: String
    protected abstract val start: Pose

    /** What the auto does after the start delay, in order. */
    protected abstract fun steps(): List<Command>

    /** The start delay and [steps]. */
    protected open fun routine(): Command =
        sequential(logged("Start delay", waitMs(startDelaySec * 1000.0)), *steps().toTypedArray())

    /** Aim and shoot from the pose, the camera ignored. */
    protected open val blind: Boolean get() = false

    /** See `preferredDeg` in [TurretSubsystem.track]. */
    protected open fun preferredTurretDeg(): Double = Double.NaN

    final override fun configure() {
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
            preferredDeg = ::preferredTurretDeg,
        )
        shooter.defaultCommand = shooter.forDistance(::goalDistance)
        burst = Burst(robot, shooter, transfer, intake, turret, ::goalDistance, ::waitingOn) { if (blind) "odometry" else "camera" }
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop) {
            logged("$routineName routine", sequential(routine(), instant { robot.recordEvent("AUTO: complete") }))
        }
    }

    /** The camera's goal distance, or [GoalAim.odometryDistanceIn] without one. */
    private fun goalDistance(): Double = turret.goalDistanceIn.takeIf { it.isFinite() } ?: GoalAim.odometryDistanceIn(drive.pose, alliance)

    private fun waitingOn(): List<String> = if (!blind) shotBlockers(shooter, turret) else buildList {
        if (!shooter.atSpeed) add(shooter.offSpeed)
        if (turret.aimMode != AimMode.ODOMETRY || !turret.onTarget) add("turret")
    }

    /** Slows a path to [AutoConfig.gardenSweepSpeed], for the intake to pick up every ball. */
    protected val slow get() = Constants.foresightConfig.maxPathSpeed.at(AutoConfig.gardenSweepSpeed)

    /**
     * Runs [command] with the flywheel kept at speed. The routine holds the shooter
     * (its bursts need it), which blocks the shooter's default command until the end.
     */
    protected fun spun(command: Command): Command = deadline(command, shooter.forDistance(::goalDistance))

    /**
     * Follows [path] to a shot. The flywheel spins at [ShooterSubsystem.preSpin]'s limited speed,
     * so it isn't still coasting down from a longer distance when it gets there.
     */
    protected fun drive(path: Path, name: String): Command =
        deadline(drive.followCommand(path, name = name), shooter.preSpin(::goalDistance))

    /** Follows [path], [collecting]. */
    protected fun collecting(path: Path, name: String): Command = collecting(name, drive.followCommand(path, name = name))

    /**
     * Runs [steps] in turn, then a slow push forward into the wall or FLOWER, with the
     * intake collecting and the transfer staging throughout.
     */
    protected fun collecting(name: String, vararg steps: Command, pushMs: Double = AutoConfig.pushMs): Command = deadline(
        sequential(*steps, race(drive.pushCommand(AutoConfig.pushPower, name = "$name push"), waitMs(pushMs))),
        parallel(intake.collect(), transfer.stage(), shooter.preSpin(::goalDistance)),
    )

    /** Our CELL on [at]'s half shows its tags the right way up: it is the raised one. */
    protected fun cellSeen(at: Pose): Boolean = GoalAim.cellTags(GoalAim.cellOnHalf(at, alliance), limelight.tags).isNotEmpty()

    /** [cellSeen], and no tag of that CELL is as low as a lowered one's: seen from the side those can pass for upright. */
    protected fun cellRaised(at: Pose): Boolean = raised(GoalAim.cellOnHalf(at, alliance)) == true

    /** Whether our far CELL is the raised one, going by either CELL's tags in view; null when they don't tell. */
    protected fun farRaised(): Boolean? {
        val (far, audience) = listOf(true, false).map { side -> raised(Cell.entries.first { it.alliance == alliance && it.far == side }) }
        return if (far == audience) null else far ?: !audience!!
    }

    /** Null with none of [cell]'s tags in view, or while it swings past [RAISED_TAG_IN]. */
    private fun raised(cell: Cell): Boolean? {
        val low = limelight.tags.filter { it.id in cell.ids }.map { it.centre != null && it.centre.heightIn < RAISED_TAG_IN }
        return when {
            low.isEmpty() -> null
            low.all { it } -> false
            low.none { it } && GoalAim.cellTags(cell, limelight.tags).isNotEmpty() -> true
            else -> null
        }
    }

    /** Holds at [at] until our CELL on its half (raised at setup) shows or [AutoConfig.tipCheckMs] passes; none means [hiveTipped], logged with [tippedNote]. */
    protected fun checkHiveTip(at: Pose, tippedNote: String): Command = spun(
        logged(
            "Check HIVE tip",
            sequential(
                drive.holdCommand(at, name = "Settle to check tip"),
                race(waitUntil { cellSeen(at) }, waitMs(AutoConfig.tipCheckMs)),
                instant {
                    hiveTipped = !cellSeen(at)
                    hive.seen(alliance, far = GoalAim.cellOnHalf(at, alliance).far != hiveTipped)
                    robot.recordEvent(if (hiveTipped) "HIVE TIP: tipped, $tippedNote" else "HIVE TIP: not tipped, GARDEN shot here")
                },
            ),
        ),
    )

    /**
     * Settles at [at], waits [settleMs] once the turret has zeroed (its first swing starts
     * then), and fires [shot]. Unready at the timeout, the default one feeds anyway, unless
     * no tags are in view: the HIVE has tipped away, so it keeps the balls.
     */
    internal fun shootAt(
        at: Pose,
        name: String,
        settleMs: Double = 0.0,
        shot: Command = burst.command(forceAtTimeout = { cellSeen(at) }),
    ): Command = logged(
        "Shoot $name",
        sequential(
            spun(drive.holdCommand(at, name = "Settle to shoot $name")),
            spun(logged("Settle wait", sequential(waitUntil { turret.aimMode != AimMode.ZEROING }, waitMs(settleMs)))),
            shot,
        ),
    )

    /** Where [gardenOpening] starts, shoots from and ends. */
    protected val gardenStart get() = poses.of(48.0, 9.0, 180.0)
    private val gardenSweep get() = poses.of(46.2, 8.74, 180.0)
    protected val gardenTurn get() = poses.of(6.7, 18.2, 270.0)
    protected val gardenWall get() = poses.of(6.74, 11.3, 270.0)

    private fun gardenSweepPath(): Path = line(gardenStart, gardenSweep).linear(gardenStart, gardenSweep)

    /** Swings back out and turns to face the wall (Path 2), at full speed. */
    private fun gardenTurnPath(): Path =
        curve(gardenSweep, poses.of(32.59, 42.2, 0.0), gardenTurn).linear(gardenSweep, gardenTurn)

    /** Into the wall facing it (Path 3). */
    private fun gardenWallPath(): Path = line(gardenTurn, gardenWall).linear(gardenTurn, gardenWall).with(slow)

    /** Back to where the preload was shot, the spot that sees our CELL raised at setup, to check the tip. */
    private fun toTipCheckPath(): Path =
        curve(gardenWall, poses.of(27.0, 26.0, 0.0), gardenStart).linear(gardenWall, gardenStart)

    private fun preloadBurst(): Command = burst.command(
        feedMs = (BurstConfig.feedMs - AutoConfig.preloadFeedCutMs).coerceAtLeast(0.0),
        closeAfterFeed = true,
        forceAtTimeout = { true },
    )

    /**
     * The opening tested in No Flower, for every auto that sweeps the GARDEN: shoot the
     * preload from [gardenStart], sweep the GARDEN, swing out and back in facing the wall
     * (Path 2, Path 3; ending with a slow push into the wall), drive back and check whether
     * the HIVE tipped. Not tipped: shoot the GARDEN balls there to tip it. Tipped: [ifTipped],
     * which [tippedNote] says in the log.
     */
    protected fun gardenOpening(
        tippedNote: String = "GARDEN shot on the far side",
        ifTipped: Command = instant {},
    ): List<Command> = listOf(
        shootAt(gardenStart, "preload", AutoConfig.preloadSettleMs, preloadBurst()),
        collecting(
            "Sweep GARDEN",
            drive.followCommand(gardenSweepPath(), name = "Sweep GARDEN"),
            logged("GARDEN wait", waitMs(GARDEN_WAIT_MS)),
            drive.followCommand(gardenTurnPath(), name = "GARDEN turn"),
            drive.followCommand(gardenWallPath(), name = "GARDEN wall"),
        ),
        drive(toTipCheckPath(), "To tip check"),
        checkHiveTip(gardenStart, tippedNote),
        conditional({ !hiveTipped }, shootAt(gardenStart, "GARDEN", shot = burst.command(forceAtTimeout = { true })), ifTipped),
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
            put("ready to fire", waitingOn().isEmpty())
        }
    }
}

/** Tuning for every match auto, live-editable in Panels; takes effect at the next START. */
@Configurable
object AutoConfig {
    /** Top speed of a pickup's slow part, as a share of the drive's top speed. */
    @JvmField var gardenSweepSpeed = 0.4

    /** How long to look for our audience CELL's tags before calling the HIVE tipped, ms: 1000 called it tipped when it wasn't. */
    @JvmField var tipCheckMs = 2500.0

    /** Extra wait at the preload shot before the burst once the turret has zeroed, ms: the flywheel and turret had just started, and 3 of 4 missed. */
    @JvmField var preloadSettleMs = 1000.0

    /** [MatchAuto.gardenOpening]'s preload burst feeds this much shorter and closes the aperture when it stops, ms, to keep the last ball. */
    @JvmField var preloadFeedCutMs = 500.0

    /** Forward power of the slow push into the wall or FLOWER at the end of each pickup. */
    @JvmField var pushPower = 0.2

    /** How long that push lasts, ms. */
    @JvmField var pushMs = 1500.0
}

/** A raised CELL's tags are 45 to 51 in up, a lowered one's 33 to 38 (as `tools/blackbox/hive.py`). */
private const val RAISED_TAG_IN = 43.0

/** Pause after the first GARDEN sweep, as the .pp's 400 ms wait, before swinging out. */
private const val GARDEN_WAIT_MS = 400.0
