package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Pose
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.sequential
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.subsystems.DriveConfig
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.TeleopInput
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem.PoseSource
import org.firstinspires.ftc.teamcode.subsystems.PoseHandoff
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.vision.GoalSighting
import org.firstinspires.ftc.teamcode.vision.TagSighting

/**
 * Base for teleop op-modes. Registers the drive + localizer subsystems,
 * installs the stick-driven default command, and wires the standard driver
 * chords, so season op-modes start from mechanisms, not boilerplate.
 *
 * Standard controls:
 *  - left stick translate, right stick turn (per [DriveConfig] scaling)
 *  - **R2** — precision mode while held
 *  - **Triangle** — reset heading with the robot squared up facing away from
 *    your alliance wall
 *  - **Circle** — toggle field-centric / robot-centric
 *
 * The pose starts where this alliance's auto ended ([PoseHandoff]: healthy
 * localizer, same alliance, at most 60 s old, used once). Otherwise it
 * assumes the park pose [RobotConfig.Match.PARK_RED] and Health says so.
 * Field-centric forward is away from the alliance wall.
 *
 * On a localizer fault the drive switches, for the rest of the run, to
 * robot-centric sticks that bypass odometry; paths, holds and turns refuse.
 *
 * Subclass contract: register season subsystems and trigger bindings in
 * [configureTeleop]; call `super.onStart()` if you override [onStart]. The drive default resumes after any other
 * drive command ends; there is nothing to call from [onLoop].
 */
abstract class TeleOpBase : OpModeBase() {

    /** False for diagnostics that start from [diagnosticStartPose]: no handoff is taken and no park is assumed. */
    protected open val startsAtFieldPose = true

    /** Where a diagnostic with [startsAtFieldPose] false starts. */
    protected open val diagnosticStartPose: Pose get() = Pose.zero()

    protected lateinit var drive: MecanumDriveSubsystem
        private set

    protected lateinit var localizer: LocalizerSubsystem
        private set

    final override fun configure() {
        val follower = Constants.create(hardwareMap) { robot.hubPower.batteryVolts }
        drive = robot.register(MecanumDriveSubsystem(follower))
        drive.fieldCentricForward = alliance.mirror(0.0)
        val stickInput = {
            TeleopInput(
                forward = driver.leftStickY,
                strafe = driver.leftStickX,
                turn = driver.rightStickX,
                precision = driver.r2 > 0.1,
            )
        }
        drive.defaultCommand = drive.teleopCommand(input = stickInput)
        val faultFallback = drive.robotCentricFallbackCommand(input = stickInput)
        val useFallback: () -> Unit = {
            // Runs in periodic(), outside Scheduler.execute(): preempt the
            // current drive owner now and keep it from being reclaimed.
            drive.defaultCommand = faultFallback
            Scheduler.schedule(faultFallback)
        }
        val (startingPose, poseSource) = pickStartPose()
        localizer = robot.register(
            LocalizerSubsystem(
                follower,
                isFollowing = drive::isFollowing,
                onFault = useFallback,
                onStatusFault = useFallback,
                startingPose = startingPose,
                poseSource = poseSource,
            ),
        )
        driver.button(Button.TRIANGLE).onTrue(
            // Claiming the drive preempts a path or assist: hard-snapping the
            // pose under a live path controller would command a large jerk.
            logged(
                "Reset heading",
                instant {
                    val heading = alliance.mirror(0.0)
                    val jumpRad = heading - drive.pose.heading()
                    localizer.setPose(drive.pose.withHeading(heading))
                    robot.subsystems().filterIsInstance<TurretSubsystem>().forEach { it.headingReset(jumpRad) }
                }.requiring(drive),
            ),
        )
        driver.button(Button.CIRCLE).onTrue(
            instant { drive.toggleFieldCentric() },
        )
        configureTeleop()
    }

    private fun pickStartPose(): Pair<Pose, PoseSource> {
        if (!startsAtFieldPose) return diagnosticStartPose to PoseSource.START
        val handoff = PoseHandoff.take(alliance, robot.clock.nanos())
        val fromAuto = handoff.pose
        if (fromAuto != null) {
            robot.recordEvent("TELEOP POSE: $fromAuto (${handoff.note})")
            return fromAuto to PoseSource.AUTO
        }
        robot.recordEvent("TELEOP POSE: assumed park (${handoff.note})")
        return alliance.mirror(RobotConfig.Match.PARK_RED) to PoseSource.ASSUMED_PARK
    }

    /** [TurretSubsystem.track] fed by this op-mode's [limelight] and drive. [goal] picks the goal from the tags in view. */
    protected fun trackGoal(
        turret: TurretSubsystem,
        limelight: LimelightSubsystem,
        goal: (List<TagSighting>, Double) -> GoalSighting?,
        manual: () -> Double = { 0.0 },
        override: () -> Boolean = { false },
    ): Command = turret.track(
        goal = { yaw -> goal(limelight.tags, yaw) },
        captureNanos = { limelight.captureNanos },
        robotHeading = { drive.pose.heading() },
        robotVelocity = { drive.liveVelocity },
        manual = manual,
        override = override,
    )

    /** Register additional subsystems and wire trigger bindings here. */
    protected open fun configureTeleop() {}

    /** Buzzes both controllers twice at FLOWER unlock (1:00 left) and three times at 0:20 left. */
    override fun onStart() {
        fun rumble(blips: Int) = instant {
            driver.raw.rumbleBlips(blips)
            operator.raw.rumbleBlips(blips)
        }
        val unlockMs = RobotConfig.Match.FLOWER_UNLOCK_NANOS / 1e6
        val finalTwentyMs = RobotConfig.Match.FINAL_TWENTY_NANOS / 1e6
        Scheduler.schedule(sequential(waitMs(unlockMs), rumble(2), waitMs(finalTwentyMs - unlockMs), rumble(3)))
    }
}
