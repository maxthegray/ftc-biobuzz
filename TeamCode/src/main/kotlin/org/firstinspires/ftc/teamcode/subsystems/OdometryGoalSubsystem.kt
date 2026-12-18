package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.math.Pose
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.vision.Cell
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Where the goal is in the odometry's frame, learned from the camera, so the
 * turret can aim and the shooter can get a distance when the camera can't see
 * it. While tracking a centred goal, each loop puts the CELL opening at the
 * turret axis plus [TurretSubsystem.goalDistanceIn] along heading +
 * [TurretSubsystem.goalAngleDeg], and averages it in ([LEARN_SHARE]). That
 * is the camera's own distance, so the shot fit applies unchanged. A
 * different CELL starts over (the HIVE pivoted). With the robot on the other
 * half from the remembered CELL, it aims at [GoalAim.odometryGoal] instead (our
 * CELL on its half, taken to be raised) and keeps the learned one for when it
 * comes back. [forget] when the pose
 * jumps (a tag fix snap, a heading reset); nothing is learned while a tag fix
 * write settles or the robot moves fast (the frame is about 50 ms old).
 */
class OdometryGoalSubsystem(
    private val turret: TurretSubsystem,
    private val drive: MecanumDriveSubsystem,
    private val tagFix: TagFixSubsystem,
    private val lockedCell: () -> Cell?,
) : SubsystemBase("OdometryGoal") {

    /** The CELL aimed at, or "none"; "(assumed)" when it is [GoalAim.odometryGoal]. */
    var cell = "none"
        private set

    var goalX = Double.NaN
        private set
    var goalY = Double.NaN
        private set

    /** Turret axis to the remembered goal, inches, horizontal; NaN without one. */
    var distanceIn = Double.NaN
        private set

    /** The remembered goal, degrees CCW from the robot's front, in (−180, 180]; NaN without one. */
    var bearingDeg = Double.NaN
        private set

    private var learned: Cell? = null
    private var snapped = false

    fun forget() {
        learned = null
        cell = "none"
        goalX = Double.NaN
        goalY = Double.NaN
    }

    override fun periodic() {
        if (tagFix.snapped != snapped) {
            snapped = tagFix.snapped
            forget()
        }
        val pose = drive.pose
        val heading = pose.heading()
        val axisX = pose.x() + RobotConfig.Turret.AXIS_FORWARD_IN * cos(heading)
        val axisY = pose.y() + RobotConfig.Turret.AXIS_FORWARD_IN * sin(heading)
        learn(axisX, axisY, heading)
        val c = learned
        if (c != null && goalX.isFinite()) {
            val learnedAt = Pose(goalX, goalY, 0.0)
            val t = target(c, learnedAt, pose)
            val x = t.x()
            val y = t.y()
            cell = if (t === learnedAt) c.name else Cell.entries.first { it.alliance == c.alliance && it.far != c.far }.name + " (assumed)"
            distanceIn = hypot(x - axisX, y - axisY)
            bearingDeg = (Math.toDegrees(atan2(y - axisY, x - axisX) - heading) + 180.0).mod(360.0) - 180.0
        } else {
            distanceIn = Double.NaN
            bearingDeg = Double.NaN
        }
    }

    private fun learn(axisX: Double, axisY: Double, heading: Double) {
        val c = lockedCell() ?: return
        val d = turret.goalDistanceIn
        val angle = turret.goalAngleDeg
        val velocity = drive.liveVelocity ?: return
        if (turret.aimMode != AimMode.CAMERA || !turret.goalCentred || !d.isFinite() || !angle.isFinite()) return
        if (tagFix.settling || hypot(velocity.vx, velocity.vy) > MAX_SPEED_IN_PER_S || abs(Math.toDegrees(velocity.omega)) > MAX_TURN_DEG_PER_S) return
        val direction = heading + Math.toRadians(angle)
        val x = axisX + d * cos(direction)
        val y = axisY + d * sin(direction)
        if (c != learned || !goalX.isFinite()) {
            learned = c
            goalX = x
            goalY = y
        } else {
            goalX += LEARN_SHARE * (x - goalX)
            goalY += LEARN_SHARE * (y - goalY)
        }
    }

    internal companion object {
        /** Where to aim: [learnedAt] for [learned], or [GoalAim.odometryGoal] with [robot] on the other half. */
        fun target(learned: Cell, learnedAt: Pose, robot: Pose): Pose =
            if (learned.far == robot.y() > RobotConfig.Field.LENGTH_INCHES / 2.0) learnedAt
            else GoalAim.odometryGoal(robot, learned.alliance)

        private const val LEARN_SHARE = 0.2
        private const val MAX_SPEED_IN_PER_S = 20.0
        private const val MAX_TURN_DEG_PER_S = 60.0
    }
}
