package org.firstinspires.ftc.teamcode.core

import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import org.firstinspires.ftc.teamcode.RobotConfig

/**
 * Alliance side. Autonomous poses are written once in RED coordinates and
 * turned 180° about the field centre onto BLUE.
 *
 * BIOBUZZ is a rotation, not a reflection: the red LOADING ZONE is on tile A5
 * and the blue on F2, the red GARDEN on A1 and the blue on F6 (manual Figures
 * 9-2, 9-5), and the CELLs raised at setup are RED audience and BLUE far
 * (Figure 10-2). Check the next game's field drawings: getting this wrong
 * silently breaks every BLUE auton path.
 */
enum class Alliance {
    RED,
    BLUE;

    /** [pose] unchanged for RED; turned onto the BLUE side for BLUE. */
    fun mirror(pose: Pose): Pose = if (this == RED) {
        pose
    } else {
        val length = RobotConfig.Field.LENGTH_INCHES
        Pose(length - pose.x(), length - pose.y(), pose.heading() + Math.PI)
    }

    /** A bare heading (e.g. a turn target) transformed the same way as a pose's heading, in [0, 2π). */
    fun mirror(headingRadians: Double): Double =
        if (this == RED) headingRadians else Angle.normalize(headingRadians + Math.PI)

    /**
     * A Pedro [PoseFactory] (headings in degrees) whose poses are written in
     * RED coordinates and come out on this alliance's side.
     */
    fun poses(): PoseFactory = PoseFactory.degrees().map { mirror(it) }
}
