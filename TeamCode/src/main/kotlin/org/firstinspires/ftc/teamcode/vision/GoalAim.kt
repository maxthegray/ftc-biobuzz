package org.firstinspires.ftc.teamcode.vision

import com.pedropathing.math.Pose
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.subsystems.shortestAngleDelta

/** A point in Limelight camera space, inches: +x right, +y down, +z out of the lens. */
data class CameraPoint(val x: Double, val y: Double, val z: Double) {
    val txDeg: Double get() = Math.toDegrees(atan2(x, z))
    val tyDeg: Double get() = Math.toDegrees(atan2(-y, z))
    val rangeIn: Double get() = sqrt(x * x + y * y + z * z)

    /** Height above the tiles, for the Limelight mount in [RobotConfig.Turret] (pitched up, no roll). */
    val heightIn: Double get() {
        val pitch = Math.toRadians(RobotConfig.Turret.CAMERA_PITCH_UP_DEG)
        return RobotConfig.Turret.LENS_HEIGHT_IN + z * sin(pitch) - y * cos(pitch)
    }

    /** Horizontal distance from the turret's rotation axis, for the same mount. */
    val distanceFromTurretIn: Double get() {
        val pitch = Math.toRadians(RobotConfig.Turret.CAMERA_PITCH_UP_DEG)
        val forward = z * cos(pitch) + y * sin(pitch) + RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN
        return hypot(forward, x)
    }
}

/**
 * One AprilTag in one Limelight result, degrees from the crosshair: tx positive
 * right, ty positive up. [centre] is the tag centre from the Limelight's Full 3D
 * solve, or null when the pipeline doesn't provide one.
 */
data class TagSighting(val id: Int, val txDeg: Double, val tyDeg: Double, val centre: CameraPoint? = null)

/**
 * The raised CELL as the camera sees it. [centred]: tx/ty point at the middle
 * of the CELL's tag row, whichever of its tags are visible; [distanceIn] is
 * that point's horizontal distance from the turret axis (the shot model's
 * input) and [heightIn] its height above the tiles (a check on the camera
 * mount: it should match the tape-measured tag height). Otherwise tx/ty are
 * the plain average of the visible tags and both are null.
 */
data class GoalSighting(
    val tagIds: List<Int>,
    val txDeg: Double,
    val tyDeg: Double,
    val centred: Boolean = false,
    val distanceIn: Double? = null,
    val heightIn: Double? = null,
)

/**
 * Where the turret aims. Each alliance has one HIVE with two CELLs; the HIVE
 * pivots so one CELL faces up, and that raised CELL is the goal. Each CELL has
 * four AprilTags in a row on its bottom face, which face away while it is lowered.
 *
 *  - [goal]: our tags in view mean their CELL is raised. If both of our CELLs
 *    show, the higher one (larger `ty`) is raised. Only shoot at a goal.
 *  - [pivotBearingRad]: no goal in view: aim at our HIVE's pivot from the
 *    odometry pose. Both CELLs are within ~16 in. of it, so whichever is
 *    raised comes into view.
 *
 * Tag IDs (manual §9.6, Figure 9-16): RED 30–33 far CELL, 34–37 audience CELL;
 * BLUE 38–41 audience CELL, 42–45 far CELL. The full HIVE estimator (3D goal,
 * HIVE state) is at git tag `vision-full`.
 */
object GoalAim {

    private val CELL_TAG_IDS = mapOf(
        Alliance.RED to listOf(30..33, 34..37),
        Alliance.BLUE to listOf(38..41, 42..45),
    )

    /**
     * Tag centres along the row from its middle, inches, in ID order within a
     * CELL (manual Figure 9-15; the same as `BiobuzzAprilTags` at `vision-full`).
     */
    private val ROW_OFFSETS_IN = doubleArrayOf(-6.5, -2.75, 2.75, 6.5)

    /** A row fit is trusted only if its tags are this close to their printed spacing (fraction). */
    private const val SPACING_TOLERANCE = 0.2

    /** ...and if the 3D tag directions match the Limelight's own tx/ty between tags this closely, degrees. */
    private const val DIRECTION_TOLERANCE_DEG = 1.0

    /** HIVE centres 25.5 in. apart at the field centre, RED on the audience's left (Figures 9-10, 9-17). */
    private const val HIVE_OFFSET_FROM_CENTRE_IN = 12.75

    fun goal(alliance: Alliance, tags: List<TagSighting>): GoalSighting? =
        CELL_TAG_IDS.getValue(alliance)
            .map { ids -> tags.filter { it.id in ids } }
            .filter { it.isNotEmpty() }
            .map(::cellSighting)
            .maxByOrNull { it.tyDeg }

    /** [alliance]'s HIVE pivot in Pedro field inches. */
    fun pivot(alliance: Alliance): Pose {
        val centre = RobotConfig.Field.LENGTH_INCHES / 2.0
        return alliance.mirror(Pose(centre - HIVE_OFFSET_FROM_CENTRE_IN, centre, 0.0))
    }

    /** Bearing from the robot's heading to [alliance]'s HIVE pivot: radians, CCW positive, in (-π, π]. */
    fun pivotBearingRad(robot: Pose, alliance: Alliance): Double {
        val p = pivot(alliance)
        return shortestAngleDelta(robot.heading(), atan2(p.y() - robot.y(), p.x() - robot.x()))
    }

    /**
     * One CELL's visible tags as a goal. With two or more 3D tag centres, fit
     * the row through them (tag centre = middle + offset · along, using positions
     * only, never their rotations) and aim at its middle: the visible tags'
     * average tx/ty, corrected by how far the row's middle is from their
     * average direction. The correction keeps the Limelight's own crosshair
     * and angle mapping. Falls back to the plain average when the fit fails
     * its checks (wrong spacing means bad tag size or IDs; directions that
     * disagree with tx/ty mean a misread pose).
     */
    private fun cellSighting(seen: List<TagSighting>): GoalSighting {
        val ids = seen.map { it.id }
        val avgTx = seen.map { it.txDeg }.average()
        val avgTy = seen.map { it.tyDeg }.average()
        val plain = GoalSighting(ids, avgTx, avgTy)

        val located = seen.filter { it.centre != null }
        if (located.size < 2 || located.size != seen.size) return plain
        val points = located.map { it.centre!! }
        val offsets = located.map { ROW_OFFSETS_IN[(it.id - 30) % 4] }

        val meanOffset = offsets.average()
        val spread = offsets.sumOf { (it - meanOffset) * (it - meanOffset) }
        if (spread < 1.0) return plain
        val mean = CameraPoint(points.map { it.x }.average(), points.map { it.y }.average(), points.map { it.z }.average())
        fun slope(axis: (CameraPoint) -> Double) =
            offsets.indices.sumOf { (offsets[it] - meanOffset) * (axis(points[it]) - axis(mean)) } / spread
        val along = CameraPoint(slope { it.x }, slope { it.y }, slope { it.z })
        if (!(abs(along.rangeIn - 1.0) <= SPACING_TOLERANCE)) return plain

        for (i in located.indices) for (j in i + 1 until located.size) {
            val txError = (points[i].txDeg - points[j].txDeg) - (located[i].txDeg - located[j].txDeg)
            val tyError = (points[i].tyDeg - points[j].tyDeg) - (located[i].tyDeg - located[j].tyDeg)
            if (!(abs(txError) <= DIRECTION_TOLERANCE_DEG && abs(tyError) <= DIRECTION_TOLERANCE_DEG)) return plain
        }

        val middle = CameraPoint(
            mean.x - meanOffset * along.x,
            mean.y - meanOffset * along.y,
            mean.z - meanOffset * along.z,
        )
        if (!(middle.z > 0.0)) return plain
        return GoalSighting(
            tagIds = ids,
            txDeg = avgTx + middle.txDeg - points.map { it.txDeg }.average(),
            tyDeg = avgTy + middle.tyDeg - points.map { it.tyDeg }.average(),
            centred = true,
            distanceIn = middle.distanceFromTurretIn,
            heightIn = middle.heightIn,
        )
    }
}
