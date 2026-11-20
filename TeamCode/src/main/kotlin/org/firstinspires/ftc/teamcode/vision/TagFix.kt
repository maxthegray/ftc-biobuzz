package org.firstinspires.ftc.teamcode.vision

import com.pedropathing.math.Pose
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem.PoseSource

/**
 * The robot's field x/y from a raised CELL's tag row, for teleop only: the
 * fitted row middle ([GoalSighting.middle]) is a known field point, and the
 * camera → turret → robot chain ([RobotConfig.Turret] mount, the encoder's
 * turret angle, the Pinpoint heading) says where the robot is relative to
 * it. Heading always stays on the Pinpoint. Never single tags, never tag
 * rotations, never in auto, never continuous.
 */
object TagFix {

    /**
     * A raised CELL's tag-row middle from its HIVE pivot along the field's y,
     * inches. The raised opening is 15.8 in from the pivot at 59.55 in high;
     * the tag row sits 7.1874 in along the face towards the field centre and
     * 5.622 in out of the face, and the face is tilted 30°, which adds
     * +1.3 in horizontally and −9.0 in vertically. Placeholder from the
     * manual geometry until it is tape-measured (#102).
     */
    const val RAISED_ROW_FROM_PIVOT_IN = 17.1

    /** A raised CELL's tag-row middle above the tiles, inches (59.55 − 9.0); placeholder like [RAISED_ROW_FROM_PIVOT_IN]. */
    const val RAISED_ROW_HEIGHT_IN = 50.5

    private const val MAX_SPEED_IN_PER_S = 2.0
    private const val MAX_TURN_DEG_PER_S = 10.0
    private const val MIN_TURRET_STILL_MS = 300.0
    private const val HEIGHT_TOLERANCE_IN = 4.0
    private const val MAX_DISTANCE_IN = 120.0
    private const val MAX_SPREAD_IN = 3.0

    /** A field point: Pedro inches, plus height above the tiles. */
    data class FieldPoint(val x: Double, val y: Double, val heightIn: Double)

    /** Field position of [cell]'s tag-row middle while it is raised. */
    fun rowMiddle(cell: Cell): FieldPoint {
        val centre = RobotConfig.Field.LENGTH_INCHES / 2.0
        val side = if (cell.far) 1.0 else -1.0
        return FieldPoint(GoalAim.pivot(cell.alliance).x(), centre + side * RAISED_ROW_FROM_PIVOT_IN, RAISED_ROW_HEIGHT_IN)
    }

    /**
     * The robot's field x/y given [cell]'s row [middle] in camera space, the
     * robot's heading and the turret angle (radians CCW from the robot's
     * front): camera → turret (pitch, lens offset) → robot (turret angle,
     * axis offset) → field (heading).
     */
    fun robotPosition(middle: CameraPoint, cell: Cell, headingRad: Double, turretRad: Double): Pair<Double, Double> {
        val turretForward = middle.forwardOfTurretIn
        val turretLeft = -middle.x
        val robotForward = RobotConfig.Turret.AXIS_FORWARD_IN + turretForward * cos(turretRad) - turretLeft * sin(turretRad)
        val robotLeft = turretForward * sin(turretRad) + turretLeft * cos(turretRad)
        val row = rowMiddle(cell)
        return Pair(
            row.x - (robotForward * cos(headingRad) - robotLeft * sin(headingRad)),
            row.y - (robotForward * sin(headingRad) + robotLeft * cos(headingRad)),
        )
    }

    /** One attempt's inputs: every CELL in view ([GoalAim.goals]), the odometry pose and speeds, and the turret encoder. */
    data class Input(
        val goals: List<Pair<Cell, GoalSighting>>,
        val pose: Pose,
        val speedInPerS: Double,
        val turnDegPerS: Double,
        val turretRad: Double?,
        val turretStillMs: Double,
    )

    /** The outcome of [evaluate]: a [Fix], or the [Rejected] reason it gave up. */
    sealed class Result {
        /** The robot's field x/y, from these CELLs. */
        data class Fix(val x: Double, val y: Double, val cells: List<Cell>) : Result()

        /** No fix this attempt; [reason] is shown in telemetry (see [evaluate] for the list). */
        data class Rejected(val reason: String) : Result()
    }

    /**
     * A fix only from a still robot and turret, using centred goals whose row
     * middle is at the raised height (within 4 in) and at most 120 in away.
     * Their positions must lie within 3 in of each other; the fix is their
     * median. Rejection reasons, checked in this order: `no turret angle`,
     * `robot moving`, `turret moving`, `no raised tag in view`, `tags disagree`.
     */
    fun evaluate(input: Input): Result {
        val turretRad = input.turretRad ?: return Result.Rejected("no turret angle")
        if (!(input.speedInPerS < MAX_SPEED_IN_PER_S && abs(input.turnDegPerS) < MAX_TURN_DEG_PER_S)) {
            return Result.Rejected("robot moving")
        }
        if (!(input.turretStillMs >= MIN_TURRET_STILL_MS)) return Result.Rejected("turret moving")
        val kept = input.goals.mapNotNull { (cell, sighting) ->
            val middle = sighting.middle?.takeIf { sighting.centred } ?: return@mapNotNull null
            if (!(abs(middle.heightIn - RAISED_ROW_HEIGHT_IN) <= HEIGHT_TOLERANCE_IN)) return@mapNotNull null
            if (!(middle.distanceFromTurretIn <= MAX_DISTANCE_IN)) return@mapNotNull null
            cell to robotPosition(middle, cell, input.pose.heading(), turretRad)
        }
        if (kept.isEmpty()) return Result.Rejected("no raised tag in view")
        val positions = kept.map { it.second }
        val spread = positions.maxOf { a -> positions.maxOf { b -> hypot(a.first - b.first, a.second - b.second) } }
        if (!(spread <= MAX_SPREAD_IN)) return Result.Rejected("tags disagree")
        return Result.Fix(median(positions.map { it.first }), median(positions.map { it.second }), kept.map { it.first })
    }

    /** Why a tag fix may not run yet, or null: on an assumed park pose the driver squares up and presses Triangle first. */
    fun allowed(poseSource: PoseSource, trianglePressed: Boolean): String? =
        if (poseSource == PoseSource.ASSUMED_PARK && !trianglePressed) "press Triangle first" else null

    private fun median(values: List<Double>): Double {
        val sorted = values.sorted()
        val n = sorted.size
        return if (n % 2 == 1) sorted[n / 2] else (sorted[n / 2 - 1] + sorted[n / 2]) / 2
    }
}
