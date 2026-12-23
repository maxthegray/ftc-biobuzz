package org.firstinspires.ftc.teamcode.vision

import com.bylazar.configurables.annotations.Configurable
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.subsystems.shortestAngleDelta

/**
 * The robot's field x/y from the HIVE tags. Each tag's Full 3D centre goes
 * camera → turret (pitch, lens offset) → robot (turret angle, axis offset) →
 * field (odometry heading), and the robot is that far back from where the tag
 * is on the field. Heading stays on the Pinpoint.
 *
 * Where the tags are: a HIVE pivots about an axis along the field's x, so a
 * tag's x never changes. It is the HIVE pivot's x plus the tag's spot along its
 * row ([GoalAim.ROW_OFFSETS_IN]), with IDs rising towards +x on an audience
 * CELL and −x on a far one (log 20280613-213809). Its y and height depend on
 * whether its CELL is raised, which the tag's measured height tells:
 * [RAISED_HEIGHT_IN] or [LOWERED_HEIGHT_IN].
 */
object TagFix {

    /** A raised CELL's tag row above the tiles, as the camera measures it (log 20280613-213809). */
    const val RAISED_HEIGHT_IN = 48.9

    /** A lowered CELL's tag row above the tiles, as the camera measures it (same log). */
    const val LOWERED_HEIGHT_IN = 33.8

    /** A tag this close to one of the two heights is in that state; between them the HIVE is mid-pivot. */
    private const val HEIGHT_TOLERANCE_IN = 5.0

    /**
     * Horizontal distance between a HIVE's raised and lowered tag rows (along
     * the field's y), as the camera measures it (same log). With
     * [TagFixConfig.raisedRowFromPivotIn] it puts the lowered row.
     */
    private const val RAISED_TO_LOWERED_IN = 23.4

    /** Farther tags are left out: their 3D centres scatter more. */
    private const val MAX_DISTANCE_IN = 100.0

    /** Tag estimates within this of their median agree. */
    private const val AGREE_IN = 3.0

    data class FieldPoint(val x: Double, val y: Double)

    /** Where tag [id] is on the field when its CELL is [raised] or not; null for a non-HIVE tag. */
    fun tagField(id: Int, raised: Boolean): FieldPoint? {
        val cell = Cell.entries.firstOrNull { id in it.ids } ?: return null
        val pivot = GoalAim.pivot(cell.alliance)
        val along = GoalAim.ROW_OFFSETS_IN[id - cell.ids.first] * (if (cell.far) -1.0 else 1.0)
        val raisedOut = TagFixConfig.raisedRowFromPivotIn
        val out = if (raised) raisedOut else RAISED_TO_LOWERED_IN - raisedOut
        return FieldPoint(pivot.x() + along, pivot.y() + out * (if (cell.far) 1.0 else -1.0))
    }

    /** Raised, lowered, or null when [heightIn] is neither. */
    fun raised(heightIn: Double): Boolean? = when {
        abs(heightIn - RAISED_HEIGHT_IN) <= HEIGHT_TOLERANCE_IN -> true
        abs(heightIn - LOWERED_HEIGHT_IN) <= HEIGHT_TOLERANCE_IN -> false
        else -> null
    }

    /** [c] from the robot's centre, field frame (x, y), for this [headingRad] and turret angle. */
    fun offsetOnField(c: CameraPoint, headingRad: Double, turretRad: Double): FieldPoint {
        val turretForward = c.forwardOfTurretIn
        val turretLeft = -c.x
        val forward = RobotConfig.Turret.AXIS_FORWARD_IN + turretForward * cos(turretRad) - turretLeft * sin(turretRad)
        val left = turretForward * sin(turretRad) + turretLeft * cos(turretRad)
        return FieldPoint(forward * cos(headingRad) - left * sin(headingRad), forward * sin(headingRad) + left * cos(headingRad))
    }

    sealed class Result {
        /**
         * The robot at ([x], [y]) from [tags] tags within [spreadIn] of it.
         * [headingErrorDeg]: how far CCW of the truth heading + turret angle
         * read, from the direction of each CELL row with two or more tags
         * (median); NaN without one.
         */
        data class Fix(val x: Double, val y: Double, val tags: Int, val spreadIn: Double, val headingErrorDeg: Double) : Result()

        data class Rejected(val reason: String) : Result()
    }

    /**
     * The robot's x/y from the [tags] of [raised] (or lowered) CELLs, at
     * [headingRad] and [turretDeg] when the image was taken. Each usable tag
     * (a HIVE tag with a 3D centre, at most [MAX_DISTANCE_IN] away, at that
     * state's height) gives one estimate; the fix is the median of those
     * within [AGREE_IN] of the median of all, and needs two and at least half.
     */
    fun estimate(tags: List<TagSighting>, headingRad: Double, turretDeg: Double, raised: Boolean): Result {
        val turretRad = Math.toRadians(turretDeg)
        val seen = tags.mapNotNull { tag ->
            val c = tag.centre ?: return@mapNotNull null
            if (c.distanceFromTurretIn > MAX_DISTANCE_IN || raised(c.heightIn) != raised) return@mapNotNull null
            val field = tagField(tag.id, raised) ?: return@mapNotNull null
            Seen(tag.id, field, offsetOnField(c, headingRad, turretRad))
        }
        if (seen.isEmpty()) return Result.Rejected(if (raised) "no raised tag" else "no lowered tag")
        if (seen.size < 2) return Result.Rejected("one tag")
        val xs = seen.map { it.field.x - it.offset.x }
        val ys = seen.map { it.field.y - it.offset.y }
        val mx = median(xs)
        val my = median(ys)
        val kept = seen.indices.filter { hypot(xs[it] - mx, ys[it] - my) <= AGREE_IN }
        if (kept.size < 2 || kept.size * 2 < seen.size) return Result.Rejected("tags disagree")
        val x = median(kept.map { xs[it] })
        val y = median(kept.map { ys[it] })
        val spread = kept.maxOf { hypot(xs[it] - x, ys[it] - y) }
        return Result.Fix(x, y, kept.size, spread, headingError(kept.map { seen[it] }))
    }

    private class Seen(val id: Int, val field: FieldPoint, val offset: FieldPoint)

    /**
     * Each CELL's row as seen (the tags' offsets, fitted against their spot on
     * the row) against its true direction, ±x.
     */
    private fun headingError(seen: List<Seen>): Double {
        val errors = seen.groupBy { s -> Cell.entries.first { s.id in it.ids } }.mapNotNull { (cell, row) ->
            if (row.size < 2) return@mapNotNull null
            val along = row.map { GoalAim.ROW_OFFSETS_IN[it.id - cell.ids.first] }
            val mean = along.average()
            val spread = along.sumOf { (it - mean) * (it - mean) }
            val dx = row.indices.sumOf { (along[it] - mean) * row[it].offset.x } / spread
            val dy = row.indices.sumOf { (along[it] - mean) * row[it].offset.y } / spread
            val trueRad = if (cell.far) Math.PI else 0.0
            Math.toDegrees(shortestAngleDelta(trueRad, atan2(dy, dx)))
        }
        return if (errors.isEmpty()) Double.NaN else median(errors)
    }

    private fun median(values: List<Double>): Double {
        val sorted = values.sorted()
        val n = sorted.size
        return if (n % 2 == 1) sorted[n / 2] else (sorted[n / 2 - 1] + sorted[n / 2]) / 2
    }
}

/** Tag fix settings, live-editable in Panels. */
@Configurable
object TagFixConfig {
    /** Correct the odometry's x/y from the tags. Off still logs what it would do. */
    @JvmField var enabled = true

    /**
     * Also correct from lowered CELLs' tags. Off until a run from a
     * tape-measured spot shows their fix matches the raised one's.
     */
    @JvmField var useLowered = false

    /**
     * A raised CELL's tag row from its HIVE's pivot along the field's y,
     * inches. Not measured: the camera puts the raised and lowered rows 23.4
     * in apart, and a HIVE turning about its pivot (43.95 in up) puts the
     * raised one 11.7–13.4 in of that from the pivot. Tape-measure it.
     */
    @JvmField var raisedRowFromPivotIn = 12.5

    /**
     * After the first fix, how far off the tags must put a parked robot before it
     * is fixed again, inches. Replaying the Dec 20 matches, 3 to 6 came out about the same.
     */
    @JvmField var offByIn = 5.0
}
