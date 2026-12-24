package org.firstinspires.ftc.teamcode.vision

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.math.Pose
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Clock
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

    /** Horizontal distance ahead of the turret's rotation axis, along the turret's front (the point is [x] to its right). */
    val forwardOfTurretIn: Double get() {
        val pitch = Math.toRadians(RobotConfig.Turret.CAMERA_PITCH_UP_DEG)
        return z * cos(pitch) + y * sin(pitch) + RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN
    }

    /** Horizontal distance from the turret's rotation axis, for the same mount. */
    val distanceFromTurretIn: Double get() = hypot(forwardOfTurretIn, x)
}

/**
 * One AprilTag in one Limelight result, degrees from the crosshair: tx positive
 * right, ty positive up. [centre] is the tag centre from the Limelight's Full 3D
 * solve, or null when the pipeline doesn't provide one. [diagonalDeg] is the
 * image direction of its corner 0 → 2 diagonal, NaN without corners.
 */
data class TagSighting(
    val id: Int,
    val txDeg: Double,
    val tyDeg: Double,
    val centre: CameraPoint? = null,
    val diagonalDeg: Double = Double.NaN,
) {
    /**
     * Upside down in the image, as a lowered CELL's tags are: the diagonal
     * points more than 90° from [GoalAimConfig.uprightDiagonalDeg]. False
     * without corners.
     */
    val upsideDown: Boolean
        get() = diagonalDeg.isFinite() &&
            abs(shortestAngleDelta(Math.toRadians(GoalAimConfig.uprightDiagonalDeg), Math.toRadians(diagonalDeg))) > PI / 2
}

/** Goal picking, live-editable in Panels. */
@Configurable
object GoalAimConfig {
    /**
     * Where an upright tag's corner 0 → 2 diagonal points in the image,
     * degrees, image y down: −45 if the corners start bottom-left and run
     * counter-clockwise (AprilTag's order). Unverified: if
     * `Limelight/tags/diagonalDeg` reads near 135 or −135 for a raised CELL,
     * set it to that.
     */
    @JvmField var uprightDiagonalDeg = -45.0

    /** Ignore upside-down tags (a lowered CELL) when picking the goal. */
    @JvmField var dropUpsideDown = true
}

/**
 * The raised CELL as the camera sees it. [centred]: tx/ty point at the
 * centre of the CELL's opening, whichever of its tags are visible;
 * [distanceIn] is that point's horizontal distance from the turret axis (the
 * shot model's input), [heightIn] its height above the tiles (a check on the
 * camera mount: about 59.5 in. for a raised CELL). Otherwise tx/ty are the
 * plain average of the visible tags and both are null. [yawDeg] is how far
 * the turret must turn right to point at that spot ([GoalAim.turretYawDeg]);
 * the turret aims by it, never by tx.
 */
data class GoalSighting(
    val tagIds: List<Int>,
    val txDeg: Double,
    val tyDeg: Double,
    val yawDeg: Double,
    val centred: Boolean = false,
    val distanceIn: Double? = null,
    val heightIn: Double? = null,
)

/**
 * The four CELLs and their tag IDs (manual §9.6, Figure 9-16). [far] is the
 * CELL on the side away from the audience.
 */
enum class Cell(val alliance: Alliance, val far: Boolean, val ids: IntRange) {
    RED_FAR(Alliance.RED, true, 30..33),
    RED_AUDIENCE(Alliance.RED, false, 34..37),
    BLUE_AUDIENCE(Alliance.BLUE, false, 38..41),
    BLUE_FAR(Alliance.BLUE, true, 42..45),
}

/**
 * Where the turret aims. Each alliance has one HIVE with two CELLs; the HIVE
 * pivots so one CELL faces up, and that raised CELL is the goal. Each CELL has
 * four AprilTags in a row on its bottom face. The camera can see a lowered CELL's tags too.
 *
 *  - [goal]: our CELL in view. If both show, the higher one (larger `ty`) is
 *    raised; one alone is taken as raised, even if it isn't. Only shoot at a goal.
 *  - [odometryBearingRad]: no goal in view: aim from the odometry pose at
 *    our CELL on the robot's half of the field (far or audience), taken to be
 *    the raised one.
 *
 * Tag IDs are in [Cell]. The full HIVE estimator (3D goal, HIVE state) is at
 * git tag `vision-full`.
 */
object GoalAim {

    /**
     * Tag centres along the row from its middle, inches, in ID order within a
     * CELL (manual Figure 9-15; the same as `BiobuzzAprilTags` at `vision-full`).
     */
    internal val ROW_OFFSETS_IN = doubleArrayOf(-6.5, -2.75, 2.75, 6.5)

    /** The CELL opening's centre from the tag row: along the sticker away from its label band, and behind its face (SDK cluster). */
    private const val OPENING_ALONG_FACE_IN = 7.1874
    private const val OPENING_BEHIND_FACE_IN = 5.622

    /** How far a raised CELL leans from upright (manual Figure 9-10). */
    private const val CELL_TILT_DEG = 30.0

    /** A row fit is trusted only if its tags are this close to their printed spacing (fraction). */
    private const val SPACING_TOLERANCE = 0.2

    /** ...and if the 3D tag directions match the Limelight's own tx/ty between tags this closely, degrees. */
    private const val DIRECTION_TOLERANCE_DEG = 1.0

    /** HIVE centres 25.5 in. apart at the field centre, RED on the audience's left (Figures 9-10, 9-17). */
    private const val HIVE_OFFSET_FROM_CENTRE_IN = 12.75

    /** A CELL's centre from its pivot along the field, seen from above: (18.84 / 2 + 12.04 / 2) · cos 30° (Figures 9-9 to 9-11). */
    private const val CELL_FROM_PIVOT_IN = 13.37

    fun goal(alliance: Alliance, tags: List<TagSighting>): GoalSighting? =
        goals(tags).filter { it.first.alliance == alliance }.map { it.second }.maxByOrNull { it.tyDeg }

    /** Every CELL of either alliance with tags in view, in [Cell] order, each as [goal] would see it. */
    fun goals(tags: List<TagSighting>): List<Pair<Cell, GoalSighting>> =
        Cell.entries
            .map { cell -> cell to cellTags(cell, tags) }
            .filter { it.second.isNotEmpty() }
            .map { (cell, seen) -> cell to cellFit(seen).sighting }

    /** [cell]'s tags in [tags], without upside-down ones when [GoalAimConfig.dropUpsideDown]. */
    internal fun cellTags(cell: Cell, tags: List<TagSighting>): List<TagSighting> =
        tags.filter { it.id in cell.ids && !(GoalAimConfig.dropUpsideDown && it.upsideDown) }

    /** [alliance]'s HIVE pivot in Pedro field inches. */
    fun pivot(alliance: Alliance): Pose {
        val centre = RobotConfig.Field.LENGTH_INCHES / 2.0
        return alliance.mirror(Pose(centre - HIVE_OFFSET_FROM_CENTRE_IN, centre, 0.0))
    }

    /** [alliance]'s CELL on [robot]'s half of the field (far past the centre line). */
    fun cellOnHalf(robot: Pose, alliance: Alliance): Cell {
        val far = robot.y() > RobotConfig.Field.LENGTH_INCHES / 2.0
        return Cell.entries.first { it.alliance == alliance && it.far == far }
    }

    /** [cellOnHalf], seen from above, Pedro field inches. */
    fun odometryGoal(robot: Pose, alliance: Alliance): Pose {
        val p = pivot(alliance)
        return Pose(p.x(), p.y() + if (cellOnHalf(robot, alliance).far) CELL_FROM_PIVOT_IN else -CELL_FROM_PIVOT_IN, 0.0)
    }

    /** Bearing from the robot's heading to [odometryGoal], seen from the turret's axis: radians, CCW positive, in (-π, π]. */
    fun odometryBearingRad(robot: Pose, alliance: Alliance): Double {
        val (dx, dy) = axisToGoal(robot, alliance)
        return shortestAngleDelta(robot.heading(), atan2(dy, dx))
    }

    /** From the turret's axis to [odometryGoal], inches, as the camera's goal distance is. */
    fun odometryDistanceIn(robot: Pose, alliance: Alliance): Double {
        val (dx, dy) = axisToGoal(robot, alliance)
        return hypot(dx, dy)
    }

    private fun axisToGoal(robot: Pose, alliance: Alliance): Pair<Double, Double> {
        val goal = odometryGoal(robot, alliance)
        val forward = RobotConfig.Turret.AXIS_FORWARD_IN
        return goal.x() - robot.x() - forward * cos(robot.heading()) to goal.y() - robot.y() - forward * sin(robot.heading())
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
    internal fun cellFit(seen: List<TagSighting>): CellFit {
        val ids = seen.map { it.id }
        val avgTx = seen.map { it.txDeg }.average()
        val avgTy = seen.map { it.tyDeg }.average()
        val plain = CellFit(GoalSighting(ids, avgTx, avgTy, turretYawDeg(avgTx, avgTy)), along = null)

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
        return CellFit(centredOn(seen, middle, along, points), along)
    }

    /**
     * The middle of the row through [seen], which runs along [along] (inches
     * per inch, camera space): each 3D-located tag stepped back by its spot on
     * the row, averaged. Null if no tag has a 3D centre.
     */
    internal fun fromRow(seen: List<TagSighting>, along: CameraPoint): GoalSighting? {
        val located = seen.filter { it.centre != null }
        if (located.isEmpty()) return null
        val middles = located.map {
            val c = it.centre!!
            val s = ROW_OFFSETS_IN[(it.id - 30) % 4]
            CameraPoint(c.x - s * along.x, c.y - s * along.y, c.z - s * along.z)
        }
        val middle = CameraPoint(middles.map { it.x }.average(), middles.map { it.y }.average(), middles.map { it.z }.average())
        if (!(middle.z > 0.0)) return null
        return centredOn(located, middle, along, located.map { it.centre!! })
    }

    /**
     * Aims at the CELL opening's centre, from the tag row's [middle] and
     * direction [along], keeping the Limelight's own crosshair: its tx/ty for
     * the tags, moved by the 3D difference to that point.
     */
    private fun centredOn(seen: List<TagSighting>, middle: CameraPoint, along: CameraPoint, points: List<CameraPoint>): GoalSighting {
        val opening = openingCentre(middle, along)
        val txDeg = seen.map { it.txDeg }.average() + opening.txDeg - points.map { it.txDeg }.average()
        val tyDeg = seen.map { it.tyDeg }.average() + opening.tyDeg - points.map { it.tyDeg }.average()
        return GoalSighting(
            tagIds = seen.map { it.id },
            txDeg = txDeg,
            tyDeg = tyDeg,
            yawDeg = turretYawDeg(txDeg, tyDeg, opening.rangeIn),
            centred = true,
            distanceIn = opening.distanceFromTurretIn,
            heightIn = opening.heightIn,
        )
    }

    /**
     * How far the turret must turn right to point at what the camera sees at
     * [txDeg], [tyDeg] (the Limelight's own angles, so its crosshair is kept)
     * and [rangeIn] from the lens. Not tx: the camera is pitched up, so off
     * the crosshair tx reads short of the turn (5.5° for 7.1° at the audience
     * start, log 20261220-134706), and the lens is ahead of the turret's
     * axis. Without a range, the turn about the lens.
     */
    fun turretYawDeg(txDeg: Double, tyDeg: Double, rangeIn: Double? = null): Double {
        val ray = CameraPoint(tan(Math.toRadians(txDeg)), -tan(Math.toRadians(tyDeg)), 1.0)
        if (rangeIn == null) return Math.toDegrees(atan2(ray.x, Level.of(ray).forward))
        val s = rangeIn / ray.rangeIn
        val p = CameraPoint(ray.x * s, ray.y * s, ray.z * s)
        return Math.toDegrees(atan2(p.x, p.forwardOfTurretIn))
    }

    /**
     * The raised CELL opening's centre, camera space, from its tag row's
     * [middle] and direction [along]. The SDK's BIOBUZZ cluster puts its
     * origin there (`AprilTagGameDatabase`, FTC SDK 12.0): each tag is
     * [OPENING_ALONG_FACE_IN] from it towards the sticker's label band and
     * [OPENING_BEHIND_FACE_IN] in front of it. Raised, the HIVE tilts the CELL
     * [CELL_TILT_DEG] (manual Figure 9-10): its opening faces up, leaning
     * towards the side its tags face, and the sticker faces down that much
     * towards the robots. So from the row the opening's centre is straight up
     * and slightly further away, perpendicular to the row: 9.0 in and 1.3 in.
     * (A raised CELL's tag row measured 51.3 in up; Figure 9-10 puts the
     * opening's centre at about 59.5 in.)
     */
    internal fun openingCentre(middle: CameraPoint, along: CameraPoint): CameraPoint {
        val m = Level.of(middle)
        val row = Level.of(along)
        val rowLength = hypot(row.forward, row.left)
        if (!(rowLength > 1e-6)) return middle
        // Horizontal, perpendicular to the row, from the row towards the camera.
        var awayF = -row.left / rowLength
        var awayL = row.forward / rowLength
        if (awayF * -m.forward + awayL * -m.left < 0) {
            awayF = -awayF
            awayL = -awayL
        }
        val tilt = Math.toRadians(CELL_TILT_DEG)
        val up = OPENING_ALONG_FACE_IN * cos(tilt) + OPENING_BEHIND_FACE_IN * sin(tilt)
        val towardCamera = OPENING_ALONG_FACE_IN * sin(tilt) - OPENING_BEHIND_FACE_IN * cos(tilt)
        return Level(m.forward + towardCamera * awayF, m.left + towardCamera * awayL, m.up + up).toCamera()
    }
}

/** A CELL as [GoalAim.cellFit] sees it, plus its row's direction (camera space) when the row fit worked. */
internal data class CellFit(val sighting: GoalSighting, val along: CameraPoint?)

/**
 * Aims at one CELL's opening as its tags come and go, from any angle.
 *  - Aims at the higher of our CELLs in view, picked again every frame: a
 *    lowered CELL seen first loses the aim as soon as the raised one shows.
 *  - The other CELL alone takes the aim only once the locked one has been out
 *    of view for [SWITCH_NANOS]; until then there is no goal. A shaking camera
 *    drops the locked CELL's tags for a frame or two while one of the other
 *    CELL's stays (log 20280608-201739).
 *  - While two or more of its tags fit the row, it remembers the row's
 *    direction in the field's frame: turned by the camera's yaw (turret angle
 *    plus robot heading) when the image was taken. With one tag it turns that
 *    direction back by the camera's yaw now, and steps from the tag along the
 *    row to the middle. The robot driving somewhere doesn't matter: the row is
 *    the same direction from anywhere.
 * The direction is forgotten after [MEMORY_NANOS] without a fit (the HIVE
 * pivots, which tilts the row) or when the CELL changes.
 */
class GoalLock(private val alliance: Alliance, private val clock: Clock = Clock.SYSTEM) {
    private var cell: Cell? = null
    private var rowInField: Level? = null
    private var learnedAtNs = 0L
    private var lockedSeenNs = 0L

    /** The CELL being aimed at, null when none of ours has been in view for [SWITCH_NANOS]. */
    val locked: Cell? get() = cell

    /** The CELL last aimed at, kept after it is lost; null before the first. */
    var lastCell: Cell? = null
        private set

    /**
     * Our goal in [tags]. [cameraYawDeg] is where the camera pointed when
     * the image was taken, degrees CCW (turret angle + robot heading); NaN when
     * unknown (no aim history yet), and then nothing is learned or turned.
     */
    fun goal(tags: List<TagSighting>, cameraYawDeg: Double): GoalSighting? {
        val visible = Cell.entries
            .filter { it.alliance == alliance }
            .associateWith { GoalAim.cellTags(it, tags) }
            .filterValues { it.isNotEmpty() }
        val now = clock.nanos()
        if (cell in visible) lockedSeenNs = now
        val held = cell != null && now - lockedSeenNs < SWITCH_NANOS
        if (visible.isEmpty() || (held && cell !in visible)) {
            if (!held) cell = null
            return null
        }
        val current = visible.maxBy { (_, seen) -> seen.map { it.tyDeg }.average() }.key
        if (current != cell) {
            cell = current
            lastCell = current
            rowInField = null
            lockedSeenNs = now
        }
        val fit = GoalAim.cellFit(visible.getValue(current))
        if (fit.along != null) {
            if (cameraYawDeg.isFinite()) {
                rowInField = Level.of(fit.along).turned(cameraYawDeg)
                learnedAtNs = now
            }
            return fit.sighting
        }
        val row = rowInField?.takeIf { cameraYawDeg.isFinite() && now - learnedAtNs <= MEMORY_NANOS } ?: return fit.sighting
        return GoalAim.fromRow(visible.getValue(current), row.turned(-cameraYawDeg).toCamera()) ?: fit.sighting
    }

    private companion object {
        const val MEMORY_NANOS = 3_000_000_000L
        const val SWITCH_NANOS = 250_000_000L
    }
}

/**
 * A direction in a level frame: [forward] and [left] horizontal, [up]
 * vertical. From the camera's frame by undoing its pitch
 * ([RobotConfig.Turret.CAMERA_PITCH_UP_DEG]); [turned] spins it about the vertical.
 */
internal data class Level(val forward: Double, val left: Double, val up: Double) {

    /** This direction turned [yawDeg] counterclockwise (seen from above). */
    fun turned(yawDeg: Double): Level {
        val r = Math.toRadians(yawDeg)
        return Level(forward * cos(r) - left * sin(r), forward * sin(r) + left * cos(r), up)
    }

    fun toCamera(): CameraPoint {
        val pitch = Math.toRadians(RobotConfig.Turret.CAMERA_PITCH_UP_DEG)
        return CameraPoint(-left, forward * sin(pitch) - up * cos(pitch), forward * cos(pitch) + up * sin(pitch))
    }

    companion object {
        fun of(p: CameraPoint): Level {
            val pitch = Math.toRadians(RobotConfig.Turret.CAMERA_PITCH_UP_DEG)
            return Level(p.z * cos(pitch) + p.y * sin(pitch), -p.x, p.z * sin(pitch) - p.y * cos(pitch))
        }
    }
}
