package org.firstinspires.ftc.teamcode.vision

import com.pedropathing.math.Pose
import kotlin.math.cos
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem.PoseSource
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * Synthetic sightings: the robot at a known pose, and each CELL's row middle
 * put into camera space with the inverse of [TagFix.robotPosition].
 */
class TagFixTest {

    private val centre = RobotConfig.Field.LENGTH_INCHES / 2.0
    private val pitch = Math.toRadians(RobotConfig.Turret.CAMERA_PITCH_UP_DEG)

    private fun seen(robotX: Double, robotY: Double, headingRad: Double, turretRad: Double, target: TagFix.FieldPoint): CameraPoint {
        val dx = target.x - robotX
        val dy = target.y - robotY
        val robotForward = dx * cos(headingRad) + dy * sin(headingRad) - RobotConfig.Turret.AXIS_FORWARD_IN
        val robotLeft = -dx * sin(headingRad) + dy * cos(headingRad)
        val forward = robotForward * cos(turretRad) + robotLeft * sin(turretRad) - RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN
        val left = -robotForward * sin(turretRad) + robotLeft * cos(turretRad)
        val up = target.heightIn - RobotConfig.Turret.LENS_HEIGHT_IN
        return CameraPoint(
            x = -left,
            y = forward * sin(pitch) - up * cos(pitch),
            z = forward * cos(pitch) + up * sin(pitch),
        )
    }

    private fun sighting(middle: CameraPoint) =
        GoalSighting(listOf(0), middle.txDeg, middle.tyDeg, centred = true, distanceIn = middle.distanceFromTurretIn, heightIn = middle.heightIn, middle = middle)

    private fun goalFrom(cell: Cell, x: Double, y: Double, headingRad: Double, turretRad: Double, raise: Double = 0.0): Pair<Cell, GoalSighting> {
        val row = TagFix.rowMiddle(cell)
        return cell to sighting(seen(x, y, headingRad, turretRad, row.copy(heightIn = row.heightIn + raise)))
    }

    private fun input(
        goals: List<Pair<Cell, GoalSighting>>,
        speed: Double = 0.0,
        turn: Double = 0.0,
        turretRad: Double? = 0.0,
        stillMs: Double = 1000.0,
        headingRad: Double = 0.0,
    ) = TagFix.Input(goals, Pose(0.0, 0.0, headingRad), speed, turn, turretRad, stillMs)

    private fun rejected(result: TagFix.Result) = (result as TagFix.Result.Rejected).reason

    @Test
    fun rowMiddleTable() {
        assertEquals(TagFix.FieldPoint(58.0, centre + 17.1, 50.5), TagFix.rowMiddle(Cell.RED_FAR))
        assertEquals(TagFix.FieldPoint(83.5, centre - 17.1, 50.5), TagFix.rowMiddle(Cell.BLUE_AUDIENCE))
    }

    @Test
    fun recoversAKnownPose() {
        val cases = listOf(
            doubleArrayOf(40.0, 30.0, 90.0, -30.0),
            doubleArrayOf(100.0, 110.0, 200.0, 45.0),
            doubleArrayOf(70.0, 20.0, 0.0, 120.0),
        )
        for ((x, y, h, t) in cases) for (cell in Cell.entries) {
            val heading = Math.toRadians(h)
            val turret = Math.toRadians(t)
            val middle = seen(x, y, heading, turret, TagFix.rowMiddle(cell))
            val (fx, fy) = TagFix.robotPosition(middle, cell, heading, turret)
            assertEquals("$cell x", x, fx, 1e-6)
            assertEquals("$cell y", y, fy, 1e-6)
        }
    }

    /**
     * Worked by hand, not through [seen]: heading 90° and turret 90° (both CCW),
     * RED_FAR's row middle at (58.0, 87.85), camera point x = -6, y = 0, z = 30
     * with the 40° pitch, lens 120/25.4 in and axis 26/25.4 in forward. Turret
     * frame: forward = 30·cos 40° + 4.7244 = 27.7057, left = 6. Robot frame:
     * forward = 1.0236 − 6 = −4.9764, left = 27.7057. At heading 90° robot
     * forward is field +y and robot left is field −x, so the row middle is
     * 27.7057 in −x and 4.9764 in −y from the robot: the robot is at
     * x = 58.0 + 27.7057 = 85.7057, y = 87.85 + 4.9764 = 92.8264.
     */
    @Test
    fun matchesAHandWorkedCase() {
        val (x, y) = TagFix.robotPosition(CameraPoint(-6.0, 0.0, 30.0), Cell.RED_FAR, Math.PI / 2, Math.PI / 2)
        assertEquals(85.7057, x, 1e-3)
        assertEquals(92.8264, y, 1e-3)
    }

    @Test
    fun fixesAtTheKnownPose() {
        val turret = Math.toRadians(30.0)
        val result = TagFix.evaluate(input(listOf(goalFrom(Cell.RED_AUDIENCE, 40.0, 30.0, 0.5, turret)), turretRad = turret, headingRad = 0.5))
        val fix = result as TagFix.Result.Fix
        assertEquals(40.0, fix.x, 1e-6)
        assertEquals(30.0, fix.y, 1e-6)
        assertEquals(listOf(Cell.RED_AUDIENCE), fix.cells)
    }

    @Test
    fun rejectsWithoutTurretAngle() {
        val goals = listOf(goalFrom(Cell.RED_AUDIENCE, 40.0, 30.0, 0.0, 0.0))
        assertEquals("no turret angle", rejected(TagFix.evaluate(input(goals, turretRad = null, speed = 50.0))))
    }

    @Test
    fun rejectsWhileMoving() {
        val goals = listOf(goalFrom(Cell.RED_AUDIENCE, 40.0, 30.0, 0.0, 0.0))
        assertEquals("robot moving", rejected(TagFix.evaluate(input(goals, speed = 2.0))))
        assertEquals("robot moving", rejected(TagFix.evaluate(input(goals, turn = -10.0))))
        assertEquals("robot moving", rejected(TagFix.evaluate(input(goals, speed = Double.NaN))))
        assertEquals(TagFix.Result.Fix::class, TagFix.evaluate(input(goals, speed = 1.9, turn = 9.9))::class)
    }

    @Test
    fun rejectsWhileTurretSettling() {
        val goals = listOf(goalFrom(Cell.RED_AUDIENCE, 40.0, 30.0, 0.0, 0.0))
        assertEquals("turret moving", rejected(TagFix.evaluate(input(goals, stillMs = 299.0))))
    }

    @Test
    fun rejectsLoweredCell() {
        val goals = listOf(goalFrom(Cell.RED_AUDIENCE, 40.0, 30.0, 0.0, 0.0, raise = -8.0))
        assertEquals("no raised tag in view", rejected(TagFix.evaluate(input(goals))))
    }

    @Test
    fun rejectsFarTags() {
        val row = TagFix.rowMiddle(Cell.RED_AUDIENCE)
        val turretX = row.x - 121.0
        val goals = listOf(goalFrom(Cell.RED_AUDIENCE, turretX - RobotConfig.Turret.AXIS_FORWARD_IN, row.y, 0.0, 0.0))
        assertEquals(121.0, goals.single().second.middle!!.distanceFromTurretIn, 1e-6)
        assertEquals("no raised tag in view", rejected(TagFix.evaluate(input(goals))))
    }

    @Test
    fun rejectsUncentredGoal() {
        val goals = listOf(Cell.RED_AUDIENCE to GoalSighting(listOf(34), 0.0, 10.0))
        assertEquals("no raised tag in view", rejected(TagFix.evaluate(input(goals))))
    }

    @Test
    fun rejectsDisagreement() {
        val goals = listOf(
            goalFrom(Cell.RED_AUDIENCE, 70.0, 20.0, 0.0, 0.0),
            goalFrom(Cell.BLUE_AUDIENCE, 74.0, 20.0, 0.0, 0.0),
        )
        assertEquals("tags disagree", rejected(TagFix.evaluate(input(goals))))
    }

    @Test
    fun acceptsAgreement() {
        val goals = listOf(
            goalFrom(Cell.RED_AUDIENCE, 70.0, 20.0, 0.0, 0.0),
            goalFrom(Cell.BLUE_AUDIENCE, 72.0, 20.0, 0.0, 0.0),
        )
        val fix = TagFix.evaluate(input(goals)) as TagFix.Result.Fix
        assertEquals(71.0, fix.x, 1e-6)
        assertEquals(20.0, fix.y, 1e-6)
        assertEquals(listOf(Cell.RED_AUDIENCE, Cell.BLUE_AUDIENCE), fix.cells)
    }

    @Test
    fun assumedParkNeedsTriangle() {
        assertEquals("press Triangle first", TagFix.allowed(PoseSource.ASSUMED_PARK, trianglePressed = false))
        assertNull(TagFix.allowed(PoseSource.ASSUMED_PARK, trianglePressed = true))
    }

    @Test
    fun autoHandoffDoesNot() {
        assertNull(TagFix.allowed(PoseSource.AUTO, trianglePressed = false))
        assertNull(TagFix.allowed(PoseSource.TAGS, trianglePressed = false))
    }
}

class GoalCellsTest {
    private fun tag(id: Int, ty: Double) = TagSighting(id, 0.0, ty)

    @Test
    fun everyCellWithTagsIsListedWithItsAlliance() {
        val goals = GoalAim.goals(listOf(tag(31, 5.0), tag(39, 7.0), tag(44, 9.0)))
        assertEquals(listOf(Cell.RED_FAR, Cell.BLUE_AUDIENCE, Cell.BLUE_FAR), goals.map { it.first })
        assertEquals(listOf(31), goals.first().second.tagIds)
    }

    @Test
    fun aCentredGoalCarriesItsRowMiddle() {
        val a = CameraPoint(-6.5, -30.0, 60.0)
        val b = CameraPoint(6.5, -30.0, 60.0)
        val goals = GoalAim.goals(listOf(TagSighting(34, a.txDeg, a.tyDeg, a), TagSighting(37, b.txDeg, b.tyDeg, b)))
        val g = goals.single().second
        assertEquals(true, g.centred)
        assertEquals(0.0, g.middle!!.x, 1e-9)
        assertEquals(-30.0, g.middle!!.y, 1e-9)
        assertNull(GoalAim.goals(listOf(tag(34, 1.0))).single().second.middle)
    }
}
