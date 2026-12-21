package org.firstinspires.ftc.teamcode.vision

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * A raised BLUE audience CELL built from the SDK's cluster layout, not from
 * [GoalAim]'s shortcut: the opening's centre is the cluster origin; the
 * cluster frame has +X along the row, +Y towards the label band and +Z into
 * the sticker face, and every tag sits at (offset, 7.1874, -5.622). Raised,
 * the opening (-Y) faces up leaning 30° towards the robots and the sticker
 * (-Z) faces them, 30° down. Built in the camera's level frame, then tilted
 * into camera space.
 */
class OpeningCentreTest {

    private val tilt = Math.toRadians(30.0)

    /** The opening's centre [ahead] in. in front of the lens and [up] in. above it, the row turned [rowYawDeg] from square-on. */
    private fun cell(ahead: Double, left: Double, up: Double, rowYawDeg: Double): Pair<Level, List<TagSighting>> {
        val o = Level(ahead, left, up)
        val yaw = Math.toRadians(rowYawDeg)
        // Horizontal, perpendicular to the row, pointing back at the robot.
        val toRobot = Level(-cos(yaw), -sin(yaw), 0.0)
        val vertical = Level(0.0, 0.0, 1.0)
        val openingNormal = vertical * cos(tilt) + toRobot * sin(tilt)
        val y = openingNormal * -1.0
        val z = (toRobot * cos(tilt) - vertical * sin(tilt)) * -1.0
        val x = cross(y, z)
        val tags = listOf(38 to -6.5, 39 to -2.75, 40 to 2.75, 41 to 6.5).map { (id, offset) ->
            val p = (o + x * offset + y * 7.1874 + z * -5.622).toCamera()
            TagSighting(id, p.txDeg, p.tyDeg, p)
        }
        return o to tags
    }

    private operator fun Level.plus(o: Level) = Level(forward + o.forward, left + o.left, up + o.up)
    private operator fun Level.minus(o: Level) = Level(forward - o.forward, left - o.left, up - o.up)
    private operator fun Level.times(s: Double) = Level(forward * s, left * s, up * s)
    private fun cross(a: Level, b: Level) = Level(
        a.left * b.up - a.up * b.left,
        a.up * b.forward - a.forward * b.up,
        a.forward * b.left - a.left * b.forward,
    )

    @Test
    fun theGoalIsTheOpeningsCentreSquareOn() {
        val (opening, tags) = cell(ahead = 60.0, left = 5.0, up = 45.0, rowYawDeg = 0.0)
        val g = GoalAim.goal(Alliance.BLUE, tags)!!
        val o = opening.toCamera()
        assertTrue(g.centred)
        assertEquals(o.txDeg, g.txDeg, 1e-9)
        assertEquals(o.tyDeg, g.tyDeg, 1e-9)
        assertEquals(o.distanceFromTurretIn, g.distanceIn!!, 1e-9)
        assertEquals(o.heightIn, g.heightIn!!, 1e-9)
    }

    @Test
    fun theGoalIsTheOpeningsCentreFromAnAngle() {
        for (rowYaw in listOf(-50.0, -25.0, 25.0, 50.0)) {
            val (opening, tags) = cell(ahead = 50.0, left = -12.0, up = 40.0, rowYawDeg = rowYaw)
            val g = GoalAim.goal(Alliance.BLUE, tags)!!
            assertEquals("row turned $rowYaw°", opening.toCamera().txDeg, g.txDeg, 1e-9)
            assertEquals("row turned $rowYaw°", opening.toCamera().distanceFromTurretIn, g.distanceIn!!, 1e-9)
        }
    }

    @Test
    fun theTurretTurnsToTheOpeningAboutItsAxisNotByTx() {
        for ((left, rowYaw) in listOf(-12.0 to 0.0, -12.0 to 40.0, 6.0 to -30.0, 0.0 to 0.0)) {
            val (opening, tags) = cell(ahead = 50.0, left = left, up = 40.0, rowYawDeg = rowYaw)
            val g = GoalAim.goal(Alliance.BLUE, tags)!!
            val turn = Math.toDegrees(atan2(-opening.left, opening.forward + RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN))
            assertEquals("left $left, row turned $rowYaw°", turn, g.yawDeg, 1e-9)
            if (left != 0.0) assertTrue("tx must read well short of the turn here", abs(g.txDeg) < 0.9 * abs(g.yawDeg))
        }
    }

    @Test
    fun oneTagAloneTurnsByItsDirectionFromTheLens() {
        val (_, tags) = cell(ahead = 50.0, left = -12.0, up = 40.0, rowYawDeg = 0.0)
        val tag = tags.first()
        val g = GoalAim.goal(Alliance.BLUE, listOf(tag))!!
        val lens = Level.of(tag.centre!!)
        assertEquals(Math.toDegrees(atan2(-lens.left, lens.forward)), g.yawDeg, 1e-9)
    }

    @Test
    fun theOpeningIsNineInchesAboveTheRow() {
        val (opening, tags) = cell(ahead = 60.0, left = 0.0, up = 45.0, rowYawDeg = 0.0)
        val rowMiddle = tags.map { Level.of(it.centre!!) }.let { l -> Level(l.map { it.forward }.average(), l.map { it.left }.average(), l.map { it.up }.average()) }
        assertEquals(9.035, opening.up - rowMiddle.up, 1e-3)
        assertEquals(1.275, opening.forward - rowMiddle.forward, 1e-3)
    }
}
