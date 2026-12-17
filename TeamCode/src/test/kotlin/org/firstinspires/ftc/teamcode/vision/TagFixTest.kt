package org.firstinspires.ftc.teamcode.vision

import kotlin.math.cos
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class TagFixTest {

    private val robotX = 40.0
    private val robotY = 30.0
    private val headingRad = Math.toRadians(70.0)
    private val turretDeg = 25.0

    /** What the camera reports for tag [id] seen from the robot above, through the inverse of the fix's chain. */
    private fun sighting(id: Int, raised: Boolean, heightIn: Double = if (raised) TagFix.RAISED_HEIGHT_IN else TagFix.LOWERED_HEIGHT_IN, nudgeX: Double = 0.0): TagSighting {
        val tag = TagFix.tagField(id, raised)!!
        val dx = tag.x + nudgeX - robotX
        val dy = tag.y - robotY
        val forward = dx * cos(headingRad) + dy * sin(headingRad) - RobotConfig.Turret.AXIS_FORWARD_IN
        val left = -dx * sin(headingRad) + dy * cos(headingRad)
        val t = Math.toRadians(turretDeg)
        val turretForward = forward * cos(t) + left * sin(t)
        val turretLeft = -forward * sin(t) + left * cos(t)
        val level = Level(turretForward - RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN, turretLeft, heightIn - RobotConfig.Turret.LENS_HEIGHT_IN)
        return TagSighting(id, 0.0, 0.0, level.toCamera())
    }

    private fun fix(result: TagFix.Result): TagFix.Result.Fix {
        assertTrue("expected a fix, got $result", result is TagFix.Result.Fix)
        return result as TagFix.Result.Fix
    }

    @Test
    fun raisedTagsGiveTheRobotsPosition() {
        val tags = (34..41).map { sighting(it, raised = true) }
        val f = fix(TagFix.estimate(tags, headingRad, turretDeg, raised = true))
        assertEquals(robotX, f.x, 1e-6)
        assertEquals(robotY, f.y, 1e-6)
        assertEquals(8, f.tags)
        assertEquals(0.0, f.headingErrorDeg, 1e-6)
    }

    @Test
    fun farCellsCountTheirRowTheOtherWay() {
        val tags = (30..33).map { sighting(it, raised = true) }
        val f = fix(TagFix.estimate(tags, headingRad, turretDeg, raised = true))
        assertEquals(robotX, f.x, 1e-6)
        assertEquals(robotY, f.y, 1e-6)
        assertEquals(0.0, f.headingErrorDeg, 1e-6)
    }

    @Test
    fun aHeadingReadingHighShowsAsAPositiveError() {
        val tags = (34..37).map { sighting(it, raised = true) }
        val f = fix(TagFix.estimate(tags, headingRad + Math.toRadians(3.0), turretDeg, raised = true))
        assertEquals(3.0, f.headingErrorDeg, 1e-6)
    }

    @Test
    fun loweredTagsOnlyCountAsLowered() {
        val tags = (42..45).map { sighting(it, raised = false) }
        assertEquals(TagFix.Result.Rejected("no raised tag"), TagFix.estimate(tags, headingRad, turretDeg, raised = true))
        val f = fix(TagFix.estimate(tags, headingRad, turretDeg, raised = false))
        assertEquals(robotX, f.x, 1e-6)
        assertEquals(robotY, f.y, 1e-6)
    }

    @Test
    fun aHiveMidPivotIsLeftOut() {
        val tags = (34..37).map { sighting(it, raised = true, heightIn = 41.0) }
        assertEquals(TagFix.Result.Rejected("no raised tag"), TagFix.estimate(tags, headingRad, turretDeg, raised = true))
    }

    @Test
    fun aMisplacedTagIsOutvoted() {
        val tags = (34..36).map { sighting(it, raised = true) } + sighting(37, raised = true, nudgeX = 10.0)
        val f = fix(TagFix.estimate(tags, headingRad, turretDeg, raised = true))
        assertEquals(3, f.tags)
        assertEquals(robotX, f.x, 1e-6)
    }

    @Test
    fun oneTagIsNotEnoughAndOtherTagsDontCount() {
        val tags = listOf(sighting(34, raised = true), TagSighting(117, 0.0, 0.0, CameraPoint(0.0, -10.0, 60.0)))
        assertEquals(TagFix.Result.Rejected("one tag"), TagFix.estimate(tags, headingRad, turretDeg, raised = true))
    }
}
