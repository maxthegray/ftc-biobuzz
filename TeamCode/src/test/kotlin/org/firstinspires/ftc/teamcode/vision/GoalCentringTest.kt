package org.firstinspires.ftc.teamcode.vision

import kotlin.math.sqrt
import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * A synthetic CELL in camera space: its tag row's middle at [middle], running
 * along [along] (normalised), with each tag's tx/ty what a pinhole camera
 * would report, plus a crosshair offset.
 */
class GoalCentringTest {

    private val middle = CameraPoint(8.0, -30.0, 60.0)
    private val along = unit(1.0, 0.1, 0.6)
    private val offsets = mapOf(30 to -6.5, 31 to -2.75, 32 to 2.75, 33 to 6.5)

    /** Where the goal is: the CELL opening's centre for this row (its own test is in [OpeningCentreTest]). */
    private val aim get() = GoalAim.openingCentre(middle, along)

    private fun unit(x: Double, y: Double, z: Double): CameraPoint {
        val n = sqrt(x * x + y * y + z * z)
        return CameraPoint(x / n, y / n, z / n)
    }

    private fun tag(
        id: Int,
        crosshairTxDeg: Double = 0.0,
        scale: Double = 1.0,
        flipX: Boolean = false,
        withCentre: Boolean = true,
    ): TagSighting {
        val s = offsets.getValue(id)
        val p = CameraPoint(middle.x + s * along.x, middle.y + s * along.y, middle.z + s * along.z)
        val reported = CameraPoint(p.x * scale * (if (flipX) -1 else 1), p.y * scale, p.z * scale)
        return TagSighting(id, p.txDeg + crosshairTxDeg, p.tyDeg, reported.takeIf { withCentre })
    }

    private fun goal(vararg tags: TagSighting) = GoalAim.goal(Alliance.RED, tags.toList())!!

    @Test
    fun allFourTagsAimAtTheOpening() {
        val g = goal(tag(30), tag(31), tag(32), tag(33))
        assertTrue(g.centred)
        assertEquals(aim.txDeg, g.txDeg, 1e-9)
        assertEquals(aim.tyDeg, g.tyDeg, 1e-9)
        assertEquals(aim.distanceFromTurretIn, g.distanceIn!!, 1e-9)
        assertEquals(aim.heightIn, g.heightIn!!, 1e-9)
    }

    @Test
    fun tagsFromOneSideStillAimAtTheOpening() {
        val plainAverage = (tag(30).txDeg + tag(31).txDeg) / 2
        assertTrue("the plain average must be visibly off for this test to mean anything", kotlin.math.abs(plainAverage - middle.txDeg) > 3.0)
        val g = goal(tag(30), tag(31))
        assertTrue(g.centred)
        assertEquals(aim.txDeg, g.txDeg, 1e-9)
        assertEquals(aim.tyDeg, g.tyDeg, 1e-9)
    }

    @Test
    fun theAimPointDoesNotJumpAsTagsComeAndGo() {
        val sets = listOf(listOf(30, 31, 32, 33), listOf(31, 32, 33), listOf(32, 33), listOf(30, 33), listOf(30, 31, 32))
        for (ids in sets) {
            val g = goal(*ids.map { tag(it) }.toTypedArray())
            assertEquals("tags $ids", aim.txDeg, g.txDeg, 1e-9)
        }
    }

    @Test
    fun theCrosshairOffsetIsKept() {
        val g = goal(tag(32, crosshairTxDeg = 2.0), tag(33, crosshairTxDeg = 2.0))
        assertTrue(g.centred)
        assertEquals(aim.txDeg + 2.0, g.txDeg, 1e-9)
    }

    @Test
    fun aWrongTagSizeFallsBackToThePlainAverage() {
        val tags = arrayOf(tag(30, scale = 1.5), tag(31, scale = 1.5))
        val g = goal(*tags)
        assertFalse(g.centred)
        assertNull(g.distanceIn)
        assertNull(g.heightIn)
        assertEquals(tags.map { it.txDeg }.average(), g.txDeg, 1e-9)
    }

    @Test
    fun aMirroredPoseFallsBackToThePlainAverage() {
        assertFalse(goal(tag(30, flipX = true), tag(31, flipX = true)).centred)
    }

    @Test
    fun oneTagOrAMissingCentreFallsBackToThePlainAverage() {
        assertFalse(goal(tag(31)).centred)
        assertEquals(tag(31).txDeg, goal(tag(31)).txDeg, 1e-9)
        assertFalse(goal(tag(30), tag(31), tag(32, withCentre = false)).centred)
    }

    @Test
    fun theSameTagTwiceIsNotARow() {
        assertFalse(goal(tag(31), tag(31)).centred)
    }

    @Test
    fun everyCellUsesTheSameRowLayout() {
        for (first in listOf(30, 34, 38, 42)) {
            val tags = listOf(first + 2, first + 3).map { id -> tag(30 + (id - first)).copy(id = id) }
            val alliance = if (first < 38) Alliance.RED else Alliance.BLUE
            val g = GoalAim.goal(alliance, tags)!!
            assertTrue("cell $first", g.centred)
            assertEquals("cell $first", aim.txDeg, g.txDeg, 1e-9)
        }
    }
}
