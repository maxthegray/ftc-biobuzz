package org.firstinspires.ftc.teamcode.vision

import kotlin.math.abs
import kotlin.math.sqrt
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.After
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * A BLUE audience CELL (tags 38–41) whose row runs along a fixed field
 * direction, seen by a camera turned [yawDeg] CCW. Points are built in the
 * camera's level frame and tilted into camera space.
 */
class GoalLockTest {

    private val clock = FakeClock()
    private val lock = GoalLock(Alliance.BLUE, clock)
    private val rowInField = unit(Level(0.3, -1.0, 0.1))
    private val offsets = mapOf(38 to -6.5, 39 to -2.75, 40 to 2.75, 41 to 6.5, 42 to -6.5, 43 to -2.75, 44 to 2.75, 45 to 6.5)

    private val dropUpsideDown = GoalAimConfig.dropUpsideDown

    @After
    fun restoreConfig() {
        GoalAimConfig.dropUpsideDown = dropUpsideDown
    }

    private fun TagSighting.upsideDown() = copy(diagonalDeg = GoalAimConfig.uprightDiagonalDeg + 180.0)
    private fun TagSighting.upright() = copy(diagonalDeg = GoalAimConfig.uprightDiagonalDeg)

    private fun unit(l: Level): Level {
        val n = sqrt(l.forward * l.forward + l.left * l.left + l.up * l.up)
        return Level(l.forward / n, l.left / n, l.up / n)
    }

    /** The row's middle as the camera sees it: [forward] ahead, [left] to the left, [up] above the lens. */
    private class Scene(val yawDeg: Double, forward: Double, left: Double, up: Double) {
        val middle = Level(forward, left, up)
    }

    private fun Scene.middleCamera() = GoalAim.openingCentre(middle.toCamera(), rowInField.turned(-yawDeg).toCamera())

    private fun Scene.tag(id: Int): TagSighting {
        val along = rowInField.turned(-yawDeg)
        val s = offsets.getValue(id)
        val p = Level(middle.forward + s * along.forward, middle.left + s * along.left, middle.up + s * along.up).toCamera()
        return TagSighting(id, p.txDeg, p.tyDeg, p)
    }

    @Test
    fun oneTagAimsAtTheRememberedMiddleFromANewAngle() {
        val learned = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 20.0)
        val fit = lock.goal(listOf(38, 39, 40, 41).map { learned.tag(it) }, 0.0)!!
        assertTrue(fit.centred)
        assertEquals(learned.middleCamera().txDeg, fit.txDeg, 1e-9)

        // The turret and robot turned 35° and the robot drove; only tag 41 is left.
        val now = Scene(yawDeg = 35.0, forward = 55.0, left = -12.0, up = 22.0)
        val single = now.tag(41)
        assertTrue("one tag alone must be visibly off the middle", abs(single.txDeg - now.middleCamera().txDeg) > 3.0)
        val g = lock.goal(listOf(single), 35.0)!!
        assertTrue(g.centred)
        assertEquals(now.middleCamera().txDeg, g.txDeg, 1e-9)
        assertEquals(now.middleCamera().tyDeg, g.tyDeg, 1e-9)
    }

    @Test
    fun withoutARowSeenOneTagIsAimedAtAsItIs() {
        val scene = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 20.0)
        val single = scene.tag(41)
        val g = lock.goal(listOf(single), 0.0)!!
        assertFalse(g.centred)
        assertEquals(single.txDeg, g.txDeg, 1e-9)
    }

    @Test
    fun nothingIsLearnedWhileTheTurretIsMoving() {
        val scene = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 20.0)
        lock.goal(listOf(38, 39, 40, 41).map { scene.tag(it) }, Double.NaN)
        assertFalse(lock.goal(listOf(scene.tag(41)), 0.0)!!.centred)
    }

    @Test
    fun theRowIsForgottenAfterThreeSeconds() {
        val scene = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 20.0)
        lock.goal(listOf(38, 39, 40, 41).map { scene.tag(it) }, 0.0)
        clock.advanceMs(2900.0)
        assertTrue(lock.goal(listOf(scene.tag(41)), 0.0)!!.centred)
        clock.advanceMs(200.0)
        assertFalse(lock.goal(listOf(scene.tag(41)), 0.0)!!.centred)
    }

    @Test
    fun theHigherCellTakesOverAsSoonAsItShows() {
        val lowered = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 23.0)
        val raised = Scene(yawDeg = 0.0, forward = 70.0, left = -15.0, up = 38.0)
        lock.goal(listOf(lowered.tag(38), lowered.tag(39)), 0.0)
        assertEquals(Cell.BLUE_AUDIENCE, lock.locked)

        val g = lock.goal(listOf(lowered.tag(38), lowered.tag(39), raised.tag(42)), 0.0)!!
        assertEquals(Cell.BLUE_FAR, lock.locked)
        assertEquals(listOf(42), g.tagIds)
        assertFalse("the lowered CELL's row must not be used for the raised one", g.centred)
    }

    @Test
    fun theLowerCellCannotTakeTheAim() {
        val lowered = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 23.0)
        val raised = Scene(yawDeg = 0.0, forward = 70.0, left = -15.0, up = 38.0)
        lock.goal(listOf(raised.tag(42), raised.tag(43)), 0.0)
        val g = lock.goal(listOf(raised.tag(45), lowered.tag(38), lowered.tag(39), lowered.tag(40)), 0.0)!!
        assertEquals(Cell.BLUE_FAR, lock.locked)
        assertEquals(listOf(45), g.tagIds)
        assertTrue(g.centred)
    }

    @Test
    fun aFrameShowingOnlyTheOtherCellDoesNotTakeTheAim() {
        val locked = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 38.0)
        val other = Scene(yawDeg = 0.0, forward = 70.0, left = -15.0, up = 23.0)
        lock.goal(listOf(42, 43, 44, 45).map { locked.tag(it) }, 0.0)
        clock.advanceMs(20.0)
        assertNull(lock.goal(listOf(other.tag(38)), 0.0))
        assertEquals(Cell.BLUE_FAR, lock.locked)
        clock.advanceMs(20.0)
        assertEquals(Cell.BLUE_FAR, lock.locked)
        assertTrue(lock.goal(listOf(42, 43).map { locked.tag(it) }, 0.0)!!.centred)
    }

    @Test
    fun theOtherCellTakesTheAimOnceTheLockedOneIsGoneAQuarterSecond() {
        val locked = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 38.0)
        val other = Scene(yawDeg = 0.0, forward = 70.0, left = -15.0, up = 23.0)
        lock.goal(listOf(42, 43).map { locked.tag(it) }, 0.0)
        clock.advanceMs(200.0)
        assertNull(lock.goal(listOf(other.tag(38)), 0.0))
        clock.advanceMs(60.0)
        assertEquals(listOf(38), lock.goal(listOf(other.tag(38)), 0.0)!!.tagIds)
        assertEquals(Cell.BLUE_AUDIENCE, lock.locked)
    }

    @Test
    fun theLastCellIsKeptAfterItIsLost() {
        val seen = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 38.0)
        assertNull(lock.lastCell)
        lock.goal(listOf(42, 43).map { seen.tag(it) }, 0.0)
        clock.advanceMs(300.0)
        assertNull(lock.goal(emptyList(), 0.0))
        assertNull(lock.locked)
        assertEquals(Cell.BLUE_FAR, lock.lastCell)
    }

    @Test
    fun anUpsideDownCellCannotTakeTheAimEvenWhenHigher() {
        GoalAimConfig.dropUpsideDown = true
        val raised = Scene(yawDeg = 0.0, forward = 70.0, left = -15.0, up = 23.0)
        val lowered = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 38.0)
        val g = lock.goal(listOf(42, 43).map { raised.tag(it).upright() } + listOf(38, 39).map { lowered.tag(it).upsideDown() }, 0.0)!!
        assertEquals(Cell.BLUE_FAR, lock.locked)
        assertEquals(listOf(42, 43), g.tagIds)
    }

    @Test
    fun upsideDownTagsAloneAreNoGoal() {
        GoalAimConfig.dropUpsideDown = true
        val lowered = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 23.0)
        assertNull(lock.goal(listOf(38, 39).map { lowered.tag(it).upsideDown() }, 0.0))
        assertNull(lock.locked)
    }

    @Test
    fun upsideDownTagsDoNotKeepTheLockedCellHeld() {
        GoalAimConfig.dropUpsideDown = true
        val locked = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 38.0)
        val other = Scene(yawDeg = 0.0, forward = 70.0, left = -15.0, up = 23.0)
        lock.goal(listOf(42, 43).map { locked.tag(it) }, 0.0)
        clock.advanceMs(200.0)
        assertNull(lock.goal(listOf(locked.tag(44).upsideDown(), other.tag(38)), 0.0))
        clock.advanceMs(60.0)
        assertEquals(listOf(38), lock.goal(listOf(locked.tag(44).upsideDown(), other.tag(38)), 0.0)!!.tagIds)
        assertEquals(Cell.BLUE_AUDIENCE, lock.locked)
    }

    @Test
    fun anUpsideDownTagIsLeftOutOfTheLockedCellsFit() {
        GoalAimConfig.dropUpsideDown = true
        val scene = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 20.0)
        val g = lock.goal(listOf(scene.tag(38), scene.tag(39).upsideDown(), scene.tag(40), scene.tag(41)), 0.0)!!
        assertEquals(listOf(38, 40, 41), g.tagIds)
        assertTrue(g.centred)
        assertEquals(scene.middleCamera().txDeg, g.txDeg, 1e-9)
    }

    @Test
    fun anUpsideDownTagTeachesNoRow() {
        GoalAimConfig.dropUpsideDown = true
        val scene = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 20.0)
        lock.goal(listOf(scene.tag(40), scene.tag(41).upsideDown()), 0.0)
        assertFalse(lock.goal(listOf(scene.tag(40)), 0.0)!!.centred)
    }

    @Test
    fun withDroppingOffUpsideDownTagsCount() {
        GoalAimConfig.dropUpsideDown = false
        val raised = Scene(yawDeg = 0.0, forward = 70.0, left = -15.0, up = 23.0)
        val lowered = Scene(yawDeg = 0.0, forward = 70.0, left = 10.0, up = 38.0)
        lock.goal(listOf(42, 43).map { raised.tag(it).upright() } + listOf(38, 39).map { lowered.tag(it).upsideDown() }, 0.0)
        assertEquals(Cell.BLUE_AUDIENCE, lock.locked)
    }
}
