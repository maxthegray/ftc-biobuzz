package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class DriverBuzzTest {
    private val pad = Gamepad()
    private val clock = FakeClock()
    private val buzz = DriverBuzz(pad, clock)

    /** Total length of the rumble sent since the last call, ms, and how many motors it uses; null if none was sent. */
    private fun sent(): Pair<Int, Int>? = pad.rumbleQueue.poll()?.let { effect ->
        effect.steps.sumOf { it.duration } to listOf(effect.steps.maxOf { it.large }, effect.steps.maxOf { it.small }).count { it > 0 }
    }

    private val warning = DriverBuzz.WARNING_MS to 2

    @Test
    fun warnsOnceWhenDrivingGoesRobotCentric() {
        buzz.update(bursting = false, moving = false, fallback = false)
        assertEquals(null, sent())
        buzz.update(bursting = false, moving = false, fallback = true)
        assertEquals(warning, sent())
        repeat(300) {
            clock.advanceMs(20.0)
            buzz.update(bursting = false, moving = false, fallback = true)
        }
        assertEquals(null, sent())
    }

    @Test
    fun aBurstDoesNotCutTheWarningShort() {
        buzz.update(bursting = true, moving = true, fallback = false)
        assertTrue(sent() != warning)
        buzz.update(bursting = true, moving = false, fallback = true)
        assertEquals(warning, sent())
        clock.advanceMs(500.0)
        buzz.update(bursting = true, moving = false, fallback = true)
        assertEquals("not stopped", null, sent())
        clock.advanceMs(500.0)
        buzz.update(bursting = false, moving = false, fallback = true)
        assertEquals("not replaced by the end-of-burst blips", null, sent())
    }

    @Test
    fun aBurstEndingAfterTheWarningStillBlips() {
        buzz.update(bursting = true, moving = false, fallback = true)
        assertEquals(warning, sent())
        clock.advanceMs(DriverBuzz.WARNING_MS + 20.0)
        buzz.update(bursting = false, moving = false, fallback = true)
        assertEquals(1, sent()?.second)
    }

    @Test
    fun buzzesWhileABurstWaitsForTheRobotToStop() {
        buzz.update(bursting = true, moving = true, fallback = false)
        assertTrue(pad.isRumbling)
        buzz.update(bursting = true, moving = false, fallback = false)
        assertFalse(pad.isRumbling)
    }
}
