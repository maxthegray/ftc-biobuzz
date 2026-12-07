package org.firstinspires.ftc.teamcode.core

import org.junit.Assert.assertEquals
import org.junit.Test

class LoopProfileTest {

    @Test
    fun theLongestLoopIsKeptUntilReset() {
        val p = LoopProfile()
        p.totalNanos = 9_000
        p.totalNanos = 4_000
        assertEquals(9_000, p.maxTotalNanos)
        p.resetMaxima()
        assertEquals(4_000, p.totalNanos)
        assertEquals(0, p.maxTotalNanos)
    }

    @Test
    fun everyPhaseHasAStableLabel() {
        // WPILOG channel names (loop/windowMax/<label>Nanos) and the analyzer depend on
        // these exact stems — renaming one breaks post-match tooling.
        assertEquals(
            listOf(
                "clearCaches", "periodic", "input", "control",
                "scheduler", "writeHardware", "telemetry", "record",
            ),
            LoopPhase.entries.map { it.label },
        )
    }
}
