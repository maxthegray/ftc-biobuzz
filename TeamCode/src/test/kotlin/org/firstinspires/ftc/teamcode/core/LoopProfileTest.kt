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
    fun overheadIsResidueOfTotal() {
        val p = LoopProfile()
        p[LoopPhase.CLEAR_CACHES] = 1_000
        p[LoopPhase.PERIODIC] = 2_000
        p[LoopPhase.CONTROL] = 3_000
        p[LoopPhase.SCHEDULER] = 4_000
        p[LoopPhase.WRITE_HARDWARE] = 5_000
        p[LoopPhase.RECORD] = 1_000
        p.totalNanos = 20_000
        assertEquals(4_000, p.overheadNanos)
    }

    @Test
    fun overheadNeverGoesNegative() {
        val p = LoopProfile()
        p[LoopPhase.PERIODIC] = 10_000
        p.totalNanos = 5_000
        assertEquals(0, p.overheadNanos)
    }

    @Test
    fun everyPhaseHasAStableLabel() {
        // WPILOG channel names (loop/<label>Nanos) and the analyzer depend on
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
