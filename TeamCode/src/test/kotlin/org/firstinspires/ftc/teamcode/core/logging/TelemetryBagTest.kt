package org.firstinspires.ftc.teamcode.core.logging

import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeSink
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class TelemetryBagTest {

    private val clock = FakeClock()
    private val sink = FakeSink()
    private val bag = TelemetryBag(listOf(sink), transmitIntervalMs = 50.0, clock = clock)

    @Test
    fun firstFlushAlwaysTransmits() {
        bag.section("S") { put("k", "v") }
        assertTrue(bag.flush())
        assertEquals(listOf("== S =="), sink.lines)
        assertEquals(listOf("k" to "v"), sink.data)
        assertEquals(1, sink.updates)
    }

    @Test
    fun headlineGoesFirstAndLastsOneSend() {
        bag.section("S") { put("k", "v") }
        bag.headline(listOf("old"), "red")
        bag.headline(listOf("A", "B"), "red")
        assertTrue(bag.flush())
        assertEquals(listOf("A", "B", "== S =="), sink.lines)
        sink.reset()
        clock.advanceMs(50.0)
        bag.section("S") { put("k", "v") }
        assertTrue(bag.flush())
        assertEquals(listOf("== S =="), sink.lines)
    }

    @Test
    fun flushThrottlesUntilIntervalElapses() {
        assertTrue(bag.flush())
        clock.advanceMs(10.0)
        assertFalse(bag.flush())
        clock.advanceMs(39.0)
        assertFalse(bag.flush())
        clock.advanceMs(1.0)
        assertTrue(bag.flush())
    }

    @Test
    fun sectionEntriesOverwriteWithinWindow() {
        bag.flush()
        sink.reset()
        bag.section("S") { put("k", "old") }
        bag.section("S") { put("k", "new") }
        clock.advanceMs(50.0)
        assertTrue(bag.flush())
        assertEquals(listOf("k" to "new"), sink.data)
    }

    @Test
    fun stateIsClearedAfterTransmit() {
        bag.section("S") { put("k", "v") }
        bag.flush()
        sink.reset()
        clock.advanceMs(50.0)
        assertTrue(bag.flush())
        assertTrue(sink.lines.isEmpty())
        assertTrue(sink.data.isEmpty())
        assertEquals(1, sink.updates)
    }

    @Test
    fun doublesUseDecimalsHint() {
        bag.section("S") {
            put("a", 1.23456, decimals = 2)
            put("b", 2.0)
        }
        bag.flush()
        assertEquals(listOf("a" to "1.23", "b" to "2.000"), sink.data)
    }

    @Test
    fun doubleViaAnyOverloadStillFormats() {
        val anyValue: Any = 3.14159
        bag.section("S") { put("k", anyValue) }
        bag.flush()
        assertEquals(listOf("k" to "3.142"), sink.data)
    }

    @Test
    fun formatValueCases() {
        assertEquals("null", TelemetryBag.formatValue(null))
        assertEquals("0.500", TelemetryBag.formatValue(0.5))
        assertEquals("0.250", TelemetryBag.formatValue(0.25f))
        assertEquals("(1.00, 2.00, 90.0°)", TelemetryBag.formatValue(Pose(1.0, 2.0, Math.PI / 2)))
        assertEquals("(1.00, 2.00)", TelemetryBag.formatValue(Vector2D.cartesian(1.0, 2.0)))
        assertEquals("text", TelemetryBag.formatValue("text"))
        assertEquals("true", TelemetryBag.formatValue(true))
    }

    @Test
    fun emptySectionsAreNotTransmitted() {
        bag.section("Empty") { }
        bag.flush()
        assertTrue(sink.lines.isEmpty())
    }

    @Test
    fun failingSinkIsDisabledWithoutBlockingHealthySinkOrReplayingData() {
        var failingCalls = 0
        val failing = object : TelemetryBag.Sink {
            override fun addLine(text: String) {
                failingCalls++
                error("sink failed")
            }

            override fun addData(key: String, value: String) {
                failingCalls++
                error("sink failed")
            }

            override fun update() {
                failingCalls++
                error("sink failed")
            }
        }
        val healthy = FakeSink()
        val isolatedBag = TelemetryBag(
            listOf(failing, healthy),
            transmitIntervalMs = 50.0,
            clock = clock,
        )
        isolatedBag.section("S") { put("k", "v") }

        assertTrue(isolatedBag.flush())
        assertEquals(1, failingCalls)
        assertEquals(listOf("== S =="), healthy.lines)
        assertEquals(listOf("k" to "v"), healthy.data)
        assertEquals(1, healthy.updates)

        healthy.reset()
        isolatedBag.section("S") { put("k", "v2") }
        clock.advanceMs(50.0)
        assertTrue(isolatedBag.flush())
        assertEquals(1, failingCalls)
        assertEquals(listOf("k" to "v2"), healthy.data)
        assertEquals(1, healthy.updates)
    }

    @Test
    fun flushClearsBuffersEvenWhenFormattingThrows() {
        val badValue = object {
            override fun toString(): String = error("format failed")
        }
        bag.section("S") { put("bad", badValue) }

        assertThrows(IllegalStateException::class.java) { bag.flush() }

        sink.reset()
        clock.advanceMs(50.0)
        assertTrue(bag.flush())
        assertTrue(sink.lines.isEmpty())
        assertTrue(sink.data.isEmpty())
        assertEquals(1, sink.updates)
    }
}
