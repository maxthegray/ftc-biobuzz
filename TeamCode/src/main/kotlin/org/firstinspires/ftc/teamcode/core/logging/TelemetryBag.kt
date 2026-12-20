package org.firstinspires.ftc.teamcode.core.logging

import com.bylazar.telemetry.TelemetryManager
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.pedropathing.math.Velocity
import com.qualcomm.robotcore.util.RobotLog
import java.util.Locale
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.core.Clock

/**
 * Telemetry for the Driver Station and Panels at once. `OpModeBase` flushes it
 * every loop; it only sends every [TRANSMIT_INTERVAL_MS] (20 Hz), because nobody
 * reads faster and sending is slow. Values are formatted when sent.
 *
 * ```kotlin
 * telemetryBag.section("Drive") {
 *     put("pose", drive.pose)
 *     put("speed", speed, decimals = 1)
 * }
 * ```
 *
 * [headline] lines go above every section, large on the Driver Station
 * (which shows telemetry as HTML, so text is escaped).
 *
 * A section key keeps its latest value until sent. A sink that throws is switched off for the rest of the op-mode, so a Panels
 * failure can't take the Driver Station's telemetry with it.
 */
class TelemetryBag internal constructor(
    private val sinks: List<Sink>,
    transmitIntervalMs: Double,
    private val clock: Clock,
) {
    constructor(
        dsTelemetry: Telemetry,
        panels: TelemetryManager,
    ) : this(
        listOf(
            object : Sink {
                init { dsTelemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML) }
                override fun addLine(text: String) { dsTelemetry.addLine(escapeHtml(text)) }
                // "%s" keeps a % in the value from being read as a format (the SDK formats later, outside the op-mode's try).
                override fun addData(key: String, value: String) { dsTelemetry.addData(escapeHtml(key), "%s", escapeHtml(value)) }
                override fun addHeadline(text: String, color: String) {
                    dsTelemetry.addLine("<big><big><b><font color=\"$color\">${escapeHtml(text)}</font></b></big></big>")
                }
                override fun update() { dsTelemetry.update() }
            },
            object : Sink {
                override fun addLine(text: String) { panels.addLine(text) }
                override fun addData(key: String, value: String) { panels.addData(key, value) }
                override fun update() { panels.update() }
            },
        ),
        TRANSMIT_INTERVAL_MS,
        Clock.SYSTEM,
    )

    interface Sink {
        fun addLine(text: String)
        fun addData(key: String, value: String)
        fun addHeadline(text: String, color: String) = addLine(text)
        fun update()
    }

    private val transmitIntervalNs = (transmitIntervalMs * 1_000_000.0).toLong()
    private var lastTransmitNs = Long.MIN_VALUE
    private val enabledSinks = BooleanArray(sinks.size) { true }
    private val sections = linkedMapOf<String, LinkedHashMap<String, Any?>>()
    private var headlines: List<String> = emptyList()
    private var headlineColor = ""

    /** Replaces the lines shown above every section until the next send; [color] is an HTML colour for the Driver Station. */
    fun headline(lines: List<String>, color: String) {
        headlines = lines
        headlineColor = color
    }

    fun section(name: String, block: Section.() -> Unit) {
        Section(sections.getOrPut(name) { LinkedHashMap() }).block()
    }

    /** Sends everything if [transmitIntervalMs] has passed; returns true when it did. */
    fun flush(): Boolean {
        val now = clock.nanos()
        if (lastTransmitNs != Long.MIN_VALUE && now - lastTransmitNs < transmitIntervalNs) return false
        lastTransmitNs = now
        try {
            for (line in headlines) forEachSink { it.addHeadline(line, headlineColor) }
            for ((name, entries) in sections) {
                if (entries.isEmpty()) continue
                forEachSink { it.addLine("== $name ==") }
                for ((key, value) in entries) {
                    val text = formatValue(value)
                    forEachSink { it.addData(key, text) }
                }
            }
            forEachSink { it.update() }
        } finally {
            headlines = emptyList()
            for (entries in sections.values) entries.clear()
        }
        return true
    }

    private inline fun forEachSink(action: (Sink) -> Unit) {
        sinks.forEachIndexed { i, sink ->
            if (!enabledSinks[i]) return@forEachIndexed
            try {
                action(sink)
            } catch (t: Throwable) {
                enabledSinks[i] = false
                RobotLog.ee("TelemetryBag", t, "Telemetry sink disabled")
            }
        }
    }

    class Section internal constructor(private val entries: LinkedHashMap<String, Any?>) {
        fun put(key: String, value: Any?) {
            entries[key] = value
        }

        fun put(key: String, value: Double, decimals: Int = 3) {
            entries[key] = Decimal(value, decimals)
        }
    }

    private class Decimal(val value: Double, val decimals: Int)

    companion object {
        const val TRANSMIT_INTERVAL_MS = 50.0

        internal fun escapeHtml(text: String): String =
            text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")

        // Locale pinned so a hub or laptop locale can't switch to comma decimals.
        internal fun formatValue(value: Any?): String = when (value) {
            null -> "null"
            is Decimal -> "%.${value.decimals}f".format(Locale.US, value.value)
            is Pose -> "(%.2f, %.2f, %.1f°)".format(Locale.US, value.x(), value.y(), Math.toDegrees(value.heading()))
            is Velocity -> "(%.2f, %.2f, %.1f°/s)".format(Locale.US, value.vx, value.vy, Math.toDegrees(value.omega))
            is Vector2D -> "(%.2f, %.2f)".format(Locale.US, value.x(), value.y())
            is Double, is Float -> "%.3f".format(Locale.US, value)
            else -> value.toString()
        }
    }
}
