package org.firstinspires.ftc.teamcode.core.logging

import com.qualcomm.robotcore.util.RobotLog
import java.io.BufferedOutputStream
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.max
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.GamepadEx
import org.firstinspires.ftc.teamcode.core.LoopPhase
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.subsystems.DriveTelemetrySource

/**
 * One WPILOG file per op-mode run, for MaxScope and AdvantageScope.
 * Pose, gamepads, loop timing, battery and every subsystem's [StateLog]
 * channels are sampled at up to 100 Hz; `events` and the command history keep
 * their own timestamps. A full SD card or other I/O error turns the recorder
 * off for the run; a subsystem whose `logState` throws loses only its own
 * channels. The robot keeps running either way.
 */
class FlightRecorder private constructor(
    private val writer: WpiLogWriter,
    private val gamepad1: () -> GamepadEx?,
    private val gamepad2: () -> GamepadEx?,
    private val batteryVoltage: () -> Double?,
    private val clock: Clock,
) : AutoCloseable {
    private val startNs = clock.nanos()
    private var enabled = true
    private var lastFlushNs = startNs
    private var nextSampleNs = Long.MIN_VALUE
    private var sampledThisLoop = false
    private var sampleTimestampUs = 0L
    private var lastEventUs = Long.MIN_VALUE
    // 0: the initial empty active set and lost count are written at 0 µs.
    private var lastCommandEventUs = 0L
    private var lastActiveCommands = ""
    private var writtenLostCommandRecords = 0L
    private var windowMaxTotalNanos = 0L
    private val windowMaxPhaseNanos = LongArray(LoopPhase.entries.size)

    // Resolved once and reused: record() runs every tick, so no per-tick
    // subsystem filtering or array allocation.
    private var driveSource: DriveTelemetrySource? = null
    private var driveResolved = false
    private val poseValues = DoubleArray(3)
    private val velocityValues = DoubleArray(3)
    private val axesValues = DoubleArray(6)
    private val fieldPoseBytes = ByteArray(WpiStruct.POSE2D_SIZE)

    init {
        // Ahead of any struct channel, so the decoder resolves Pose2d on the
        // first record instead of queueing it. Initialisers run in textual
        // order, so this block must stay above the entries below.
        WpiStruct.declareSchemas(writer)
    }

    /**
     * The same pose as [pose], re-encoded for AdvantageScope's 2D Field tab:
     * a WPILib struct in the FTC field frame — metres about the field centre,
     * rotated by the season's [RobotConfig.Field.FIELD_VIEW_QUARTER_TURNS].
     * [pose] stays in raw Pedro inches because that is what the line-graph
     * tab, `analyze_wpilog.py`, and the poses in `Constants.java` are all in —
     * reading a tuning number off a metric graph is its own bug.
     */
    private val fieldPose = writer.startEntry("Field/Robot", WpiStruct.POSE2D_TYPE)
    private val pose = writer.startEntry("pose", "double[]")
    private val velocity = writer.startEntry("velocity", "double[]")
    private val driveMode = writer.startEntry("driveMode", "string")
    private val gamepad1Axes = writer.startEntry("gamepad1/axes", "double[]")
    private val gamepad1Buttons = writer.startEntry("gamepad1/buttons", "int64")
    private val gamepad2Axes = writer.startEntry("gamepad2/axes", "double[]")
    private val gamepad2Buttons = writer.startEntry("gamepad2/buttons", "int64")
    private val loopTotal = writer.startEntry("loop/totalNanos", "int64")
    private val loopPhaseEntries = IntArray(LoopPhase.entries.size) { i ->
        writer.startEntry("loop/${LoopPhase.entries[i].label}Nanos", "int64")
    }
    private val loopWindowMaxTotal = writer.startEntry("loop/windowMaxTotalNanos", "int64")
    private val loopHubPower = writer.startEntry("loop/hubPowerNanos", "int64")
    private val loopWindowMaxPhaseEntries = IntArray(LoopPhase.entries.size) { i ->
        writer.startEntry("loop/windowMax/${LoopPhase.entries[i].label}Nanos", "int64")
    }
    private val battery = writer.startEntry("battery", "double")
    private val events = writer.startEntry("events", "string")
    private val commandEvents = writer.startEntry("commands/events", "string")
    private val activeCommands = writer.startEntry("commands/active", "string")
    private val lostCommandRecords = writer.startEntry("commands/lost", "int64").also {
        // Declares traced history from the first record: nothing active, nothing lost.
        writer.appendString(activeCommands, "", 0L)
        writer.appendInt64(it, 0L, 0L)
    }
    private val followTranslationalError = writer.startEntry("follow/translationalErrorIn", "double")
    private val followHeadingError = writer.startEntry("follow/headingErrorRad", "double")
    /** `[currentAmps, volts]` entries per hub label, created at the hub's first reading. */
    private val hubEntries = HashMap<String, IntArray>()

    // Subsystem channels (SubsystemBase.logState) are created lazily on first
    // put and cached by full name. One reusable sink instance — no per-tick
    // allocation beyond a first-time channel registration.
    private val channelIds = HashMap<String, Int>()
    private val lastStrings = HashMap<String, String>()
    private val disabledSubsystemLogs = HashSet<SubsystemBase>()
    private val subsystemSink = SubsystemSink()

    private inner class SubsystemSink : StateLog {
        var prefix: String = ""
        var timestampUs: Long = 0L

        override fun put(channel: String, value: Double) {
            writer.appendDouble(entry(channel, "double"), value, timestampUs)
        }

        override fun put(channel: String, value: Long) {
            writer.appendInt64(entry(channel, "int64"), value, timestampUs)
        }

        override fun put(channel: String, value: Boolean) {
            writer.appendBoolean(entry(channel, "boolean"), value, timestampUs)
        }

        override fun put(channel: String, value: String) {
            val name = prefix + channel
            if (lastStrings[name] == value) return
            lastStrings[name] = value
            writer.appendString(entry(channel, "string"), value, timestampUs)
        }

        override fun put(channel: String, value: DoubleArray) {
            writer.appendDoubleArray(entry(channel, "double[]"), value, timestampUs)
        }

        private fun entry(channel: String, type: String): Int {
            val name = prefix + channel
            return channelIds.getOrPut(name) { writer.startEntry(name, type) }
        }
    }

    fun record(robot: Robot) {
        if (!enabled) return
        guard {
            sampledThisLoop = false
            writeCommandHistory()
            val now = clock.nanos()
            val ts = timestampUs(now)
            accumulateTiming(robot)
            maybeFlush(now)
            if (!continuousSampleDue(now)) return@guard

            sampledThisLoop = true
            sampleTimestampUs = ts
            if (!driveResolved) {
                driveResolved = true
                for (subsystem in robot.subsystems()) {
                    if (subsystem is DriveTelemetrySource) {
                        driveSource = subsystem
                        break
                    }
                }
            }
            val drive = driveSource
            if (drive != null) {
                val p = drive.pose
                poseValues[0] = p.x()
                poseValues[1] = p.y()
                poseValues[2] = p.heading()
                writer.appendDoubleArray(pose, poseValues, ts)
                WpiStruct.encodePose2d(
                    fieldPoseBytes,
                    p.x(),
                    p.y(),
                    p.heading(),
                    RobotConfig.Field.FIELD_VIEW_QUARTER_TURNS,
                )
                writer.appendRaw(fieldPose, fieldPoseBytes, ts)
                val v = drive.velocity
                velocityValues[0] = v.vx
                velocityValues[1] = v.vy
                velocityValues[2] = if (v.omega.isFinite()) v.omega else 0.0
                writer.appendDoubleArray(velocity, velocityValues, ts)
                writer.appendString(driveMode, drive.driveModeName, ts)
                if (drive.isPathing) {
                    // The follower's error terms answer "was the path bad or
                    // did the PID oscillate?" — NaN means the source couldn't
                    // read them; the channel just goes quiet.
                    val translational = drive.followTranslationalErrorInches
                    if (translational.isFinite()) {
                        writer.appendDouble(followTranslationalError, translational, ts)
                    }
                    val headingErr = drive.followHeadingErrorRad
                    if (headingErr.isFinite()) {
                        writer.appendDouble(followHeadingError, headingErr, ts)
                    }
                }
            }

            writeGamepad(gamepad1(), gamepad1Axes, gamepad1Buttons, ts)
            writeGamepad(gamepad2(), gamepad2Axes, gamepad2Buttons, ts)
            val p = robot.profile
            writer.appendInt64(loopTotal, p.totalNanos, ts)
            for (phase in LoopPhase.entries) {
                // RECORD is written by recordRecorderNanos after this call —
                // the recorder can't time its own final write.
                if (phase == LoopPhase.RECORD) continue
                writer.appendInt64(loopPhaseEntries[phase.ordinal], p[phase], ts)
            }
            writer.appendInt64(loopWindowMaxTotal, windowMaxTotalNanos, ts)
            for (phase in LoopPhase.entries) {
                writer.appendInt64(
                    loopWindowMaxPhaseEntries[phase.ordinal],
                    windowMaxPhaseNanos[phase.ordinal],
                    ts,
                )
            }
            resetTimingWindow()
            batteryVoltage()?.takeIf { it.isFinite() }?.let {
                writer.appendDouble(battery, it, ts)
            }
            for (reading in robot.hubPower.readings) {
                if (!reading.unlogged) continue
                reading.unlogged = false
                val entries = hubEntries.getOrPut(reading.label) {
                    intArrayOf(
                        writer.startEntry("hubs/${reading.label}/currentAmps", "double"),
                        writer.startEntry("hubs/${reading.label}/volts", "double"),
                    )
                }
                writer.appendDouble(entries[0], reading.amps, ts)
                writer.appendDouble(entries[1], reading.volts, ts)
            }

            subsystemSink.timestampUs = ts
            writer.appendInt64(loopHubPower, robot.hubPowerNanos, ts)
            for (subsystem in robot.subsystems()) {
                subsystemSink.prefix = subsystem.name + "/"
                subsystemSink.put("loop/periodicNanos", subsystem.periodicNanos)
                subsystemSink.put("loop/writeHardwareNanos", subsystem.writeHardwareNanos)
                if (subsystem in disabledSubsystemLogs) continue
                try {
                    subsystem.logState(subsystemSink)
                } catch (t: Throwable) {
                    if (isIoFailure(t)) throw t
                    disabledSubsystemLogs += subsystem
                    val message =
                        "SUBSYSTEM LOGGING DISABLED: ${subsystem.name}: " +
                            "${t.javaClass.simpleName}: ${t.message}"
                    writer.appendString(events, message, ts)
                    RobotLog.ee("FlightRecorder", t, message)
                }
            }
        }
    }

    fun recordRecorderNanos(recordNanos: Long) {
        if (!enabled) return
        guard {
            val index = LoopPhase.RECORD.ordinal
            windowMaxPhaseNanos[index] = max(windowMaxPhaseNanos[index], recordNanos)
            if (sampledThisLoop) {
                writer.appendInt64(loopPhaseEntries[index], recordNanos, sampleTimestampUs)
            }
            sampledThisLoop = false
        }
    }

    fun event(message: String) {
        if (!enabled) return
        guard {
            val ts = maxOf(timestampUs(), lastEventUs + 1)
            lastEventUs = ts
            writer.appendString(events, message, ts)
        }
    }

    override fun close() {
        if (!enabled) return
        guard {
            writeCommandHistory()
            writer.flush()
            writer.close()
        }
        enabled = false
    }

    /**
     * Writes queued command records with their own timestamps. Like `events`,
     * each channel's timestamps strictly increase (AdvantageScope keeps one
     * string per timestamp), so a record in the same microsecond moves 1 µs later.
     */
    private fun writeCommandHistory() {
        while (true) {
            val record = CommandHistory.poll() ?: break
            val ts = maxOf(timestampUs(record.nanos), lastCommandEventUs + 1, 0L)
            lastCommandEventUs = ts
            writer.appendString(commandEvents, record.text, ts)
            if (record.active != lastActiveCommands) {
                lastActiveCommands = record.active
                writer.appendString(activeCommands, record.active, ts)
            }
        }
        val lost = CommandHistory.lost
        if (lost != writtenLostCommandRecords) {
            val ts = maxOf(timestampUs(), lastCommandEventUs + 1)
            lastCommandEventUs = ts
            writer.appendString(commandEvents, "HISTORY INCOMPLETE: $lost command records lost", ts)
            writer.appendInt64(lostCommandRecords, lost, ts)
            writtenLostCommandRecords = lost
        }
    }

    private fun writeGamepad(pad: GamepadEx?, axesEntry: Int, buttonsEntry: Int, timestampUs: Long) {
        if (pad == null) return
        axesValues[0] = pad.leftStickX
        axesValues[1] = pad.leftStickY
        axesValues[2] = pad.rightStickX
        axesValues[3] = pad.rightStickY
        axesValues[4] = pad.l2
        axesValues[5] = pad.r2
        writer.appendDoubleArray(axesEntry, axesValues, timestampUs)
        writer.appendInt64(buttonsEntry, buttonMask(pad), timestampUs)
    }

    /** One bit per [GamepadEx.Button], in enum order (Cross = bit 0). */
    private fun buttonMask(pad: GamepadEx): Long {
        var mask = 0L
        for (b in GamepadEx.Button.entries) {
            if (pad.held(b)) mask = mask or (1L shl b.ordinal)
        }
        return mask
    }

    private fun accumulateTiming(robot: Robot) {
        val profile = robot.profile
        windowMaxTotalNanos = max(windowMaxTotalNanos, profile.totalNanos)
        for (phase in LoopPhase.entries) {
            val index = phase.ordinal
            windowMaxPhaseNanos[index] = max(windowMaxPhaseNanos[index], profile[phase])
        }
    }

    private fun resetTimingWindow() {
        windowMaxTotalNanos = 0L
        windowMaxPhaseNanos.fill(0L)
    }

    private fun continuousSampleDue(nowNs: Long): Boolean {
        if (nextSampleNs == Long.MIN_VALUE) {
            nextSampleNs = nowNs + SAMPLE_INTERVAL_NS
            return true
        }
        if (nowNs < nextSampleNs) return false
        val intervalsElapsed = (nowNs - nextSampleNs) / SAMPLE_INTERVAL_NS + 1L
        nextSampleNs += intervalsElapsed * SAMPLE_INTERVAL_NS
        return true
    }

    private fun maybeFlush(nowNs: Long) {
        // Periodic flush so a brownout or battery pull — exactly the runs
        // worth diagnosing — doesn't lose the buffered tail of the log.
        if (nowNs - lastFlushNs < FLUSH_INTERVAL_NS) return
        writer.flush()
        lastFlushNs = nowNs
    }

    private fun timestampUs(nowNs: Long = clock.nanos()): Long = (nowNs - startNs) / 1_000L

    private inline fun guard(block: () -> Unit) {
        try {
            block()
        } catch (e: IOException) {
            disable(e)
        } catch (e: RuntimeException) {
            if (isIoFailure(e)) disable(e) else throw e
        }
    }

    private fun isIoFailure(t: Throwable): Boolean =
        t is IOException || t.cause is IOException

    private fun disable(t: Throwable) {
        enabled = false
        RobotLog.ee("FlightRecorder", t, "Flight recorder disabled")
        try {
            writer.close()
        } catch (_: Throwable) {
        }
    }

    companion object {
        private const val MAX_LOG_FILES = 30
        private const val FLUSH_INTERVAL_NS = 1_000_000_000L
        private const val SAMPLE_INTERVAL_NS = 10_000_000L

        fun open(
            opModeClassName: String,
            gamepad1: () -> GamepadEx?,
            gamepad2: () -> GamepadEx?,
            batteryVoltage: () -> Double?,
            clock: Clock = Clock.SYSTEM,
            directory: File = File("/sdcard/FIRST/logs"),
        ): FlightRecorder? = try {
            directory.mkdirs()
            prune(directory)
            val stamp = SimpleDateFormat("yyyyMMdd-HHmmss-SSS", Locale.US).format(Date())
            val file = File.createTempFile("$opModeClassName-$stamp-", ".wpilog", directory)
            FlightRecorder(
                WpiLogWriter(BufferedOutputStream(FileOutputStream(file)), "ftc-biobuzz"),
                gamepad1,
                gamepad2,
                batteryVoltage,
                clock,
            ).also { it.event("init $opModeClassName") }
        } catch (t: Throwable) {
            RobotLog.ee("FlightRecorder", t, "Failed to open flight recorder")
            null
        }

        private fun prune(directory: File) {
            val logs = directory.listFiles { file -> file.extension == "wpilog" }
                ?.sortedBy { it.lastModified() }
                ?: return
            val excess = logs.size - MAX_LOG_FILES + 1
            if (excess <= 0) return
            logs.take(excess).forEach { it.delete() }
        }
    }
}

/**
 * Per-tick state sink a subsystem writes its log channels into — see
 * [org.firstinspires.ftc.teamcode.core.SubsystemBase.logState].
 *
 * Channel names are relative; the flight recorder prefixes them with
 * `<subsystem name>/` and lazily creates one WPILOG entry per unique name.
 * Keep a channel's type stable across ticks (the first put fixes it).
 * Implementations must be cheap — this runs on the hot loop every tick.
 */
interface StateLog {
    fun put(channel: String, value: Double)
    fun put(channel: String, value: Long)
    fun put(channel: String, value: Boolean)

    /** Strings are de-duplicated: only written when the value changes. */
    fun put(channel: String, value: String)

    /**
     * A `double[]` sample; the length may change from tick to tick. Written
     * immediately, so a cached array can be passed again unchanged.
     */
    fun put(channel: String, value: DoubleArray)
}
