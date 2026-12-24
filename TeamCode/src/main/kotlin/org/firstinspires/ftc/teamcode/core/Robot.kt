package org.firstinspires.ftc.teamcode.core

import com.pedropathing.ivy.Scheduler
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.RobotLog
import java.io.PrintWriter
import java.io.StringWriter
import kotlin.math.max
import org.firstinspires.ftc.teamcode.core.logging.CommandHistory
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.core.logging.FlightRecorder
import org.firstinspires.ftc.teamcode.core.logging.LoggedCommand

/**
 * The hardware, subsystems and loop of one op-mode run.
 *
 *  - Owns the list of [SubsystemBase]s and their lifecycle
 *  - Puts every Lynx module in MANUAL bulk caching, and clears and bulk-reads each once per tick
 *  - Samples each hub's input current and voltage ([hubPower])
 *  - Runs Ivy's static [Scheduler] at a fixed point in the loop, and resets it
 *    on construction and stop so no command outlives its op-mode
 *  - Owns the optional [FlightRecorder]
 *
 * [OpModeBase] drives this; you rarely construct Robot yourself.
 */
class Robot(
    val hardwareMap: HardwareMap,
    val clock: Clock = Clock.SYSTEM,
) {

    private val subsystems = mutableListOf<SubsystemBase>()
    private var hubs: List<LynxModule> = emptyList()

    /** Hub input current and voltage, read in the periodic phase; empty until [init]. */
    var hubPower = HubPower(emptyList(), clock)
        internal set

    /** Every hub's bulk read, done and timed in the periodic phase; empty until [init]. */
    var bulkReads: List<BulkRead> = emptyList()
        internal set

    var alliance: Alliance = Alliance.RED

    init {
        // Ivy's scheduler is a static singleton that survives op-modes, tests
        // and Sloth reloads. Nothing from a previous run may execute here.
        Scheduler.reset()
        CommandHistory.reset(clock)
        Events.reset()
        LoggedCommand.onFault = ::containCommandFault
    }

    /** Commands that threw an exception this op-mode. */
    var commandFaultCount: Int = 0
        private set

    var lastCommandFault: Throwable? = null
        private set

    /** Exceptions from a subsystem's periodic() or writeHardware() this op-mode. */
    var subsystemFaultCount: Int = 0
        private set

    var lastSubsystemFault: Throwable? = null
        private set

    var telemetryFaultCount: Int = 0
        private set

    var recorderFaultCount: Int = 0
        private set

    /** Log every loop instead of at most 100 times a second. */
    var logEveryLoop = false

    /** Monotonic tick counter. */
    var loopCount: Long = 0
        private set

    /** Wall-clock duration of the most recent loop in nanoseconds. */
    var lastLoopNanos: Long = 0
        private set

    /** How long the last loop's hub current/voltage sample took (part of the periodic phase). */
    var hubPowerNanos: Long = 0
        private set

    /** Per-phase breakdown of the most recent loop. */
    val profile = LoopProfile()

    private var lastTickEndNs: Long = 0
    private var flightRecorder: FlightRecorder? = null
    private var initialized = false
    private var stopped = false
    private var lastOverrunEventNs = Long.MIN_VALUE
    private var lastFaultEventNs = Long.MIN_VALUE
    private var lastFaultMessage: String? = null

    /**
     * Register a subsystem. Must happen before [init] (in the op-mode's
     * `configure()`); a later registration would never get its `init`.
     */
    fun <T : SubsystemBase> register(subsystem: T): T {
        check(!initialized) {
            "Cannot register ${subsystem.name} after Robot.init() — register subsystems in configure()."
        }
        subsystems += subsystem
        return subsystem
    }

    fun subsystems(): List<SubsystemBase> = subsystems

    fun enableFlightRecorder(
        opModeClassName: String,
        driver: () -> GamepadEx?,
        operator: () -> GamepadEx?,
        directory: java.io.File = java.io.File("/sdcard/FIRST/logs"),
    ) {
        flightRecorder = FlightRecorder.open(
            opModeClassName,
            driver,
            operator,
            clock = clock,
            directory = directory,
        )
        Events.sink = flightRecorder?.let { recorder -> recorder::event }
        if (flightRecorder != null) CommandHistory.startRecording()
    }

    /** Write a timestamped message to the WPILOG `events` channel. */
    fun recordEvent(message: String) {
        Events.record(message)
    }

    fun closeFlightRecorder() {
        try {
            flightRecorder?.close()
        } finally {
            Events.reset()
            flightRecorder = null
            CommandHistory.stopRecording()
        }
    }

    /** Initialise every registered subsystem. Exceptions propagate so init fails loudly. */
    fun init() {
        initialized = true
        hubs = hardwareMap.getAll(LynxModule::class.java)
        for (hub in hubs) hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        hubPower = HubPower.of(hubs, clock)
        bulkReads = hubs.map { hub -> BulkRead(hub.label) { hub.bulkData } }
        for (s in subsystems) s.init(hardwareMap)
    }

    /** The op-mode started: reset the loop timer so the first tick isn't skewed by init time. */
    fun start() {
        lastTickEndNs = clock.nanos()
        loopCount = 0
    }

    /**
     * One main-loop tick. The order is fixed:
     *  1. Clear Lynx bulk caches so all reads this tick return fresh data
     *  2. [hubPower] sample, [bulkReads], then [SubsystemBase.periodic] — reads and state updates
     *  3. [input] — gamepad edges and trigger bindings
     *  4. [control] — the op-mode's `onLoop()`
     *  5. Default commands, then [Scheduler.execute] — commands decide targets
     *  6. [SubsystemBase.writeHardware] — targets reach the hardware
     *  7. [telemetry] — observe-only; a failure is counted, never fatal
     *  8. Flight recorder sample
     *
     * Only an [Error] or an `onLoop()` exception ends the op-mode, so an auto keeps going:
     *  - An [Exception] from a `logged()` command ends only that command, and
     *    its subsystems get [SubsystemBase.onCommandFault] (see [LoggedCommand]).
     *  - An [Exception] escaping phase 3 or 5 any other way (a binding, an
     *    unlogged command) aborts every command: the scheduler is cleared and
     *    every subsystem gets [SubsystemBase.onCommandFault]. Defaults resume
     *    next tick.
     *  - An [Exception] from one subsystem's periodic() or writeHardware() is
     *    recorded and the other subsystems still run. After a failed write it
     *    gets [SubsystemBase.onWriteFault]: the drive zeroes its motors for
     *    that tick and keeps following its path.
     * Exceptions from 4 (`onLoop()`), and any [Error] (including Kotlin's
     * `TODO()`, which throws [NotImplementedError]), propagate out of this
     * call: the op-mode must then call [stopAfterCrash] and end.
     */
    fun loop(
        input: () -> Unit = {},
        control: () -> Unit = {},
        telemetry: () -> Unit = {},
    ): Long {
        check(!stopped) { "Cannot loop a stopped Robot" }
        var phaseStart = clock.nanos()

        clearBulkCaches()
        phaseStart = mark(phaseStart, LoopPhase.CLEAR_CACHES)

        hubPower.sample()
        hubPowerNanos = clock.nanos() - phaseStart
        for (bulkRead in bulkReads) bulkRead.run(clock)
        for (s in subsystems) {
            val start = clock.nanos()
            containSubsystem(s, "periodic") { s.periodic() }
            s.periodicNanos = clock.nanos() - start
        }
        phaseStart = mark(phaseStart, LoopPhase.PERIODIC)

        commandPhase(input)
        phaseStart = mark(phaseStart, LoopPhase.INPUT)

        control()
        phaseStart = mark(phaseStart, LoopPhase.CONTROL)

        commandPhase {
            for (s in subsystems) {
                val default = s.defaultCommand ?: continue
                if (!Scheduler.isScheduled(default)) Scheduler.schedule(default)
            }
            Scheduler.execute()
        }
        phaseStart = mark(phaseStart, LoopPhase.SCHEDULER)

        for (s in subsystems) {
            val start = clock.nanos()
            containSubsystem(s, "writeHardware") { s.writeHardware() }
            s.writeHardwareNanos = clock.nanos() - start
        }
        phaseStart = mark(phaseStart, LoopPhase.WRITE_HARDWARE)

        try {
            telemetry()
        } catch (t: Throwable) {
            recordTelemetryFault(t)
        }
        profile[LoopPhase.TELEMETRY] = clock.nanos() - phaseStart

        val recorder = flightRecorder
        if (recorder == null) {
            profile[LoopPhase.RECORD] = 0
        } else {
            // The recorder can't time its own final write, so the first
            // reading is logged and the second completes the profile.
            val recordStart = clock.nanos()
            try {
                recorder.record(this)
                recorder.recordRecorderNanos(clock.nanos() - recordStart)
            } catch (t: Throwable) {
                recordRecorderFault(t)
            }
            profile[LoopPhase.RECORD] = clock.nanos() - recordStart
        }
        val now = clock.nanos()

        lastLoopNanos = now - lastTickEndNs
        profile.totalNanos = lastLoopNanos
        lastTickEndNs = now
        loopCount++

        if (lastLoopNanos > LOOP_OVERRUN_NANOS && throttle(lastOverrunEventNs, now)) {
            lastOverrunEventNs = now
            recordEvent("LOOP OVERRUN: ${lastLoopNanos / 1_000_000} ms")
        }
        return lastLoopNanos
    }

    /**
     * One init-phase tick: fresh bulk read and subsystem reads. No commands
     * run and nothing is written, so the robot cannot move before start.
     */
    fun initTick() {
        clearBulkCaches()
        hubPower.sample()
        for (s in subsystems) s.initPeriodic()
    }

    private fun clearBulkCaches() {
        for (hub in hubs) hub.clearBulkCache()
    }

    private fun mark(start: Long, phase: LoopPhase): Long {
        val now = clock.nanos()
        profile[phase] = now - start
        return now
    }

    private inline fun commandPhase(block: () -> Unit) {
        try {
            block()
        } catch (e: Exception) {
            abortCommands(e)
        }
    }

    /** A logged command threw: it ends by itself; make the subsystems it drives safe. */
    private fun containCommandFault(command: LoggedCommand, e: Exception) {
        for (requirement in command.requirements()) {
            if (requirement is SubsystemBase) safe(requirement)
        }
        commandFaultCount++
        lastCommandFault = e
        recordFault(e, "COMMAND FAULT: ${command.name}: ${e.javaClass.simpleName}: ${e.message} (command ended)")
    }

    /**
     * An exception got past every logged() wrapper. Ivy's state is not
     * trustworthy after a throw mid-execute: clear everything, stop every
     * mechanism, and record why. No command end handler runs.
     */
    private fun abortCommands(e: Exception) {
        try { Scheduler.reset() } catch (_: Throwable) { /* keep safing */ }
        for (s in subsystems) safe(s)
        // Bookkeeping only: the traced executions Ivy dropped without end handlers.
        CommandHistory.abortAll("command fault")
        commandFaultCount++
        lastCommandFault = e
        recordFault(e, "COMMAND FAULT: ${e.javaClass.simpleName}: ${e.message} (commands cleared, subsystems halted)")
    }

    private inline fun containSubsystem(s: SubsystemBase, phase: String, block: () -> Unit) {
        try {
            block()
        } catch (e: Exception) {
            if (phase == "writeHardware") try { s.onWriteFault() } catch (_: Throwable) { /* still record it */ }
            subsystemFaultCount++
            lastSubsystemFault = e
            recordFault(e, "SUBSYSTEM FAULT: ${s.name}.$phase: ${e.javaClass.simpleName}: ${e.message}")
        }
    }

    private fun safe(s: SubsystemBase) {
        try { s.onCommandFault() } catch (_: Throwable) { /* safe the rest anyway */ }
    }

    /** A repeating fault (one per tick) is logged once a second. */
    private fun recordFault(e: Throwable, message: String) {
        val now = clock.nanos()
        if (message != lastFaultMessage || throttle(lastFaultEventNs, now)) {
            lastFaultMessage = message
            lastFaultEventNs = now
            RobotLog.ee("Robot", e, message)
            recordEvent(message)
        }
    }

    private fun recordTelemetryFault(t: Throwable) {
        telemetryFaultCount++
        recordFault(t, "TELEMETRY FAULT: ${t.javaClass.simpleName}: ${t.message}")
    }

    private fun recordRecorderFault(t: Throwable) {
        recorderFaultCount++
        RobotLog.ee("Robot", t, "Flight recorder fault contained")
        try {
            flightRecorder?.close()
        } catch (_: Throwable) {
            // The recorder has already faulted; shutdown is best-effort.
        }
        Events.reset()
        flightRecorder = null
        CommandHistory.stopRecording()
    }

    private fun throttle(lastNs: Long, now: Long): Boolean =
        lastNs == Long.MIN_VALUE || now - lastNs > EVENT_THROTTLE_NANOS

    /**
     * Stop every subsystem before callbacks or storage can block, then clear
     * Ivy without running end handlers (hardware is already stopped and must
     * stay that way) and close the recorder. Nothing carries over to the next
     * op-mode: the next init resets localization. Runs once.
     * [afterHardwareStopped] can report a crash while motors are already off.
     */
    fun stop(afterHardwareStopped: () -> Unit = {}) {
        if (stopped) return
        stopped = true
        for (s in subsystems) {
            try { s.stop() } catch (_: Throwable) { /* try every subsystem */ }
        }
        try { afterHardwareStopped() } catch (_: Throwable) { /* preserve the original fault */ }
        try { Scheduler.reset() } catch (_: Throwable) { /* best-effort */ }
        CommandHistory.abortAll("op-mode stop")
        try { recordEvent("stop") } catch (_: Throwable) { /* best-effort */ }
        try { closeFlightRecorder() } catch (_: Throwable) { /* best-effort */ }
    }

    /**
     * Something escaped [loop] or init: stop the hardware, then record
     * `LOOP CRASHED` with the stack trace before the log closes. [report]
     * receives the one-line message. The caller rethrows [crash].
     */
    fun stopAfterCrash(crash: Throwable, report: (String) -> Unit = {}) = stop {
        val message = "LOOP CRASHED: ${crash.javaClass.simpleName}: ${crash.message}"
        try {
            val trace = StringWriter().also { crash.printStackTrace(PrintWriter(it)) }.toString()
            recordEvent("$message\n$trace")
        } catch (_: Throwable) {
            // Still report the message.
        }
        report(message)
    }

    /** Loop frequency in Hz over the most recent tick. */
    val loopHz: Double
        get() = if (lastLoopNanos > 0) 1e9 / lastLoopNanos else 0.0

    private companion object {
        const val LOOP_OVERRUN_NANOS = 100_000_000L
        const val EVENT_THROTTLE_NANOS = 1_000_000_000L
    }
}

/**
 * One hub's bulk read, timed. Done before the subsystems read, so no
 * subsystem's time includes it; their motor and analog reads then come from
 * the hub's cache.
 */
class BulkRead(val label: String, private val read: () -> Unit) {

    /** How long the last loop's read took. */
    var nanos: Long = 0
        private set

    internal fun run(clock: Clock) {
        val start = clock.nanos()
        try {
            read()
        } catch (_: Exception) {
            // The first subsystem to need this hub reads it again and reports the fault.
        }
        nanos = clock.nanos() - start
    }
}

/**
 * The named phases of [Robot.loop], in execution order. [label] is the
 * telemetry/WPILOG name stem (`loop/windowMax/<label>Nanos`, `<label> ms`).
 */
enum class LoopPhase(val label: String) {
    CLEAR_CACHES("clearCaches"),
    PERIODIC("periodic"),
    INPUT("input"),
    CONTROL("control"),
    SCHEDULER("scheduler"),
    WRITE_HARDWARE("writeHardware"),
    TELEMETRY("telemetry"),
    RECORD("record"),
}

/**
 * How long each [LoopPhase] of the latest tick took and the longest
 * loop since [resetMaxima], in nanoseconds. The flight recorder logs it;
 * `tools/logs/analyze_wpilog.py` reports which phase owns the loop time.
 */
class LoopProfile {

    private val latest = LongArray(LoopPhase.entries.size)

    /** The most recent tick's duration for [phase]. */
    operator fun get(phase: LoopPhase): Long = latest[phase.ordinal]

    internal operator fun set(phase: LoopPhase, nanos: Long) {
        latest[phase.ordinal] = nanos
    }

    /** Full loop wall-clock, matching [Robot.lastLoopNanos]. */
    var totalNanos: Long = 0
        internal set(value) {
            field = value
            maxTotalNanos = max(maxTotalNanos, value)
        }

    var maxTotalNanos: Long = 0
        private set

    fun resetMaxima() {
        maxTotalNanos = 0
    }
}

/**
 * Monotonic nanosecond time source. Everything that measures durations reads
 * time through this, so unit tests can substitute a controllable fake for
 * `System.nanoTime()`.
 */
fun interface Clock {
    fun nanos(): Long

    companion object {
        /** Production clock — delegates to [System.nanoTime]. */
        @JvmField
        val SYSTEM: Clock = Clock { System.nanoTime() }
    }
}
