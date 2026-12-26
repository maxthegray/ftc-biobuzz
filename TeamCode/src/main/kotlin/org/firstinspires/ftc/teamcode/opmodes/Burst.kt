package org.firstinspires.ftc.teamcode.opmodes

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.infinite
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import java.util.Locale
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.subsystems.IntakeConfig
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferConfig
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.offSpeed
import org.firstinspires.ftc.teamcode.subsystems.shotHood

/**
 * One mag dump, the same from teleop's Cross and from auto: spins the
 * flywheel for [distance] (re-read every loop) with the aperture open from the
 * start, feeds (feeder and intake) for
 * [BurstConfig.feedMs] once [waitingOn] is empty, then keeps spinning
 * [BurstConfig.tailMs], shutting the aperture inside that time so it is
 * shut before R2 can run the feeder again. Never ready within
 * [BurstConfig.spinUpTimeoutMs] (or the command's `timeoutMs`) and it ends unfed. Logs
 * `BURST <n> distance rpm target hood aimError source` at feed start, with how
 * long it waited and for what, then `BURST <n> done` with how far the aim and
 * speed drifted while it fed (`cut off` if something stopped the feed); or
 * `BURST <n> not fed: never ready to fire`, or `BURST <n> cancelled` when
 * another command took over first. An [override] burst feeds as
 * soon as the flywheel is at speed, aimed or not, moving or not (`override`
 * after its source). A [command] whose `forceAtTimeout` says so (auto)
 * doesn't end unfed there: at the timeout it feeds anyway (`forced` after its
 * source). None of them feeds while the turret is over
 * [TurretConfig.maxShotOffDeg] off its aim (swinging around): a burst waits
 * for it, a forced one up to [SWING_MS] more before it ends unfed, and one already feeding pauses
 * (the transfer shuts the aperture). With `closeAfterFeed` the aperture closes when the feed ends, so a
 * ball not yet through stays in. Once feeding, it keeps feeding past
 * `feedMs` while `held` (teleop's shot buttons, on either gamepad), and the tail starts on release.
 *
 * The driver's [feederByHand] and [intakeByHand] powers (0 for none) work
 * during a burst too, except forwards while it waits to feed with the aperture
 * open: a ball would go up at low speed or off the goal.
 */
class Burst(
    private val robot: Robot,
    private val shooter: ShooterSubsystem,
    private val transfer: TransferSubsystem,
    private val intake: IntakeSubsystem,
    private val turret: TurretSubsystem,
    private val distance: () -> Double,
    private val waitingOn: () -> List<String>,
    private val feederByHand: () -> Double = { 0.0 },
    private val intakeByHand: () -> Double = { 0.0 },
    private val source: () -> String = { "camera" },
) {
    /** Bursts started this run. */
    var count = 0
        private set

    /** The latest burst's feed-start line (`<n> distance=… source=…`), null until it feeds. */
    var fed: String? = null
        private set

    /** The latest burst is an override, from its start or since a later [press]. */
    var overriding = false
        private set

    private var startNs = 0L
    private var pressedNs = 0L
    private var presses = 1
    private var overrodeNs: Long? = null
    private var feedNs: Long? = null
    private var forcing: () -> Boolean = { false }
    private var forced = false
    private var normalWouldFeed = false
    private var fedAtSpeed = false
    private var feedForMs = 0.0
    private var tailMs = 0.0
    private var spinUpMs: Double? = null
    private var holding: () -> Boolean = { false }
    private var lastFeedingNs = 0L
    private var feedingNow = false
    private var pressed: Command? = null
    private val waitedNs = LinkedHashMap<String, Long>()
    private var talliedNs = 0L
    private var worstAimDeg = 0.0
    private var lowestRpm = Double.POSITIVE_INFINITY

    /** A new burst command; each can run once at a time. [feedMs] is how long it feeds, [tailMs] how long it lasts after that. */
    fun command(
        override: Boolean = false,
        feedMs: Double = BurstConfig.feedMs,
        tailMs: Double = BurstConfig.tailMs,
        closeAfterFeed: Boolean = false,
        forceAtTimeout: () -> Boolean = { false },
        timeoutMs: Double? = null,
        held: () -> Boolean = { false },
    ): Command = logged(
        if (override) "Burst override" else "Burst",
        sequential(
            instant {
                overriding = override
                forcing = forceAtTimeout
                forced = false
                normalWouldFeed = false
                fedAtSpeed = false
                feedForMs = feedMs
                this.tailMs = tailMs
                spinUpMs = timeoutMs
                holding = held
                count++
                startNs = robot.clock.nanos()
                pressedNs = startNs
                presses = 1
                overrodeNs = null
                feedNs = null
                feedingNow = false
                fed = null
                waitedNs.clear()
                talliedNs = startNs
                worstAimDeg = 0.0
                lowestRpm = Double.POSITIVE_INFINITY
            },
            race(
                waitUntil(::done),
                shooter.forDistance(distance),
                transfer.feed(
                    openNow = true,
                    ready = { feeding().also { report() } },
                    close = { endsInMs() <= TransferConfig.apertureTravelMs || (closeAfterFeed && feedEnded()) },
                    byHand = { byHand(feederByHand()) },
                ),
                intake.manual {
                    val hand = byHand(intakeByHand())
                    if (hand != 0.0) hand else if (feeding() && turret.nearAim) IntakeConfig.collectPower else 0.0
                },
                infinite {}.setEnd { recordEnd() },
            ),
            instant {
                if (feedNs == null) {
                    val why = if (turret.nearAim) "never ready to fire" else String.format(Locale.US, "turret %.0f° off its aim", turret.offAimDeg)
                    robot.recordEvent("BURST $count not fed: $why, ${waited()}")
                }
            },
        ),
    )

    /**
     * A driver's shoot button: starts [shot], or joins the one still waiting to
     * feed: its time limit starts over, and an [override] press makes it an
     * override. Ignored while the last one pressed is feeding (starting over
     * would stop the feeder), and a normal press while an override waits.
     */
    fun press(shot: Command, override: Boolean = false) {
        if (pressed?.let { Scheduler.isScheduled(it) } == true) {
            if (feedingNow) return
            if (feedNs == null && !done()) {
                if (override || !overriding) join(override)
                return
            }
        }
        pressed = shot
        Scheduler.schedule(shot)
    }

    private fun join(override: Boolean) {
        pressedNs = robot.clock.nanos()
        presses++
        if (override && !overriding) {
            overriding = true
            overrodeNs = pressedNs
        }
    }

    private fun byHand(power: Double) = if (power > 0.0 && feedNs == null && transfer.apertureOpen) 0.0 else power

    private fun msSince(ns: Long) = (robot.clock.nanos() - ns) / 1e6

    private fun spinUpLimitMs() = spinUpMs ?: BurstConfig.spinUpTimeoutMs

    private fun timedOut() = msSince(pressedNs) >= spinUpLimitMs()

    private fun done(): Boolean = endsInMs() <= 0.0

    /** How long until this burst ends if nothing changes: its tail, or the wait for ready. */
    private fun endsInMs(): Double = when {
        feedNs == null -> spinUpLimitMs() + (if (forcing()) SWING_MS else 0.0) - msSince(pressedNs)
        feeding() -> Double.POSITIVE_INFINITY
        else -> tailMs - msSince(lastFeedingNs)
    }

    /** What keeps this burst from feeding: an override waits only for the flywheel, and none feeds with the turret far off. */
    private fun blockers(): Set<String> = if (!overriding) normalBlockers() else buildSet {
        if (!shooter.atSpeed) add(shooter.offSpeed)
        if (!turret.nearAim) add("turret")
    }

    private fun normalBlockers(): Set<String> = buildSet {
        addAll(waitingOn())
        if (!turret.nearAim) add("turret")
    }

    /**
     * For the log: what holds this shot (once it has fed, only a turret swing pausing it), and what a
     * kingshot or forced shot skips. Once a normal shot would have fed it skips nothing more, as that
     * one wouldn't have stopped for the dips either. Nor does it count this shot's own balls slowing
     * the flywheel, once that was at speed.
     */
    private fun report() {
        if (feedNs != null && (overriding || shooter.atSpeed)) fedAtSpeed = true
        val normal = if (fedAtSpeed) normalBlockers() - shooter.offSpeed else normalBlockers()
        if (normal.isEmpty()) normalWouldFeed = true
        val waiting = when {
            feedNs == null -> blockers()
            feedingNow && !turret.nearAim -> setOf("turret")
            else -> emptySet()
        }
        transfer.report(
            shot = if (overriding) "kingshot" else if (forced) "forced" else "normal",
            waitingOn = waiting.joinToString(),
            skipping = if ((overriding || forced) && !normalWouldFeed) normal.joinToString() else "",
        )
    }

    /** Charges the time since the last call to each of [waiting]: two at once both count it. */
    private fun tally(waiting: Set<String>) {
        val now = robot.clock.nanos()
        waiting.forEach { waitedNs[it] = (waitedNs[it] ?: 0L) + now - talliedNs }
        talliedNs = now
    }

    private fun waited() = String.format(Locale.US, "waited=%.1fs%s", (robot.clock.nanos() - startNs) / 1e9, reasons())

    /** What [waitedNs] says it waited for, longest first (under 0.05 s is left out), then any repeat presses. */
    private fun reasons(): String = waitedNs.entries.filter { it.value >= 50_000_000L }.sortedByDescending { it.value }
        .joinToString { String.format(Locale.US, "%s %.1fs", it.key, it.value / 1e9) }
        .let { if (it.isEmpty()) "" else " ($it)" }
        .plus(if (presses > 1) " presses=$presses" else "")
        .plus(overrodeNs?.let { String.format(Locale.US, ", kingshot after %.1fs", (it - startNs) / 1e9) } ?: "")

    /** The burst is over or something replaced it; one that timed out unfed is logged as it ends. */
    private fun recordEnd() {
        val fedNs = feedNs
        if (fedNs != null) {
            val how = if (feedingNow) "cut off" else "done"
            robot.recordEvent(
                String.format(
                    Locale.US, "BURST %d %s: fed %.1fs, aim off up to %.1f°, rpm down to %.0f",
                    count, how, (lastFeedingNs - fedNs) / 1e9, worstAimDeg, lowestRpm,
                ),
            )
        } else if (!done()) {
            robot.recordEvent(String.format(Locale.US, "BURST %d cancelled after %.1fs%s", count, msSince(startNs) / 1000.0, reasons()))
        }
    }

    private fun feedEnded(): Boolean = feedNs?.let { !feeding() } ?: false

    private fun feeding(): Boolean {
        val waiting = if (feedNs == null) blockers() else emptySet()
        tally(waiting)
        if (feedNs == null && (waiting.isEmpty() || (turret.nearAim && timedOut() && forcing()))) {
            forced = waiting.isNotEmpty()
            feedNs = robot.clock.nanos()
            val d = distance()
            fed = String.format(
                Locale.US,
                "%d distance=%.1f rpm=%.0f target=%.0f hood=%.3f aimError=%.2f source=%s%s",
                count, d, shooter.rpm, shooter.targetRpm, shotHood(d), turret.aimErrorDeg, source(),
                if (overriding) " override" else if (forced) " forced" else "",
            )
            robot.recordEvent("BURST $fed ${waited()}")
        }
        val on = feedNs?.let { msSince(it) < feedForMs || holding() } ?: false
        if (on) {
            lastFeedingNs = robot.clock.nanos()
            if (turret.aimErrorDeg.isFinite()) worstAimDeg = maxOf(worstAimDeg, abs(turret.aimErrorDeg))
            lowestRpm = minOf(lowestRpm, shooter.rpm)
        }
        feedingNow = on
        return on
    }

    private companion object {
        /** A whole swing around takes about 1.9 s. */
        const val SWING_MS = 2000.0
    }
}

/** Every burst's timing (teleop, autos and Shot Tuning), live-editable in Panels. */
@Configurable
object BurstConfig {
    /** How long the feeder and intake run once the shot is ready. */
    @JvmField var feedMs = 1200.0

    /** Keep spinning and watching this long after the feed stops. */
    @JvmField var tailMs = 400.0

    /** Give up on a shot that isn't ready this long after it starts. */
    @JvmField var spinUpTimeoutMs = 4000.0
}
