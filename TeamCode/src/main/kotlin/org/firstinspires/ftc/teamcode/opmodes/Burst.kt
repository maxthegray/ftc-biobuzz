package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import java.util.Locale
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
import org.firstinspires.ftc.teamcode.subsystems.IntakeConfig
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferConfig
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.shotHood

/**
 * One mag dump, the same from teleop's Cross and from auto: spins the
 * flywheel for [distance] (re-read every loop) with the aperture open from the
 * start, feeds (feeder and intake) for
 * [ShotTuningConfig.feedMs] once [ready], then keeps spinning
 * [ShotTuningConfig.tailMs], shutting the aperture inside that time so it is
 * shut before R2 can run the feeder again. Never ready within
 * [ShotTuningConfig.spinUpTimeoutMs] (or the command's `timeoutMs`) and it ends unfed. Logs
 * `BURST <n> distance rpm target hood aimError source` at feed start, or
 * `BURST <n> not fed: never ready to fire`. An [override] burst feeds as
 * soon as the flywheel is at speed, aimed or not, moving or not (`override`
 * at the end of its line). A [command] with `forceAtTimeout` (auto)
 * doesn't end unfed there: at the timeout it feeds anyway (`forced` at the end of its
 * line). None of them feeds while the turret is over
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
    private val ready: () -> Boolean,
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

    private var startNs = 0L
    private var feedNs: Long? = null
    private var overriding = false
    private var forcing = false
    private var forced = false
    private var feedForMs = 0.0
    private var spinUpMs: Double? = null
    private var holding: () -> Boolean = { false }
    private var lastFeedingNs = 0L
    private var feedingNow = false
    private var pressed: Command? = null

    /** A new burst command; each can run once at a time. [feedMs] is how long it feeds. */
    fun command(
        override: Boolean = false,
        feedMs: Double = ShotTuningConfig.feedMs,
        closeAfterFeed: Boolean = false,
        forceAtTimeout: Boolean = false,
        timeoutMs: Double? = null,
        held: () -> Boolean = { false },
    ): Command = logged(
        if (override) "Burst override" else "Burst",
        sequential(
            instant {
                overriding = override
                forcing = forceAtTimeout
                forced = false
                feedForMs = feedMs
                spinUpMs = timeoutMs
                holding = held
                count++
                startNs = robot.clock.nanos()
                feedNs = null
                feedingNow = false
                fed = null
            },
            race(
                waitUntil(::done),
                shooter.forDistance(distance),
                transfer.feed(
                    openNow = true,
                    ready = ::feeding,
                    close = { endsInMs() <= TransferConfig.apertureTravelMs || (closeAfterFeed && feedEnded()) },
                    byHand = { byHand(feederByHand()) },
                ),
                intake.manual {
                    val hand = byHand(intakeByHand())
                    if (hand != 0.0) hand else if (feeding() && turret.nearAim) IntakeConfig.collectPower else 0.0
                },
            ),
            instant {
                if (feedNs == null) {
                    val why = if (turret.nearAim) "never ready to fire" else String.format(Locale.US, "turret %.0f° off its aim", turret.offAimDeg)
                    robot.recordEvent("BURST $count not fed: $why")
                }
            },
        ),
    )

    /**
     * A driver's shoot button: starts [shot]. Ignored while the last one
     * pressed is feeding (starting over would stop the feeder), and an
     * [override] still waiting to feed only gives way to another override.
     */
    fun press(shot: Command, override: Boolean = false) {
        val running = pressed?.let { Scheduler.isScheduled(it) } ?: false
        if (running && (feedingNow || (overriding && feedNs == null && !override))) return
        pressed = shot
        Scheduler.schedule(shot)
    }

    private fun byHand(power: Double) = if (power > 0.0 && feedNs == null && transfer.apertureOpen) 0.0 else power

    private fun msSince(ns: Long) = (robot.clock.nanos() - ns) / 1e6

    private fun spinUpLimitMs() = spinUpMs ?: ShotTuningConfig.spinUpTimeoutMs

    private fun timedOut() = msSince(startNs) >= spinUpLimitMs()

    private fun done(): Boolean = endsInMs() <= 0.0

    /** How long until this burst ends if nothing changes: its tail, or the wait for ready. */
    private fun endsInMs(): Double = when {
        feedNs == null -> spinUpLimitMs() + (if (forcing) SWING_MS else 0.0) - msSince(startNs)
        feeding() -> Double.POSITIVE_INFINITY
        else -> ShotTuningConfig.tailMs - msSince(lastFeedingNs)
    }

    private fun feedEnded(): Boolean = feedNs?.let { !feeding() } ?: false

    private fun feeding(): Boolean {
        val go = if (overriding) shooter.atSpeed else ready()
        if (feedNs == null && turret.nearAim && (go || (forcing && timedOut()))) {
            forced = !go
            feedNs = robot.clock.nanos()
            val d = distance()
            fed = String.format(
                Locale.US,
                "%d distance=%.1f rpm=%.0f target=%.0f hood=%.3f aimError=%.2f source=%s%s",
                count, d, shooter.rpm, shooter.targetRpm, shotHood(d), turret.aimErrorDeg, source(),
                if (overriding) " override" else if (forced) " forced" else "",
            )
            robot.recordEvent("BURST $fed")
        }
        val on = feedNs?.let { msSince(it) < feedForMs || holding() } ?: false
        if (on) lastFeedingNs = robot.clock.nanos()
        feedingNow = on
        return on
    }

    private companion object {
        /** A whole swing around takes about 1.9 s. */
        const val SWING_MS = 2000.0
    }
}
