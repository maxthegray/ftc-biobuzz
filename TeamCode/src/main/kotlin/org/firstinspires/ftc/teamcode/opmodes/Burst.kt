package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import java.util.Locale
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.shotHood

/**
 * One mag dump, the same from teleop's Cross and from auto: spins the
 * flywheel for [distance] (re-read every loop) with the blocker open from the
 * start, feeds (feeder and intake) for
 * [ShotTuningConfig.feedMs] once [ready], then keeps spinning
 * [ShotTuningConfig.tailMs]. Never ready within
 * [ShotTuningConfig.spinUpTimeoutMs] and it ends unfed. Logs
 * `BURST <n> distance rpm target hood aimError source` at feed start, or
 * `BURST <n> not fed: never ready to fire`. An [override] burst feeds as
 * soon as the flywheel is at speed, aimed or not, moving or not (`override`
 * at the end of its line).
 */
class Burst(
    private val robot: Robot,
    private val shooter: ShooterSubsystem,
    private val transfer: TransferSubsystem,
    private val intake: IntakeSubsystem,
    private val turret: TurretSubsystem,
    private val distance: () -> Double,
    private val ready: () -> Boolean,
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

    /** A new burst command; each can run once at a time. */
    fun command(override: Boolean = false): Command = logged(
        if (override) "Burst override" else "Burst",
        sequential(
            instant {
                overriding = override
                count++
                startNs = robot.clock.nanos()
                feedNs = null
                fed = null
            },
            race(
                waitUntil(::done),
                shooter.forDistance(distance),
                transfer.feed(openNow = true, ready = ::feeding),
                feedWhile(::feeding, intake.collect()),
            ),
            instant { if (feedNs == null) robot.recordEvent("BURST $count not fed: never ready to fire") },
        ),
    )

    private fun msSince(ns: Long) = (robot.clock.nanos() - ns) / 1e6

    private fun done(): Boolean = feedNs?.let { msSince(it) >= ShotTuningConfig.feedMs + ShotTuningConfig.tailMs }
        ?: (msSince(startNs) >= ShotTuningConfig.spinUpTimeoutMs)

    private fun feeding(): Boolean {
        if (feedNs == null && (if (overriding) shooter.atSpeed else ready())) {
            feedNs = robot.clock.nanos()
            val d = distance()
            fed = String.format(
                Locale.US,
                "%d distance=%.1f rpm=%.0f target=%.0f hood=%.3f aimError=%.2f source=%s%s",
                count, d, shooter.rpm, shooter.targetRpm, shotHood(d), turret.aimErrorDeg, source(),
                if (overriding) " override" else "",
            )
            robot.recordEvent("BURST $fed")
        }
        return feedNs?.let { msSince(it) < ShotTuningConfig.feedMs } ?: false
    }
}
