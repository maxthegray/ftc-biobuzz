package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem

/**
 * Starts an auto's routine and stops the op-mode when it is over. The auto
 * calls [start] from `onStart`, [update] from every `onLoop` and [cancel] when
 * the pose is lost.
 *
 * It refuses to start without Foresight tuning or with a lost pose. START may
 * come right after INIT, so it gives the localizer up to [LOCALIZER_WAIT_MS]
 * to be ready, then goes anyway.
 */
class AutoRoutine(
    private val robot: Robot,
    private val localizer: LocalizerSubsystem,
    private val stopOpMode: () -> Unit,
    /** Builds the routine when it starts, after the driver picked the start delay. */
    private val build: () -> Command,
) {
    private var routine: Command? = null
    private var waitingToStart = false
    private var startedNs = 0L

    val running: Boolean get() = routine?.let(Scheduler::isScheduled) ?: false

    fun start() {
        if (!Constants.FORESIGHT_TUNED) {
            abort("Foresight is not tuned")
            return
        }
        startedNs = robot.clock.nanos()
        waitingToStart = true
    }

    fun update() {
        if (waitingToStart) startWhenReady()
        if (routine != null && !running) {
            routine = null
            robot.recordEvent("AUTO: routine no longer scheduled; stopping")
            stopOpMode()
        }
    }

    /** The drive command in the routine stops the follower as it ends. */
    fun cancel() {
        routine?.let(Scheduler::cancel)
    }

    private fun startWhenReady() {
        localizer.fault?.let {
            waitingToStart = false
            abort("pose lost before start: $it")
            return
        }
        val waitedMs = (robot.clock.nanos() - startedNs) / 1e6
        if (!localizer.ready && waitedMs < LOCALIZER_WAIT_MS) return
        if (!localizer.ready) robot.recordEvent("AUTO: starting without a ready localizer: ${localizer.health()}")
        waitingToStart = false
        val selected = build()
        routine = selected
        Scheduler.schedule(selected)
        if (!running) abort("routine schedule rejected")
    }

    private fun abort(reason: String) {
        robot.recordEvent("AUTO ABORTED: $reason")
        stopOpMode()
    }

    private companion object {
        const val LOCALIZER_WAIT_MS = 1_000.0
    }
}
