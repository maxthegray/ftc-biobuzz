package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.core.Clock

/**
 * Gamepad1's buzzes: a long one on both motors, once, when a fault makes
 * driving robot-centric for the rest of the run (nothing cuts it short); one
 * while a burst runs with the robot moving, until it stops; and two blips when
 * a burst ends.
 */
internal class DriverBuzz(private val pad: Gamepad, private val clock: Clock) {
    private var wasBursting = false
    private var warnedNs: Long? = null

    fun update(bursting: Boolean, moving: Boolean, fallback: Boolean) {
        val ended = wasBursting && !bursting
        wasBursting = bursting
        if (fallback && warnedNs == null) {
            warnedNs = clock.nanos()
            pad.rumble(1.0, 1.0, WARNING_MS)
        }
        if (warnedNs?.let { (clock.nanos() - it) / 1e6 < WARNING_MS } == true) return
        when {
            ended -> pad.rumbleBlips(2)
            bursting && moving -> if (!pad.isRumbling) pad.rumble(1000)
            bursting -> if (pad.isRumbling) pad.stopRumble()
        }
    }

    companion object {
        const val WARNING_MS = 2000
    }
}
