package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.StateLog

/**
 * Which CELL of each HIVE the robot last saw raised, for the log only:
 * `Hive/<RED|BLUE>/state` is `AUDIENCE_RAISED` or `FAR_RAISED`, and Black Box
 * draws that CELL solid. Nothing is logged for a HIVE until it is [seen].
 */
class HiveSubsystem : SubsystemBase("Hive") {
    private val farRaised = mutableMapOf<Alliance, Boolean>()

    fun seen(alliance: Alliance, far: Boolean) {
        farRaised[alliance] = far
    }

    override fun logState(log: StateLog) {
        for ((alliance, far) in farRaised) log.put("${alliance.name}/state", if (far) "FAR_RAISED" else "AUDIENCE_RAISED")
    }
}
