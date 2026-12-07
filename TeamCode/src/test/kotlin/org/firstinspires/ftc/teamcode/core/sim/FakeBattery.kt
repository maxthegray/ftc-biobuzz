package org.firstinspires.ftc.teamcode.core.sim

import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.HubPower

/** A Control Hub that always reads [volts], for `robot.hubPower`. */
internal fun fakeBattery(volts: Double, clock: Clock) = HubPower(
    listOf(
        object : HubPower.Hub {
            override val label = "control"
            override fun amps() = 0.0
            override fun volts() = volts
        },
    ),
    clock,
)
