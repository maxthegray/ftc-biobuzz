package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * RED from the far side, preload only: Far Red 3Tip's drive to the preload
 * shot, the turret watching our CELL (camera, or odometry until it shows),
 * wait there until our partner tips the HIVE our way, shoot, park. Not
 * tipped by [ThreeTipConfig.blindShotAtMs] and it shoots from odometry.
 */
@Autonomous(name = "Simple Far Preshoot", group = "Match")
open class SimpleFarPreshootAuto : FarRed3TipAuto() {

    override val routineName get() = "Simple Far Preshoot"

    override fun steps(): List<Command> = listOf(
        toPreloadShot(),
        shootAt(preloadShot, "preload"),
    )
}

/** Simple Far Preshoot turned onto BLUE, so it starts at the audience wall: named for where it starts. */
@Autonomous(name = "Simple Audience Preshoot Blue", group = "Match")
class SimpleAudiencePreshootBlueAuto : SimpleFarPreshootAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
    override val routineName get() = "Simple Audience Preshoot Blue"
}
