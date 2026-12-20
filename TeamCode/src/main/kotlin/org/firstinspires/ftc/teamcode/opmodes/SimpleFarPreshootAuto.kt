package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * RED from the far side, preload only: from the start, the turret watching
 * our CELL, wait until our partner tips the HIVE our way, shoot, park. Not
 * tipped by [ThreeTipConfig.blindShotAtMs] and it shoots from odometry.
 */
@Autonomous(name = "Simple Far Preshoot", group = "Match")
open class SimpleFarPreshootAuto : ThreeTipAuto() {

    override val routineName get() = "Simple Far Preshoot"

    // Poses (x, y, heading°) in RED coordinates.
    override val start get() = poses.of(22.707, 133.3077, 90.0)
    override val park get() = poses.of(8.6496, 120.0826, 180.0)

    override fun parkPath(here: Pose): Path = line(here, park).linear(here, park)

    override fun steps(): List<Command> = listOf(shootAt(start, "preload"))
}

/** Simple Far Preshoot turned onto BLUE, so it starts at the audience wall: named for where it starts. */
@Autonomous(name = "Simple Audience Preshoot Blue", group = "Match")
class SimpleAudiencePreshootBlueAuto : SimpleFarPreshootAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
    override val routineName get() = "Simple Audience Preshoot Blue"
}
