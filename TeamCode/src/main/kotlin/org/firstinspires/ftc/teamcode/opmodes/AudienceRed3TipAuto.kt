package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * RED from the audience side (3tip first.pp): the preload tips the HIVE, then
 * each later volley waits for our partner to tip it back. Shoot the preload,
 * sweep the GARDEN, shoot, collect at the RED alliance FLOWER, shoot, park.
 */
@Autonomous(name = "Audience Red 3Tip Assumption", group = "Match")
open class AudienceRed3TipAuto : ThreeTipAuto() {

    override val routineName get() = "Audience Red 3Tip"

    // Poses (x, y, heading°) in RED coordinates.
    override val start get() = poses.of(55.6, 8.8, 90.0)
    private val preloadShot get() = poses.of(56.1, 30.7, 90.0)
    private val toGarden get() = poses.of(22.9, 9.8, 180.0)
    private val gardenSweep get() = poses.of(9.4, 9.4, 180.0)
    private val gardenShot get() = poses.of(46.2, 21.9, 90.0)
    private val toFlower get() = poses.of(18.9, 46.3, 180.0)
    private val intoFlower get() = poses.of(10.0, 46.4, 180.0)
    private val flowerShot get() = poses.of(60.8, 21.4, 90.0)
    // Heading: the park curve's tangent at its end.
    override val park get() = poses.of(11.8, 94.5, 95.8)

    override val parkAtMs get() = ThreeTipConfig.audienceParkAtMs

    override fun parkPath(here: Pose): Path = curve(here, poses.of(17.2, 41.0, 0.0), park).tangent()

    override fun steps(): List<Command> = listOf(
        drive(line(start, preloadShot).linear(start, preloadShot), "To preload shot"),
        shootAt(preloadShot, "preload", waitForTip = false),
        drive(line(preloadShot, toGarden).linear(preloadShot, toGarden), "To GARDEN"),
        collecting(line(toGarden, gardenSweep).tangent().with(slow), "Sweep GARDEN"),
        drive(line(gardenSweep, gardenShot).linear(gardenSweep, gardenShot), "To GARDEN shot"),
        shootAt(gardenShot, "GARDEN"),
        flower.collect(),
        drive(line(gardenShot, toFlower).linear(gardenShot, toFlower), "To FLOWER"),
        collecting(line(toFlower, intoFlower).linear(toFlower, intoFlower).with(slow), "Into FLOWER"),
        flower.up(),
        drive(line(intoFlower, flowerShot).linear(intoFlower, flowerShot), "To FLOWER shot"),
        shootAt(flowerShot, "FLOWER"),
    )
}

/** Audience Red 3Tip turned onto BLUE, so it starts at the far wall: named for where it starts. */
@Autonomous(name = "Far Blue 3Tip Assumption", group = "Match")
class AudienceBlue3TipAuto : AudienceRed3TipAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
    override val routineName get() = "Far Blue 3Tip"
}
