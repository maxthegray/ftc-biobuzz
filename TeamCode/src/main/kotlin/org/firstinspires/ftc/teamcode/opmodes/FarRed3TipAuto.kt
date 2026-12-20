package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * RED from the far side (3tip assumption far side red): every volley,
 * the preload included, waits for our partner to tip the HIVE so our far
 * CELL is raised. Shoot the preload, collect at the scoring-side FLOWER,
 * shoot, park.
 */
@Autonomous(name = "Far Red 3Tip Assumption", group = "Match")
open class FarRed3TipAuto : ThreeTipAuto() {

    override val routineName get() = "Far Red 3Tip"

    // Poses (x, y, heading°) in RED coordinates.
    override val start get() = poses.of(29.4, 132.5, 90.0)
    protected val preloadShot get() = poses.of(46.8, 122.3, 90.0)
    private val intoFlower get() = poses.of(46.7, 130.7, 90.0)
    private val flowerShot get() = poses.of(47.1, 118.7, 90.0)
    override val park get() = poses.of(8.3, 118.4, 180.0)

    override fun parkPath(here: Pose): Path = line(here, park).tangent()

    protected fun toPreloadShot(): Command =
        drive(curve(start, poses.of(30.05, 107.0, 0.0), preloadShot).linear(start, preloadShot), "To preload shot")

    override fun steps(): List<Command> = listOf(
        toPreloadShot(),
        shootAt(preloadShot, "preload"),
        flower.collect(),
        collecting(line(preloadShot, intoFlower).linear(preloadShot, intoFlower).with(slow), "Into FLOWER"),
        flower.up(),
        drive(line(intoFlower, flowerShot).linear(intoFlower, flowerShot), "To FLOWER shot"),
        shootAt(flowerShot, "FLOWER"),
    )
}

/** Far Red 3Tip turned onto BLUE, so it starts at the audience wall: named for where it starts. */
@Autonomous(name = "Audience Blue 3Tip Assumption", group = "Match")
class FarBlue3TipAuto : FarRed3TipAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
    override val routineName get() = "Audience Blue 3Tip"
}
