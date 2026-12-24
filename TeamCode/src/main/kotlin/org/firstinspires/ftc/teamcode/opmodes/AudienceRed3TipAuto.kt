package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * RED from the audience side: No Flower's [gardenOpening], then (3tip first.pp) collect
 * at the RED alliance FLOWER, shoot, park. If the preload tipped the HIVE, the GARDEN
 * shot waits there for our partner to tip it back, as the FLOWER shot does.
 */
@Autonomous(name = "Audience Red 3Tip Assumption", group = "Match")
open class AudienceRed3TipAuto : ThreeTipAuto() {

    override val routineName get() = "Audience Red 3Tip"
    private var opening = true

    override val start get() = gardenStart
    private val toFlower get() = poses.of(18.9, 46.3, 180.0)
    private val intoFlower get() = poses.of(10.0, 46.4, 180.0)
    private val flowerShot get() = poses.of(60.8, 21.4, 90.0)
    // Heading: the park curve's tangent at its end.
    override val park get() = poses.of(11.8, 94.5, 95.8)

    /** As No Flower until its opening is over. */
    override fun preferredTurretDeg(): Double =
        if (opening) Math.toDegrees(GoalAim.odometryBearingRad(start, alliance)) else Double.NaN

    override val parkAtMs get() = ThreeTipConfig.audienceParkAtMs

    override fun parkPath(here: Pose): Path = curve(here, poses.of(17.2, 41.0, 0.0), park).tangent()

    override fun steps(): List<Command> = listOf(instant { opening = true }) + gardenOpening(
        tippedNote = "GARDEN shot waits here for the tip back",
        ifTipped = shootOnTip(gardenStart, "GARDEN"),
    ) + listOf(
        instant { opening = false },
        flower.collect(),
        drive(line(start, toFlower).linear(start, toFlower), "To FLOWER"),
        collecting(line(toFlower, intoFlower).linear(toFlower, intoFlower).with(slow), "Into FLOWER"),
        flower.up(),
        drive(line(intoFlower, flowerShot).linear(intoFlower, flowerShot), "To FLOWER shot"),
        shootOnTip(flowerShot, "FLOWER"),
    )
}

/** Audience Red 3Tip turned onto BLUE, so it starts at the far wall: named for where it starts. */
@Autonomous(name = "Far Blue 3Tip Assumption", group = "Match")
class FarBlue3TipAuto : AudienceRed3TipAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
    override val routineName get() = "Far Blue 3Tip"
}
