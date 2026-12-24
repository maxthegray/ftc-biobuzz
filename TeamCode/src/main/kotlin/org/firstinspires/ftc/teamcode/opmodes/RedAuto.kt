package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.conditional
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance

/**
 * The match auto (Red Auto, and Blue Auto turned onto BLUE): shoot the preload, sweep the GARDEN, drive out and
 * check whether the preload tipped our HIVE, then:
 *  - not tipped (tags of our CELL raised at setup in view: RED audience, BLUE far): shoot the GARDEN balls
 *    there to tip it, then cross to the far side;
 *  - tipped (none of them in view; the other CELL is raised): cross to
 *    the far side and shoot them there.
 * Then drive slowly into the far FLOWER with the FLOWER mechanism collecting,
 * shoot, park in the LOADING ZONE.
 */
@Autonomous(name = "Red Auto", group = "Match")
open class RedAuto : MatchAuto() {

    override val routineName get() = "${alliance.name} Auto"

    override val start get() = poses.of(48.0, 9.0, 180.0)
    private val gardenSweep get() = poses.of(11.5, 9.1, 180.0)
    private val gardenShot get() = poses.of(46.9, 18.8, 90.0)
    private val crossToFarSide get() = poses.of(48.0, 124.0, 90.0)
    // Not 129: the FLOWER stopped the old test chassis at y ≈ 128.8, short of where Pedro ends the path.
    private val intoFarFlower get() = poses.of(48.0, 128.0, 90.0)
    private val parkInLoadingZone get() = alliance.mirror(RobotConfig.Match.PARK_RED)

    private fun gardenSweepPath(): Path = line(start, gardenSweep).linear(start, gardenSweep).with(slow)

    private fun toGardenShotPath(): Path = curve(
        gardenSweep,
        poses.of(21.9, 35.4, 0.0),
        gardenShot,
    ).linear(gardenSweep, gardenShot)

    private fun crossToFarSidePath(): Path = curve(
        gardenShot,
        poses.of(11.9, 38.3, 0.0),
        poses.of(24.0, 108.0, 0.0),
        crossToFarSide,
    ).linear(gardenShot, crossToFarSide)

    private fun intoFarFlowerPath(): Path = line(crossToFarSide, intoFarFlower).linear(crossToFarSide, intoFarFlower).with(slow)

    private fun parkInLoadingZonePath(): Path = curve(
        intoFarFlower,
        poses.of(30.0, 126.0, 0.0),
        parkInLoadingZone,
    ).linear(intoFarFlower, parkInLoadingZone)

    override fun steps(): List<Command> = listOf(
        // Our CELL here is raised at setup, seen or not.
        shootAt(start, "preload", AutoConfig.preloadSettleMs, burst.command(forceAtTimeout = { true })),
        collecting(gardenSweepPath(), "Sweep GARDEN"),
        drive(toGardenShotPath(), "To GARDEN shot"),
        checkHiveTip(gardenShot),
        conditional(
            { hiveTipped },
            sequential(
                drive(crossToFarSidePath(), "Cross to far side"),
                shootAt(crossToFarSide, "GARDEN on far side"),
            ),
            sequential(
                shootAt(gardenShot, "GARDEN"),
                drive(crossToFarSidePath(), "Cross to far side"),
            ),
        ),
        flower.collect(),
        collecting(intoFarFlowerPath(), "Into far FLOWER"),
        flower.up(),
        shootAt(intoFarFlower, "FLOWER"),
        drive.followCommand(parkInLoadingZonePath(), name = "Park in LOADING ZONE"),
        drive.holdCommand(parkInLoadingZone, name = "Settle in LOADING ZONE"),
    )
}

@Autonomous(name = "Blue Auto", group = "Match")
class BlueAuto : RedAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}
