package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.conditional
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Audience side, no FLOWER pickup (finalnoflowerpushpathnamed.pp; Blue Auto No Flower is it turned onto BLUE):
 * [gardenOpening], then cross, push up the RED wall and back out; tipped, shoot the GARDEN balls
 * from the far side. Park. Every shot not ready at the timeout feeds anyway.
 */
@Autonomous(name = "Red Auto No Flower", group = "Match")
open class RedAutoNoFlower : MatchAuto() {

    override val routineName get() = "${alliance.name} Auto No Flower"
    private var shotDone = false

    override val start get() = gardenStart
    private val crossToPush get() = poses.of(13.3, 67.0, 0.0)
    private val push get() = poses.of(12.62, 75.6, 0.0)
    private val backOut get() = poses.of(33.67, 75.88, 0.0)
    private val shootPose get() = poses.of(46.8, 119.2, 270.0)
    private val park get() = poses.of(11.1, 121.6, 0.0)

    override fun preferredTurretDeg(): Double = Math.toDegrees(GoalAim.odometryBearingRad(if (shotDone) shootPose else start, alliance))

    private fun crossToPushPath(): Path =
        curve(start, poses.of(30.9, 34.5, 0.0), crossToPush).linear(start, crossToPush)

    private fun pushPath(): Path = line(crossToPush, push).linear(crossToPush, push)

    private fun backOutPath(): Path = line(push, backOut).tangent()

    private fun shootPosePath(): Path =
        curve(backOut, poses.of(18.63, 109.2, 0.0), shootPose).linear(backOut, shootPose)

    private fun parkPath(): Path =
        curve(shootPose, poses.of(28.7, 118.0, 0.0), park).linear(shootPose, park)

    override fun steps(): List<Command> = listOf(instant { shotDone = false }) + gardenOpening() + listOf(
        instant { shotDone = true },
        drive(crossToPushPath(), "Cross to push"),
        drive(pushPath(), "Push"),
        drive(backOutPath(), "Back out"),
        drive(shootPosePath(), "To shoot pose"),
        conditional({ hiveTipped }, shootAt(shootPose, "GARDEN on far side", shot = burst.command(forceAtTimeout = { true })), instant {}),
        drive.followCommand(parkPath(), name = "Park"),
        drive.holdCommand(park, name = "Settle in park"),
    )
}

@Autonomous(name = "Blue Auto No Flower", group = "Match")
class BlueAutoNoFlower : RedAutoNoFlower() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}
