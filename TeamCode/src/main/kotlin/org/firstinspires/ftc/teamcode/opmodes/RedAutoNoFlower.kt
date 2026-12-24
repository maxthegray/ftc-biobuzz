package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.conditional
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Red Auto (and Blue Auto No Flower, turned onto BLUE) without the FLOWER pickup (finalnoflowerpushpathnamed.pp): shoot the
 * preload, sweep the GARDEN, swing out and back in facing the wall (Path 2,
 * Path 3; ending with a slow push into the wall), drive back to the preload
 * spot and check whether the HIVE tipped. Not tipped: shoot the GARDEN balls
 * there to tip it. Then cross, push up the RED wall and back out; tipped, shoot them
 * from the far side. Park. Every shot not ready at the timeout feeds anyway.
 */
@Autonomous(name = "Red Auto No Flower", group = "Match")
open class RedAutoNoFlower : MatchAuto() {

    override val routineName get() = "${alliance.name} Auto No Flower"
    private var shotDone = false

    override val start get() = poses.of(48.0, 9.0, 180.0)
    private val gardenSweep get() = poses.of(46.2, 8.74, 180.0)
    private val gardenTurn get() = poses.of(6.7, 18.2, 270.0)
    private val gardenWall get() = poses.of(6.74, 11.3, 270.0)
    private val crossToPush get() = poses.of(13.3, 67.0, 0.0)
    private val push get() = poses.of(12.62, 75.6, 0.0)
    private val backOut get() = poses.of(33.67, 75.88, 0.0)
    private val shootPose get() = poses.of(46.8, 119.2, 270.0)
    private val park get() = poses.of(11.1, 121.6, 0.0)

    override fun preferredTurretDeg(): Double = Math.toDegrees(GoalAim.odometryBearingRad(if (shotDone) shootPose else start, alliance))

    private fun gardenSweepPath(): Path = line(start, gardenSweep).linear(start, gardenSweep)

    /** Swings back out and turns to face the wall (Path 2), at full speed. */
    private fun gardenTurnPath(): Path =
        curve(gardenSweep, poses.of(32.59, 42.2, 0.0), gardenTurn).linear(gardenSweep, gardenTurn)

    /** Into the wall facing it (Path 3). */
    private fun gardenWallPath(): Path = line(gardenTurn, gardenWall).linear(gardenTurn, gardenWall).with(slow)

    /** Back to where the preload was shot, the spot that sees our CELL raised at setup, to check the tip. */
    private fun toTipCheckPath(): Path =
        curve(gardenWall, poses.of(27.0, 26.0, 0.0), start).linear(gardenWall, start)

    private fun crossToPushPath(): Path =
        curve(start, poses.of(30.9, 34.5, 0.0), crossToPush).linear(start, crossToPush)

    private fun pushPath(): Path = line(crossToPush, push).linear(crossToPush, push)

    private fun backOutPath(): Path = line(push, backOut).tangent()

    private fun shootPosePath(): Path =
        curve(backOut, poses.of(18.63, 109.2, 0.0), shootPose).linear(backOut, shootPose)

    private fun parkPath(): Path =
        curve(shootPose, poses.of(28.7, 118.0, 0.0), park).linear(shootPose, park)

    private fun preloadBurst(): Command = burst.command(
        feedMs = (BurstConfig.feedMs - AutoConfig.preloadFeedCutMs).coerceAtLeast(0.0),
        closeAfterFeed = true,
        forceAtTimeout = { true },
    )

    override fun steps(): List<Command> = listOf(
        instant { shotDone = false },
        shootAt(start, "preload", AutoConfig.preloadSettleMs, preloadBurst()),
        collecting(
            "Sweep GARDEN",
            drive.followCommand(gardenSweepPath(), name = "Sweep GARDEN"),
            logged("GARDEN wait", waitMs(GARDEN_WAIT_MS)),
            drive.followCommand(gardenTurnPath(), name = "GARDEN turn"),
            drive.followCommand(gardenWallPath(), name = "GARDEN wall"),
        ),
        drive(toTipCheckPath(), "To tip check"),
        checkHiveTip(start),
        conditional({ !hiveTipped }, shootAt(start, "GARDEN", shot = burst.command(forceAtTimeout = { true })), instant {}),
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

/** Pause after the first GARDEN sweep, as the .pp's 400 ms wait, before swinging out. */
private const val GARDEN_WAIT_MS = 400.0
