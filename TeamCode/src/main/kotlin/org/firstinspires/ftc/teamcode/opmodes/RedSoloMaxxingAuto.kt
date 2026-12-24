package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.conditional
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.lazy
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * RED on its own, nobody else touching the HIVE: No Flower's [gardenOpening], then both
 * FLOWERS on our half, a volley after each, then park. Tipped by the preload, the GARDEN
 * balls go up on the far side first; otherwise they were shot in the opening.
 *
 * It never waits for a tip. A shot goes to the side it expects raised, looks for our CELL
 * there, and if it isn't up drives to the other side, once. It only shoots at a CELL it
 * sees raised, never blind. It picks up only after a volley that fed, at the FLOWER on
 * the robot's half first, so it never holds more than four balls.
 */
@Autonomous(name = "Red Solo Maxxing", group = "Match")
class RedSoloMaxxingAuto : ThreeTipAuto() {

    override val routineName get() = "Red Solo Maxxing"

    override val start get() = gardenStart
    private val farShot get() = poses.of(47.1, 118.7, 90.0)
    private val farFlower get() = poses.of(46.7, 130.7, 90.0)
    private val toRedFlower get() = poses.of(18.9, 46.3, 180.0)
    private val redFlower get() = poses.of(10.0, 46.4, 180.0)
    override val park get() = alliance.mirror(RobotConfig.Match.PARK_RED)

    /** Balls aboard, from a pickup until a burst feeds. */
    private var loaded = false
    private var raised = false
    private var farVolleys = 0
    private var farFlowerLeft = true
    private var redFlowerLeft = true

    /** Where the turret winds for: the next shot's spot. */
    private var shotSpot: Pose? = null

    override fun preferredTurretDeg(): Double = Math.toDegrees(GoalAim.odometryBearingRad(shotSpot ?: start, alliance))

    override val parkAtMs get() = if (isFar(drive.pose)) ThreeTipConfig.parkAtMs else ThreeTipConfig.audienceParkAtMs

    private fun isFar(pose: Pose) = GoalAim.cellOnHalf(pose, alliance).far

    /** Up the RED wall past its FLOWER, then across to the far spot. */
    private fun toFarShotPath(here: Pose): Path = when {
        isFar(here) -> line(here, farShot)
        here.x() < CORRIDOR_X -> curve(here, poses.of(30.0, 46.4, 0.0), poses.of(18.0, 108.0, 0.0), farShot)
        else -> curve(here, poses.of(11.9, 38.3, 0.0), poses.of(24.0, 108.0, 0.0), farShot)
    }.linear(here, farShot)

    private fun toAudienceShotPath(here: Pose): Path =
        (if (isFar(here)) curve(here, poses.of(24.0, 108.0, 0.0), poses.of(11.9, 38.3, 0.0), start) else line(here, start)).linear(here, start)

    private fun toRedFlowerPath(here: Pose): Path =
        (if (isFar(here)) curve(here, poses.of(22.0, 112.0, 0.0), poses.of(26.0, 72.0, 0.0), toRedFlower) else line(here, toRedFlower)).linear(here, toRedFlower)

    /** Straight in on the far half; from the audience half, up the RED wall's side of the HIVE. */
    override fun parkPath(here: Pose): Path =
        (if (isFar(here)) line(here, park) else curve(here, poses.of(17.2, maxOf(41.0, here.y()), 0.0), park)).linear(here, park)

    override fun steps(): List<Command> = listOf(
        instant {
            shotSpot = start
            farVolleys = 0
            farFlowerLeft = true
            redFlowerLeft = true
        },
    ) + gardenOpening() + listOf(
        instant { loaded = hiveTipped || burst.fed == null },
        shootAtRaised("GARDEN"),
        pickUp(),
        shootAtRaised("first FLOWER"),
        pickUp(),
        shootAtRaised("second FLOWER"),
    )

    /** With balls aboard: to the side expected raised, look, and shoot there or on the other side. */
    private fun shootAtRaised(name: String): Command = lazy {
        if (!loaded) return@lazy instant {}
        val here = isFar(drive.pose)
        // About two volleys should tip an empty CELL; our CELL seen raised from here says more.
        val far = if (cellRaised(drive.pose)) here else farVolleys < 2
        sequential(tryShot(far, name), conditional({ raised }, instant {}, lazy { tryShot(!far, name) }))
    }

    private fun tryShot(far: Boolean, name: String): Command {
        val at = if (far) farShot else start
        val side = if (far) "far" else "audience"
        return sequential(
            instant { shotSpot = at },
            driveTo(at, if (far) toFarShotPath(drive.pose) else toAudienceShotPath(drive.pose), "To $side shot"),
            spun(
                logged(
                    "Look for $side CELL",
                    sequential(
                        drive.holdCommand(at, name = "Settle to look"),
                        race(waitUntil { cellRaised(at) }, waitMs(AutoConfig.tipCheckMs)),
                        instant {
                            raised = cellRaised(at)
                            hive.seen(alliance, far = far == raised)
                            robot.recordEvent(if (raised) "HIVE TIP: our way, shooting $name" else "HIVE TIP: $side CELL not up, $name not shot here")
                        },
                    ),
                ),
            ),
            conditional(
                { raised },
                sequential(
                    shootAt(at, name, shot = burst.command(forceAtTimeout = { cellRaised(at) })),
                    instant {
                        loaded = burst.fed == null
                        if (!loaded && far) farVolleys++
                    },
                ),
                instant {},
            ),
        )
    }

    /** Empty: collect at a FLOWER not visited yet, the one on the robot's half first. */
    private fun pickUp(): Command = lazy {
        val far = farFlowerLeft && (isFar(drive.pose) || !redFlowerLeft)
        when {
            loaded -> instant {}
            far -> sequential(
                flower.collect(),
                driveTo(farShot, toFarShotPath(drive.pose), "To far FLOWER"),
                intoFlower(farShot, farFlower, "Into far FLOWER"),
                instant { farFlowerLeft = false },
            )
            else -> sequential(
                flower.collect(),
                drive(toRedFlowerPath(drive.pose), "To red FLOWER"),
                intoFlower(toRedFlower, redFlower, "Into red FLOWER"),
                instant { redFlowerLeft = false },
            )
        }
    }

    /** The FLOWER can stop the robot short of [to], so the path gets [INTO_FLOWER_MS] and not the usual 5 s. */
    private fun intoFlower(from: Pose, to: Pose, name: String): Command = sequential(
        collecting(name, drive.followCommand(line(from, to).linear(from, to).with(slow), timeoutMs = INTO_FLOWER_MS, name = name)),
        flower.up(),
        instant { loaded = true },
    )

    /** [path] is a sliver of a line when the robot is already there. */
    private fun driveTo(at: Pose, path: Path, name: String): Command = if (drive.atPose(at)) instant {} else drive(path, name)

    private companion object {
        /** On the audience half, left of this it is at the RED FLOWER, not the shot spot. */
        const val CORRIDOR_X = 30.0
        const val INTO_FLOWER_MS = 2000.0
    }
}
