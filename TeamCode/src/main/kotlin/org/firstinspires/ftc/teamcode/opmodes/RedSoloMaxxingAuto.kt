package org.firstinspires.ftc.teamcode.opmodes

import com.bylazar.configurables.annotations.Configurable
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
 * RED counting on nobody else: No Flower's [gardenOpening], then both FLOWERS on our half,
 * the nearer first, a volley after each, then park. Nothing is skipped for time: a full run
 * can take longer than 30 s, and the Driver Station stops it there wherever it is.
 *
 * The route follows the HIVE, whoever tips it: all along, the camera's tags say which of our
 * CELLs is raised ([watchHive]), and each load goes to that side. It only shoots at a CELL it
 * sees raised, never blind, and never waits for a tip. It picks up only after a volley that
 * fed, so it never holds more than four balls; a load still aboard after [MAX_TRIES] goes to the park.
 */
@Autonomous(name = "Red Solo Maxxing", group = "Match")
class RedSoloMaxxingAuto : MatchAuto() {

    override val routineName get() = "Red Solo Maxxing"

    override val start get() = gardenStart
    private val farShot get() = poses.of(47.1, 118.7, 90.0)
    private val farFlower get() = poses.of(46.7, 130.7, 90.0)
    private val toRedFlower get() = poses.of(18.9, 46.3, 180.0)
    private val redFlower get() = poses.of(10.0, 46.4, 180.0)
    private val park get() = alliance.mirror(RobotConfig.Match.PARK_RED)

    /** The balls aboard, named by where they came from; null from a burst that fed to the next pickup. */
    private var load: String? = null

    /** Times it has gone to shoot [load]. */
    private var tries = 0
    private var farFlowerLeft = true
    private var redFlowerLeft = true

    /** Our far CELL is the raised one, as last seen at [seenNs] (0: not since the last guess). */
    private var raisedFar = false
    private var seenNs = 0L

    /** What the tags in view say, and since when without saying otherwise. */
    private var sightingFar = false
    private var sightingNs = 0L

    /** The last volley: when it ended, and at which CELL. */
    private var shotNs = 0L
    private var shotFar = false

    /** It has crossed on no sighting, and may not again until it gets one. */
    private var guessed = false

    /** Where the turret winds for: the next shot's spot. */
    private var shotSpot: Pose? = null

    override fun preferredTurretDeg(): Double = Math.toDegrees(GoalAim.odometryBearingRad(shotSpot ?: start, alliance))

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
    private fun parkPath(here: Pose): Path =
        (if (isFar(here)) line(here, park) else curve(here, poses.of(17.2, maxOf(41.0, here.y()), 0.0), park)).linear(here, park)

    override fun steps(): List<Command> = listOf(
        instant {
            shotSpot = start
            farFlowerLeft = true
            redFlowerLeft = true
        },
    ) + gardenOpening() + listOf(
        instant {
            load = if (hiveTipped || burst.fed == null) "GARDEN" else null
            tries = 0
            raisedFar = hiveTipped
            seenNs = robot.clock.nanos()
            shotNs = if (load == null) seenNs else 0L
            shotFar = false
            guessed = false
        },
        next(),
        flower.up(),
        lazy { drive.followCommand(parkPath(drive.pose), name = "Park") },
        drive.holdCommand(park, name = "Settle in park"),
    )

    /** One shot or pickup, then the next, until both FLOWERS are shot or a load has had [MAX_TRIES]. */
    private fun next(): Command = lazy {
        when {
            load != null && tries < MAX_TRIES -> sequential(shootAtRaised(), next())
            load != null -> instant { robot.recordEvent("HIVE TIP: gave up on $load after $tries tries, parking with it") }
            farFlowerLeft || redFlowerLeft -> sequential(pickUp(), next())
            else -> instant {}
        }
    }

    override fun onLoop() {
        watchHive()
        super.onLoop()
    }

    /** Losing the tags changes nothing; a sighting counts once it has held for [RedSoloConfig.sightingMs]. */
    private fun watchHive() {
        val far = farRaised() ?: return
        val now = robot.clock.nanos()
        if (far != sightingFar || sightingNs == 0L) {
            sightingFar = far
            sightingNs = now
        }
        if ((now - sightingNs) / 1e6 < RedSoloConfig.sightingMs) return
        raisedFar = far
        seenNs = now
        guessed = false
        hive.seen(alliance, far)
    }

    /** Seen since the last volley: the other CELL up, or the same one once that volley has had time to tip it. */
    private fun known(): Boolean = seenNs > shotNs && (raisedFar != shotFar || (seenNs - shotNs) / 1e6 >= RedSoloConfig.tipMs)

    /**
     * To the side last seen raised, to shoot there once our CELL shows. The other one seen up
     * sends it there next; neither does too, but only once ([guessed]), and then it looks again there.
     */
    private fun shootAtRaised(): Command = lazy {
        val far = raisedFar
        val at = if (far) farShot else start
        val side = if (far) "far" else "audience"
        var shooting = false
        sequential(
            instant {
                tries++
                shotSpot = at
                robot.recordEvent("HIVE TIP: ${if (known()) "$side CELL up" else "not sure"}, $load to the $side side")
            },
            driveTo(at, if (far) toFarShotPath(drive.pose) else toAudienceShotPath(drive.pose), "To $side shot"),
            spun(
                logged(
                    "Look for $side CELL",
                    sequential(
                        drive.holdCommand(at, name = "Settle to look"),
                        race(waitUntil { raisedFar != far || known() && cellRaised(at) }, waitMs(AutoConfig.tipCheckMs)),
                        instant {
                            shooting = raisedFar == far && known() && cellRaised(at)
                            robot.recordEvent(if (shooting) "HIVE TIP: our way, shooting $load" else "HIVE TIP: $side CELL not up, $load not shot here")
                            if (!shooting && raisedFar == far && !guessed) {
                                guessed = true
                                raisedFar = !far
                                seenNs = 0L
                            }
                        },
                    ),
                ),
            ),
            conditional(
                { shooting },
                sequential(
                    shootAt(at, load.orEmpty(), shot = burst.command(forceAtTimeout = { cellRaised(at) })),
                    instant {
                        if (burst.fed != null) {
                            load = null
                            shotNs = robot.clock.nanos()
                            shotFar = far
                        }
                    },
                ),
                instant {},
            ),
        )
    }

    /** Collects at a FLOWER not visited yet, the one on the robot's half first. */
    private fun pickUp(): Command = lazy {
        if (farFlowerLeft && (isFar(drive.pose) || !redFlowerLeft)) {
            sequential(
                flower.collect(),
                driveTo(farShot, toFarShotPath(drive.pose), "To far FLOWER"),
                intoFlower(farShot, farFlower, "far FLOWER"),
                instant { farFlowerLeft = false },
            )
        } else {
            sequential(
                flower.collect(),
                drive(toRedFlowerPath(drive.pose), "To red FLOWER"),
                intoFlower(toRedFlower, redFlower, "red FLOWER"),
                instant { redFlowerLeft = false },
            )
        }
    }

    /**
     * The FLOWER can stop the robot short of [to], so the path gets [INTO_FLOWER_MS] and not the
     * usual 5 s. It stands to look for the HIVE only if the pickup didn't settle which
     * CELL is up, and not if the far one was: that shot spot is right there, to look from.
     */
    private fun intoFlower(from: Pose, to: Pose, name: String): Command = sequential(
        collecting("Into $name", drive.followCommand(line(from, to).linear(from, to).with(slow), timeoutMs = INTO_FLOWER_MS, name = "Into $name")),
        flower.up(),
        instant {
            load = name
            tries = 0
        },
        spun(logged("Look for HIVE", race(waitUntil { known() || raisedFar && isFar(drive.pose) }, waitMs(RedSoloConfig.lookMs)))),
    )

    /** [path] is a sliver of a line when the robot is already there. */
    private fun driveTo(at: Pose, path: Path, name: String): Command = if (drive.atPose(at)) instant {} else drive(path, name)

    private companion object {
        /** On the audience half, left of this it is at the RED FLOWER, not the shot spot. */
        const val CORRIDOR_X = 30.0
        const val INTO_FLOWER_MS = 2000.0

        /** One each side, then two more looks. */
        const val MAX_TRIES = 4
    }
}

@Configurable
object RedSoloConfig {
    /** How long the tags must say the same CELL is up to count, ms: more than one camera frame. */
    @JvmField var sightingMs = 200.0

    /** After a volley, a CELL still up this long has not been tipped by it, ms: most tips in the logs are over within 3 s of the burst's end. */
    @JvmField var tipMs = 3000.0

    /** At most this long standing at a FLOWER to see which CELL is up, ms. */
    @JvmField var lookMs = 1000.0
}
