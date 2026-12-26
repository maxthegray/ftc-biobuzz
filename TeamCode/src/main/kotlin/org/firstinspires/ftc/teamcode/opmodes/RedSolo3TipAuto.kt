package org.firstinspires.ftc.teamcode.opmodes

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Three tips on our own (Red Solo 3 Tip.pp; the Blue one is it turned onto BLUE), counting on
 * every ball going in: nothing checks the HIVE. A CELL tips with two volleys in it, or one on top of
 * the 3 NECTAR the audience CELL starts with. So: our preload at the audience CELL; the GARDEN and
 * the far FLOWER at the far one; our partner's preloads and the red FLOWER at the audience one.
 *
 * Our partner doesn't shoot: its preloads start on the tiles along the far wall from the RED corner,
 * a second GARDEN, and it drives off them.
 *
 * It takes nearly all of the 30 s, so its volleys and pickups are cut to [Solo3TipConfig] and it
 * ends standing at its last shot, where its pose can be handed over, not on the way to a park it can't reach.
 */
@Autonomous(name = "Red Solo 3 Tip", group = "Match")
open class RedSolo3TipAuto : MatchAuto() {

    override val routineName get() = "${alliance.name} Solo 3 Tip"

    override val start get() = gardenStart
    private val farShot get() = poses.of(46.8, 122.3, 90.0)
    private val farFlower get() = poses.of(46.7, 130.7, 90.0)
    private val partnerTurn get() = poses.of(6.7, 123.3, 90.0)
    private val partnerWall get() = poses.of(6.74, 130.2, 90.0)
    private val audienceShot get() = poses.of(43.5, 9.5, 180.0)
    private val toRedFlower get() = poses.of(18.9, 46.3, 180.0)
    private val redFlower get() = poses.of(10.0, 46.4, 180.0)

    /** Where the turret winds for: the next shot's spot. */
    private var shotSpot: Pose? = null

    override fun preferredTurretDeg(): Double = Math.toDegrees(GoalAim.odometryBearingRad(shotSpot ?: start, alliance))

    private fun gardenTurnPath(): Path =
        curve(start, poses.of(32.59, 42.2, 0.0), gardenTurn).linear(start, gardenTurn)

    /** Turns half way round clockwise (from 268°, as 180° could go either way): the turret then hardly has to move. */
    private fun toFarShotPath(): Path =
        curve(gardenWall, poses.of(38.0, 40.0, 0.0), poses.of(12.0, 106.0, 0.0), farShot).linear(poses.of(6.74, 11.3, 268.0), farShot)

    private fun partnerTurnPath(): Path =
        curve(farFlower, poses.of(34.0, 110.0, 0.0), partnerTurn).linear(farFlower, partnerTurn)

    private fun toAudienceShotPath(): Path =
        curve(partnerWall, poses.of(36.0, 103.5, 0.0), poses.of(12.0, 33.5, 0.0), audienceShot).linear(partnerWall, audienceShot)

    private fun straight(from: Pose, to: Pose): Path = line(from, to).linear(from, to)

    /** [lineUp] if it isn't there yet, then slowly [into] the wall or FLOWER and a push. */
    private fun collect(name: String, into: Path, lineUp: Path? = null): Command = collecting(
        "Collect $name",
        *listOfNotNull(lineUp?.let { drive.followCommand(it, name = "$name turn") }).toTypedArray(),
        drive.followCommand(into.with(slow), timeoutMs = Solo3TipConfig.intoMs, name = "Into $name"),
        pushMs = Solo3TipConfig.pushMs,
    )

    private fun volley(): Command = burst.command(
        feedMs = Solo3TipConfig.feedMs,
        tailMs = Solo3TipConfig.tailMs,
        forceAtTimeout = { true },
        timeoutMs = Solo3TipConfig.shotWaitMs,
    )

    private fun shoot(at: Pose, name: String): Command = logged(
        "Shoot $name",
        sequential(spun(drive.holdCommand(at, timeoutMs = SETTLE_MS, name = "Settle to shoot $name")), volley()),
    )

    override fun steps(): List<Command> = listOf(
        instant { shotSpot = start },
        shootAt(start, "preload", AutoConfig.preloadSettleMs, volley()),

        instant { shotSpot = farShot },
        collect("GARDEN", straight(gardenTurn, gardenWall), lineUp = gardenTurnPath()),
        drive(toFarShotPath(), "To far shot"),
        shoot(farShot, "GARDEN"),
        flower.collect(),
        collect("far FLOWER", straight(farShot, farFlower)),
        flower.up(),
        logged("Shoot far FLOWER", volley()),

        instant { shotSpot = audienceShot },
        collect("partner line", straight(partnerTurn, partnerWall), lineUp = partnerTurnPath()),
        drive(toAudienceShotPath(), "To audience shot"),
        shoot(audienceShot, "partner line"),
        flower.collect(),
        collect("red FLOWER", straight(toRedFlower, redFlower), lineUp = straight(audienceShot, toRedFlower)),
        flower.up(),
        drive(straight(redFlower, audienceShot), "Back to audience shot"),
        shoot(audienceShot, "red FLOWER"),
    )

    private companion object {
        /** Longest it holds for its spot before a volley, which waits for the aim anyway: the usual 2 s ran out in 1 of 10 runs. */
        const val SETTLE_MS = 500.0
    }
}

@Autonomous(name = "Blue Solo 3 Tip", group = "Match")
class BlueSolo3TipAuto : RedSolo3TipAuto() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}

/** Every 0.1 s here counts four or five times over the route. */
@Configurable
object Solo3TipConfig {
    /** How long each volley feeds, ms: four balls were all out within 0.74 s of the feed's start on Dec 20. */
    @JvmField var feedMs = 800.0

    /** How long a volley lasts after its feed, ms: the aperture's travel. */
    @JvmField var tailMs = 150.0

    /** A volley feeds anyway this long after it starts, ms: over the longest wait in the Dec 20 matches (1.6 s). */
    @JvmField var shotWaitMs = 2000.0

    /** Longest the slow drive into a wall or FLOWER may take, ms: it reached the GARDEN's wall in 500 to 700. */
    @JvmField var intoMs = 900.0

    /** How long the push after it lasts, ms; the other autos' is [AutoConfig.pushMs]. */
    @JvmField var pushMs = 600.0
}
