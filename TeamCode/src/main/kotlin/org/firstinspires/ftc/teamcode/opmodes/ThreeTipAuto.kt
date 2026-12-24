package org.firstinspires.ftc.teamcode.opmodes

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.lazy
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.vision.Cell
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * The 3tip-assumption autos: we assume our partner tips the HIVE our way, so
 * a shot that needs it waits until our CELL on the robot's half has stayed in
 * view for [ThreeTipConfig.settleMs]. Not tipped by [ThreeTipConfig.blindShotAtMs]
 * and it shoots [blind]: the camera is ignored, and the turret, flywheel and hood
 * aim at our CELL from the odometry pose. A burst still not ready
 * [ThreeTipConfig.forceFeedMs] after it starts feeds anyway, unless the turret is far off its aim (see [Burst]).
 * At [parkAtMs] whatever is running stops and the robot parks from where it is.
 */
abstract class ThreeTipAuto : MatchAuto() {

    private var routineStartNs = 0L
    private var seenSinceNs: Long? = null

    override var blind = false
        protected set

    protected abstract val park: Pose

    /** Routine time at which anything still running stops and the robot parks, ms. */
    protected open val parkAtMs: Double get() = ThreeTipConfig.parkAtMs

    /** From the robot's pose [here], so a deadline park starts mid-routine. */
    protected abstract fun parkPath(here: Pose): Path

    /** The deadline can cut [steps] short, so the park isn't one of them. */
    final override fun routine(): Command = sequential(
        instant { routineStartNs = robot.clock.nanos() },
        race(super.routine(), logged("Park deadline", waitUntil { msSinceStart() >= parkAtMs })),
        flower.up(),
        lazy { drive.followCommand(parkPath(drive.pose), name = "Park") },
        drive.holdCommand(park, name = "Settle in park"),
    )

    private fun msSinceStart() = (robot.clock.nanos() - routineStartNs) / 1e6

    /** Our CELL on the robot's half of the field: the one we shoot at from here. */
    private fun ourCell(): Cell = GoalAim.cellOnHalf(drive.pose, alliance)

    private fun ourCellSeen(): Boolean = cellSeen(drive.pose)

    private fun settled(): Boolean {
        val now = robot.clock.nanos()
        seenSinceNs = if (ourCellSeen()) seenSinceNs ?: now else null
        return seenSinceNs?.let { (now - it) / 1e6 >= ThreeTipConfig.settleMs } ?: false
    }

    /**
     * Waits until our CELL on the robot's half has stayed in view for
     * [ThreeTipConfig.settleMs]: the HIVE tipped our way and stopped rocking.
     * Losing the tags restarts the count. At [ThreeTipConfig.blindShotAtMs]
     * it stops waiting and the shot goes [blind].
     */
    private fun waitForTip(name: String): Command = logged(
        "Wait for tip $name",
        sequential(
            instant {
                seenSinceNs = null
                if (!ourCellSeen()) {
                    hive.seen(alliance, far = !ourCell().far)
                    robot.recordEvent("HIVE TIP: wrong way, waiting to shoot $name")
                }
            },
            race(
                sequential(
                    waitUntil(::settled),
                    instant {
                        hive.seen(alliance, far = ourCell().far)
                        robot.recordEvent("HIVE TIP: our way, shooting $name")
                    },
                ),
                sequential(
                    waitUntil { msSinceStart() >= ThreeTipConfig.blindShotAtMs },
                    instant {
                        blind = true
                        robot.recordEvent("HIVE TIP: not seen, shooting $name blind from odometry")
                    },
                ),
            ),
        ),
    )

    /** Settles at [at], waits for the tip unless [waitForTip] is false, and bursts. */
    protected fun shootOnTip(at: Pose, name: String, waitForTip: Boolean = true): Command = logged(
        "Shoot $name",
        sequential(
            spun(drive.holdCommand(at, name = "Settle to shoot $name")),
            if (waitForTip) spun(waitForTip(name)) else instant {},
            burst.command(forceAtTimeout = { true }, timeoutMs = ThreeTipConfig.forceFeedMs),
            instant { blind = false },
        ),
    )

    override fun onLoop() {
        super.onLoop()
        telemetryBag.section("Auto") {
            put("our CELL", ourCell().name)
            put("our CELL seen", ourCellSeen())
            put("blind (odometry) shot", blind)
        }
    }
}

@Configurable
object ThreeTipConfig {
    /** How long our CELL's tags must stay in view after a tip before shooting, ms. */
    @JvmField var settleMs = 1000.0

    /** Routine time at which a shot still waiting for the tip goes blind, from odometry, ms. */
    @JvmField var blindShotAtMs = 15_000.0

    /** A burst not ready to fire this long after it starts feeds anyway, on target or not (never over `TurretConfig.maxShotOffDeg` off), ms. */
    @JvmField var forceFeedMs = 5_000.0

    /** Routine time at which anything still running stops and the robot parks, ms: the far-side park (39 in) takes about 1.6 s. */
    @JvmField var parkAtMs = 27_000.0

    /** The same for Audience Red and Far Blue 3Tip, whose park (up to 93 in) should take about 3 s. */
    @JvmField var audienceParkAtMs = 25_500.0
}
