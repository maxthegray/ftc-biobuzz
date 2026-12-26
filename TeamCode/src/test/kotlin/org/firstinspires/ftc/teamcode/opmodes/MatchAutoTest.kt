package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * The real autos up to their first shot, with the camera unplugged and a flywheel that never spins.
 */
class MatchAutoTest {
    private val saved = listOf(AutoConfig, BurstConfig, ThreeTipConfig).map(::ConfigSnapshot)

    @Before
    fun shortWaits() {
        AutoConfig.preloadSettleMs = 500.0
        BurstConfig.spinUpTimeoutMs = 1500.0
        ThreeTipConfig.blindShotAtMs = 0.0
        ThreeTipConfig.forceFeedMs = 1500.0
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        Events.reset()
        saved.forEach { it.restore() }
    }

    private class Shot(val event: String, val atMs: Double)

    private fun firstShot(auto: OpModeBase, alliance: Alliance, begin: ((AutoSim) -> Unit) = { it.call("onStart") }): Shot {
        val sim = AutoSim(auto, alliance, cameraPlugged = false)
        val robot = sim.robot
        var shot: String? = null
        Events.sink = { if (it.startsWith("BURST")) shot = shot ?: it }
        robot.start()
        val startNs = System.nanoTime()
        fun ms() = (System.nanoTime() - startNs) / 1e6
        begin(sim)
        while (shot == null && ms() < 8000.0) {
            robot.loop(control = { sim.call("onLoop") })
            Thread.sleep(5)
        }
        return Shot(shot ?: "no shot", ms()).also { robot.stop() }
    }

    private fun assertShootsAnywayAfterSettling(auto: OpModeBase, alliance: Alliance) {
        val shot = firstShot(auto, alliance)
        assertTrue(shot.event, shot.event.startsWith("BURST 1 distance=") && " forced" in shot.event)
        assertTrue("fed after ${shot.atMs} ms", shot.atMs >= AutoConfig.preloadSettleMs + BurstConfig.spinUpTimeoutMs)
    }

    @Test
    fun redNoFlowerShootsAPreloadThatIsNeverReady() = assertShootsAnywayAfterSettling(RedAutoNoFlower(), Alliance.RED)

    @Test
    fun blueNoFlowerShootsAPreloadThatIsNeverReady() = assertShootsAnywayAfterSettling(BlueAutoNoFlower(), Alliance.BLUE)

    @Test
    fun audience3TipOpensAsNoFlower() = assertShootsAnywayAfterSettling(AudienceRed3TipAuto(), Alliance.RED)

    /** No tags means the HIVE has tipped the other way, so there is nothing to shoot at. */
    @Test
    fun aDefaultShotKeepsItsBallsWhenItSeesNoTags() {
        val auto = RedAutoNoFlower()
        val shot = firstShot(auto, Alliance.RED) { Scheduler.schedule(auto.shootAt(Pose(48.0, 9.0, Math.PI), "FLOWER")) }
        assertTrue(shot.event, shot.event.startsWith("BURST 1 not fed") && "no goal" in shot.event)
    }

    /** From (48, 9) facing 180° the turret's axis is at (46.98, 9), and the CELL at (58, 57.38). */
    @Test
    fun withoutTheCameraNoFlowerMeasuresFromTheTurret() {
        assertEquals("distance=49.6", Regex("distance=\\S+").find(firstShot(RedAutoNoFlower(), Alliance.RED).event)?.value)
    }

    /** From (22.71, 133.31) facing 90° the turret's axis is at (22.71, 134.33), and the CELL at (58, 84.12). */
    @Test
    fun aBlind3TipShotMeasuresFromTheTurret() {
        assertEquals("distance=61.4", Regex("distance=\\S+").find(firstShot(SimpleFarPreshootAuto(), Alliance.RED).event)?.value)
    }

    /** Logs are named by class, the Driver Station by the annotation. */
    @Test
    fun a3TipsLogIsNamedLikeItsButton() {
        listOf(
            AudienceRed3TipAuto::class.java, FarRed3TipAuto::class.java,
            Class.forName("org.firstinspires.ftc.teamcode.opmodes.AudienceBlue3TipAuto"),
            Class.forName("org.firstinspires.ftc.teamcode.opmodes.FarBlue3TipAuto"),
        ).forEach {
            val button = it.getAnnotation(Autonomous::class.java)!!.name
            assertEquals(button.removeSuffix(" Assumption").replace(" ", "") + "Auto", it.simpleName)
        }
    }
}
