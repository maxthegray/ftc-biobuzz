package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Pose
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.logging.CommandHistory
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.subsystems.LocalizerConfig
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/** Whole runs of Solo 3 Tip with the waits cut short and no tags in view, so every burst that feeds is forced. */
class RedSolo3TipAutoTest {
    private val events = mutableListOf<String>()
    private val saved = listOf(AutoConfig, Solo3TipConfig, LocalizerConfig).map(::ConfigSnapshot)

    @Before
    fun shortWaits() {
        AutoConfig.preloadSettleMs = 0.0
        Solo3TipConfig.pushMs = 50.0
        Solo3TipConfig.feedMs = 60.0
        Solo3TipConfig.tailMs = 20.0
        Solo3TipConfig.shotWaitMs = 100.0
        LocalizerConfig.frozenPoseTicks = Int.MAX_VALUE
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        Events.reset()
        saved.forEach { it.restore() }
    }

    /** Runs [auto], calling [watch] every loop; returns its shots' and pickups' order, a burst named by the half it fed from. */
    private fun run(auto: MatchAuto, alliance: Alliance, watch: (AutoSim) -> Unit = {}): List<String> {
        events.clear()
        val sim = AutoSim(auto, alliance)
        val steps = mutableListOf<String>()
        Events.sink = {
            events += it
            if (it.startsWith("BURST") && "distance=" in it) {
                steps += if (sim.drive.pose.y() > RobotConfig.Field.LENGTH_INCHES / 2) "FED far" else "FED audience"
            }
        }
        CommandHistory.startRecording()
        sim.robot.start()
        sim.call("onStart")
        val startNs = System.nanoTime()
        while (events.none { it.startsWith("AUTO:") } && System.nanoTime() - startNs < 20e9) {
            sim.robot.loop(control = { sim.slide(100.0); sim.call("onLoop"); watch(sim) })
            while (true) {
                val text = CommandHistory.poll()?.text ?: break
                if (text.startsWith("START") && text.endsWith(" push")) steps += text.substringAfter("Collect ").removeSuffix(" push")
            }
            Thread.sleep(2)
        }
        val end = sim.drive.pose
        sim.robot.stop()
        val last = alliance.mirror(Pose(43.5, 9.5, Math.PI))
        assertTrue("didn't finish: $events", "AUTO: complete" in events)
        assertTrue("ended at $end", hypot(end.x() - last.x(), end.y() - last.y()) < 2.0)
        assertTrue("$events", events.none { "FAULT" in it || " not fed" in it })
        return steps
    }

    /** Tip 1 takes one volley (the CELL starts with 3 NECTAR), the next two take two each. */
    @Test
    fun oneVolleyThenTwoFarThenTwoOnTheAudienceSideWithAPickupBetweenEach() = assertEquals(
        listOf(
            "FED audience", "GARDEN", "FED far", "far FLOWER", "FED far",
            "partner line", "FED audience", "red FLOWER", "FED audience",
        ),
        run(RedSolo3TipAuto(), Alliance.RED),
    )

    @Test
    fun blueIsTheSameTurnedRound() = assertEquals(
        listOf(
            "FED far", "GARDEN", "FED audience", "far FLOWER", "FED audience",
            "partner line", "FED far", "red FLOWER", "FED far",
        ),
        run(BlueSolo3TipAuto(), Alliance.BLUE),
    )

    /** On either alliance, half way through the crossing it faces what is 180° on RED, not 0°. */
    @Test
    fun itTurnsClockwiseOnTheWayToTheFarShot() {
        for ((auto, alliance) in listOf(RedSolo3TipAuto() to Alliance.RED, BlueSolo3TipAuto() to Alliance.BLUE)) {
            val turned = mutableListOf<Double>()
            run(auto, alliance) { sim ->
                val red = alliance.mirror(sim.drive.pose)
                if (events.count { "BURST" in it && "distance=" in it } == 1 && red.y() in 60.0..90.0) turned += red.heading()
            }
            assertTrue("$alliance: $turned", turned.isNotEmpty() && turned.all { it in Math.toRadians(100.0)..Math.toRadians(260.0) })
        }
    }

    /** No approach gets to its end: each is given up at the limit, and the auto still finishes. */
    @Test
    fun wallsAndFlowersThatStopItShortOnlyCostTheLimit() {
        Solo3TipConfig.intoMs = 30.0
        assertEquals(9, run(RedSolo3TipAuto(), Alliance.RED).size)
        assertEquals(
            listOf("GARDEN", "far FLOWER", "partner line", "red FLOWER").map { "PATH TIMEOUT: Into $it" },
            events.filter { "TIMEOUT" in it },
        )
    }
}
