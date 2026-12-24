package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.limelightvision.LLResult
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import java.net.InetAddress
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.CommandHistory
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.core.logging.TelemetryBag
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.core.sim.deviceProxy
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerConfig
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem
import org.firstinspires.ftc.teamcode.vision.CameraPoint
import org.firstinspires.ftc.teamcode.vision.TagSighting
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * Whole runs of Red Solo Maxxing with the waits cut short: the robot slides along each path, and the
 * camera shows our CELL on its half, raised or lowered. The HIVE tips [TIP_MS] after what tipped it.
 * The flywheel never spins, so every burst that feeds is forced.
 */
class RedSoloMaxxingAutoTest {
    private val saved = listOf(AutoConfig, BurstConfig, RedSoloConfig, LocalizerConfig).map(::ConfigSnapshot)

    private val auto = RedSoloMaxxingAuto()
    private val at = Array(3) { ByteArray(4) }
    private val steps = mutableListOf<String>()
    private val events = mutableListOf<String>()
    private var fed = 0
    private val wheels = List(4) { MotorProbe() }

    @Before
    fun shortWaits() {
        AutoConfig.preloadSettleMs = 0.0
        AutoConfig.tipCheckMs = 150.0
        AutoConfig.pushMs = 50.0
        BurstConfig.feedMs = 60.0
        AutoConfig.preloadFeedCutMs = 0.0
        BurstConfig.tailMs = 20.0
        BurstConfig.spinUpTimeoutMs = 100.0
        RedSoloConfig.sightingMs = 15.0
        RedSoloConfig.tipMs = 2 * TIP_MS
        RedSoloConfig.lookMs = 100.0
        LocalizerConfig.frozenPoseTicks = Int.MAX_VALUE
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        Events.reset()
        saved.forEach { it.restore() }
    }

    private fun last(step: String) = steps.lastOrNull() == step

    /** The HIVE's side that the auto named as it left with each load, or as it looked again. */
    private fun plans() = events.filter { it.startsWith("HIVE TIP") && " to the " in it }.map { it.removePrefix("HIVE TIP: ") }

    /**
     * Runs the auto. [farUp] is whether the far CELL is raised after that many fed bursts,
     * [cameraOn] whether tags show at all, [lowered] whether a lowered CELL's do, and
     * [upright] whether those look upright. Fills [steps] with every drive, pickup and burst,
     * and fails if one feeds at a lowered CELL. Unless it [givesUp] or is stopped at [stopWhen], both
     * FLOWERS must be collected, each with nothing aboard, and shot.
     */
    private fun run(farUp: (Int) -> Boolean, cameraOn: () -> Boolean = { true }, lowered: Boolean = true, upright: () -> Boolean = { false }, givesUp: Boolean = false, stopWhen: () -> Boolean = { false }) {
        auto.hardwareMap = hardware()
        val robot = Robot(auto.hardwareMap).also { it.alliance = Alliance.RED }
        set("robot", robot)
        set("telemetryBag", TelemetryBag(emptyList(), 50.0, Clock.SYSTEM))
        call("configure")
        val drive = part("drive") as MecanumDriveSubsystem
        val limelight = part("limelight") as LimelightSubsystem
        robot.init()
        repeat(5) { robot.initTick() }
        var over = false
        var farIsUp = false
        var steadyNs = System.nanoTime()
        var wrongShots = 0
        Events.sink = {
            events += it
            if (it.startsWith("BURST") && "distance=" in it) {
                if ((drive.pose.y() > RobotConfig.Field.LENGTH_INCHES / 2) != farIsUp) wrongShots++
                fed++
                steps += "FED"
            }
            if (" not fed" in it) steps += "UNFED"
            if (it.startsWith("AUTO:")) over = true
        }
        CommandHistory.startRecording()
        robot.start()
        call("onStart")
        var path: Path? = null
        var pathNs = 0L
        val startNs = System.nanoTime()
        while (!over && !stopWhen() && System.nanoTime() - startNs < 20e9) {
            robot.loop(control = {
                if (drive.follower.following()) {
                    val now = drive.follower.currentPath()
                    if (now !== path) { path = now; pathNs = System.nanoTime() }
                    place(now.get(minOf(1.0, (System.nanoTime() - pathNs) / 1e6 / PATH_MS)))
                }
                val far = drive.pose.y() > RobotConfig.Field.LENGTH_INCHES / 2
                val now = System.nanoTime()
                if (farUp(fed) == farIsUp) steadyNs = now
                if ((now - steadyNs) / 1e6 >= TIP_MS) farIsUp = !farIsUp
                limelight.tags = if (!cameraOn()) emptyList() else tags(far, up = far == farIsUp, lowered, upright())
                call("onLoop")
            })
            while (true) {
                val text = CommandHistory.poll()?.text ?: break
                if (!text.startsWith("START")) continue
                val name = text.substringAfter(' ').substringAfter(' ')
                if (name.startsWith("To ") || name.startsWith("Into ") && !name.endsWith("push") || name.startsWith("Shoot ") || name == "Park") steps += name
            }
            Thread.sleep(2)
        }
        val end = drive.pose
        val stoppedEarly = stopWhen()
        robot.stop()
        assertTrue("still driving after the stop", wheels.all { it.power == 0.0 })
        if (stoppedEarly) return
        assertTrue("didn't finish: $steps", over)
        assertTrue("parked at $end", hypot(end.x() - 16.0, end.y() - 106.0) < 2.0)
        assertEquals("fed at a lowered CELL: $steps", 0, wrongShots)
        assertTrue("faults: $events", events.none { "FAULT" in it })
        assertEquals("Park", steps.last())
        if (givesUp) return
        val balls = steps.filter { it.startsWith("Into ") || it == "FED" }
        assertEquals("$steps", setOf("Into far FLOWER", "Into red FLOWER"), balls.filter { it != "FED" }.toSet())
        assertEquals("$steps", listOf("FED", "FED", "FLOWER", "FED", "FLOWER", "FED"), balls.map { it.takeLast(6).trim() })
    }

    /** Two tags of our CELL on that half: 48 in up when raised, 35 and upside down when lowered, or [upright] as some are from the side. */
    private fun tags(far: Boolean, up: Boolean, lowered: Boolean, upright: Boolean): List<TagSighting> {
        if (!up && !lowered) return emptyList()
        val z = if (up) 53.96 else 33.74
        return listOf(if (far) 31 else 35, if (far) 32 else 36).mapIndexed { i, id ->
            val centre = CameraPoint(if (i == 0) -2.75 else 2.75, 0.0, z)
            TagSighting(id, centre.txDeg, centre.tyDeg, centre, if (up || upright) -45.0 else 135.0)
        }
    }

    private fun place(pose: Pose) {
        listOf(pose.x() * 25.4, pose.y() * 25.4, pose.heading()).forEachIndexed { i, v ->
            ByteBuffer.wrap(at[i]).order(ByteOrder.LITTLE_ENDIAN).putFloat(v.toFloat())
        }
    }

    private fun set(name: String, value: Any) =
        OpModeBase::class.java.getDeclaredField(name).apply { isAccessible = true }.set(auto, value)

    private fun call(name: String) {
        OpModeBase::class.java.getDeclaredMethod(name).apply { isAccessible = true }.invoke(auto)
    }

    private fun part(name: String): Any =
        MatchAuto::class.java.getDeclaredField(name).apply { isAccessible = true }.get(auto)

    private fun hardware() = FakeHardwareMap().apply {
        with(RobotConfig.Drive) { listOf(FRONT_LEFT_MOTOR, FRONT_RIGHT_MOTOR, BACK_LEFT_MOTOR, BACK_RIGHT_MOTOR) }
            .plus(listOf(RobotConfig.Shooter.MOTOR, RobotConfig.Transfer.MOTOR, RobotConfig.Intake.MOTOR))
            .forEachIndexed { i, name -> put(name, (wheels.getOrNull(i) ?: MotorProbe()).device) }
        RobotConfig.Turret.SERVOS
            .plus(listOf(RobotConfig.Shooter.HOOD_SERVO, RobotConfig.Transfer.APERTURE_SERVO))
            .plus(listOf(RobotConfig.Flower.LEFT_SERVO, RobotConfig.Flower.RIGHT_SERVO))
            .forEach { put(it, ServoProbe().device) }
        put(RobotConfig.Localization.PINPOINT, pinpoint())
        put(RobotConfig.Vision.LIMELIGHT, IdleLimelight())
    }

    /** As in [MatchAutoTest], but [place] can move it. */
    private fun pinpoint() = GoBildaPinpointDriver(
        deviceProxy(I2cDeviceSynchSimple::class.java) { name, args ->
            val register = args.firstOrNull() as? Int
            when {
                name == "write" && register in 8..10 -> { (args[1] as ByteArray).copyInto(at[register!! - 8]); null }
                name != "read" -> null
                register == 18 -> ByteArray(40).also { out -> out[0] = 1; out[4] = 2; at.forEachIndexed { i, bytes -> bytes.copyInto(out, 16 + 4 * i) } }
                else -> ByteArray(args[1] as Int).also { if (register == 2) it[0] = 1 }
            }
        },
        false,
    )

    private class IdleLimelight : Limelight3A(null, "limelight", InetAddress.getLoopbackAddress()) {
        override fun start() {}
        override fun stop() {}
        override fun pipelineSwitch(index: Int) = true
        override fun setPollRateHz(rateHz: Int) {}
        override fun isConnected() = true
        override fun getLatestResult(): LLResult? = null
    }

    private val opening = listOf("Shoot preload", "FED", "To tip check")

    @Test
    fun aFarGardenShotThatDoesNotTipItIsFollowedByTheFarFlowerThere() {
        run(farUp = { it in 1..2 })
        assertEquals(
            opening + listOf(
                "To far shot", "Shoot GARDEN", "FED",
                "Into far FLOWER", "To far shot", "Shoot far FLOWER", "FED",
                "To red FLOWER", "Into red FLOWER", "To audience shot", "Shoot red FLOWER", "FED", "Park",
            ),
            steps,
        )
        assertEquals(listOf("far CELL up, GARDEN to the far side", "far CELL up, far FLOWER to the far side", "audience CELL up, red FLOWER to the audience side"), plans())
    }

    /** Too early to say the GARDEN shot didn't tip it, it still leaves the FLOWER at once: the shot spot is where it looks. */
    @Test
    fun atTheFarFlowerItDoesNotStandToLookWhenTheFarCellWasUp() {
        RedSoloConfig.tipMs = 400.0
        RedSoloConfig.lookMs = 5000.0
        AutoConfig.tipCheckMs = 1000.0
        run(farUp = { it in 1..2 })
        assertEquals("not sure, far FLOWER to the far side", plans()[1])
        assertEquals(listOf("Into far FLOWER", "To far shot", "Shoot far FLOWER", "FED"), steps.drop(6).take(4))
    }

    /** The far FLOWER's balls leave straight for the audience side. */
    @Test
    fun whenEveryShotTipsItEachLoadGoesStraightToTheOtherSide() {
        run(farUp = { it % 2 == 1 })
        assertEquals(
            opening + listOf(
                "To far shot", "Shoot GARDEN", "FED",
                "Into far FLOWER", "To audience shot", "Shoot far FLOWER", "FED",
                "To red FLOWER", "Into red FLOWER", "To far shot", "Shoot red FLOWER", "FED", "Park",
            ),
            steps,
        )
    }

    @Test
    fun notTippedItShootsTheGardenThereThenTheRedFlowerAndTheFarOne() {
        run(farUp = { it >= 2 })
        assertEquals(
            opening + listOf(
                "Shoot GARDEN", "FED",
                "To red FLOWER", "Into red FLOWER", "To far shot", "Shoot red FLOWER", "FED",
                "Into far FLOWER", "To far shot", "Shoot far FLOWER", "FED", "Park",
            ),
            steps,
        )
    }

    @Test
    fun aGardenShotThatMissesBringsTheRedFlowerBackToTheAudienceSide() {
        run(farUp = { it >= 3 })
        assertEquals(
            opening + listOf(
                "Shoot GARDEN", "FED",
                "To red FLOWER", "Into red FLOWER", "To audience shot", "Shoot red FLOWER", "FED",
                "To far FLOWER", "Into far FLOWER", "To far shot", "Shoot far FLOWER", "FED", "Park",
            ),
            steps,
        )
    }

    /** No volley tips it here: a partner does, while the robot is at the red FLOWER. */
    @Test
    fun aPartnerTippingItDuringAPickupSendsTheLoadAcross() {
        run(farUp = { "Into red FLOWER" in steps })
        assertEquals(listOf("To red FLOWER", "Into red FLOWER", "To far shot", "Shoot red FLOWER", "FED"), steps.drop(5).take(5))
        assertEquals("far CELL up, red FLOWER to the far side", plans().first())
    }

    @Test
    fun aPartnerTippingItDuringTheCrossingSendsItBack() {
        run(farUp = { it >= 2 && "To far shot" !in steps })
        assertEquals(
            listOf("To red FLOWER", "Into red FLOWER", "To far shot", "To audience shot", "Shoot red FLOWER", "FED"),
            steps.drop(5).take(6),
        )
        assertEquals(listOf("far CELL up, red FLOWER to the far side", "audience CELL up, red FLOWER to the audience side"), plans().take(2))
    }

    /**
     * The GARDEN shot misses. The tags show right after it, too soon to say it didn't tip, then not
     * until the robot is back: neither that sighting nor losing them decides anything.
     */
    @Test
    fun aDropoutAfterABurstIsNotATip() {
        run(farUp = { it >= 3 }, cameraOn = { fed != 2 || last("FED") || last("To audience shot") || last("Shoot red FLOWER") })
        assertEquals(listOf("To red FLOWER", "Into red FLOWER", "To audience shot", "Shoot red FLOWER", "FED"), steps.drop(5).take(5))
        assertEquals("not sure, red FLOWER to the audience side", plans().first())
    }

    /** Unseen lowered CELLs, and the tip missed at the FLOWER: the far side is tried, once, without a sighting. */
    @Test
    fun aCellThatIsNotUpOnArrivalSendsItToTheOtherSide() {
        run(farUp = { it >= 2 }, cameraOn = { !last("Into red FLOWER") }, lowered = false)
        assertEquals(
            listOf("To red FLOWER", "Into red FLOWER", "To audience shot", "To far shot", "Shoot red FLOWER", "FED"),
            steps.drop(5).take(6),
        )
    }

    /** It keeps the GARDEN balls and collects nothing on top of them. */
    @Test
    fun seeingNothingItCrossesOnceAndThenParksWithTheBalls() {
        run(farUp = { it >= 1 }, cameraOn = { false }, givesUp = true)
        assertEquals(opening + listOf("To far shot", "To audience shot", "Park"), steps)
        assertTrue("$events", events.any { "gave up on GARDEN after 4 tries" in it })
    }

    /** As the Driver Station does at 30 s, wherever the robot is. */
    @Test
    fun stoppedDuringADriveItStandsStill() = run(farUp = { it >= 1 }, stopWhen = { last("To far shot") && wheels.any { it.power != 0.0 } })

    /** From the side a lowered CELL's tags can pass for upright; their height gives them away. */
    @Test
    fun uprightLookingTagsOfALoweredCellDoNotFoolIt() {
        run(farUp = { it >= 2 }, upright = { fed >= 2 })
        assertEquals(listOf("To red FLOWER", "Into red FLOWER", "To far shot", "Shoot red FLOWER", "FED"), steps.drop(5).take(5))
    }

    @Test
    fun anUnfedBurstSkipsThePickupAndTriesAgain() {
        run(farUp = { it >= 1 }, cameraOn = { !last("Shoot GARDEN") || "UNFED" in steps })
        assertEquals(
            opening + listOf("To far shot", "Shoot GARDEN", "UNFED", "Shoot GARDEN", "FED", "Into far FLOWER", "To far shot", "Shoot far FLOWER", "FED"),
            steps.take(12),
        )
    }

    /** The HIVE tips away during the burst, so the balls stay in and follow it. */
    @Test
    fun anUnfedBurstFollowsTheHiveToTheOtherSide() {
        run(farUp = { it >= 1 && "Shoot GARDEN" !in steps })
        assertEquals(opening + listOf("To far shot", "Shoot GARDEN", "UNFED", "To audience shot", "Shoot GARDEN", "FED"), steps.take(9))
    }

    private companion object {
        const val TIP_MS = 60.0

        /** Every path takes this long, enough for a tip on the way. */
        const val PATH_MS = 100.0
    }
}
