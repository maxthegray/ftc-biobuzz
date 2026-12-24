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
 * Whole runs of Red Solo Maxxing with the waits cut short: the robot slides along each path, and
 * the camera shows our CELL on its half when it is raised. The flywheel never spins, so every burst that feeds is forced.
 */
class RedSoloMaxxingAutoTest {
    private val saved = listOf(AutoConfig, BurstConfig, ThreeTipConfig, LocalizerConfig).map(::ConfigSnapshot)

    private val auto = RedSoloMaxxingAuto()
    private val at = Array(3) { ByteArray(4) }
    private val steps = mutableListOf<String>()
    private val events = mutableListOf<String>()
    private var fed = 0

    @Before
    fun shortWaits() {
        AutoConfig.preloadSettleMs = 0.0
        AutoConfig.tipCheckMs = 150.0
        AutoConfig.pushMs = 50.0
        BurstConfig.feedMs = 60.0
        AutoConfig.preloadFeedCutMs = 0.0
        BurstConfig.tailMs = 20.0
        BurstConfig.spinUpTimeoutMs = 100.0
        ThreeTipConfig.parkAtMs = 1e6
        ThreeTipConfig.audienceParkAtMs = 1e6
        LocalizerConfig.frozenPoseTicks = Int.MAX_VALUE
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        Events.reset()
        saved.forEach { it.restore() }
    }

    /**
     * Runs the auto. [farUp] is whether the far CELL is raised after that many fed bursts,
     * [cameraOn] whether tags show at all. Fills [steps] with every drive, pickup and burst.
     */
    private fun run(farUp: (Int) -> Boolean, cameraOn: () -> Boolean = { true }, lowered: Boolean = false) {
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
        Events.sink = {
            events += it
            if (it.startsWith("BURST") && "distance=" in it) { fed++; steps += "FED" }
            if (" not fed" in it) steps += "UNFED"
            if (it.startsWith("AUTO:")) over = true
        }
        CommandHistory.startRecording()
        robot.start()
        call("onStart")
        var path: Path? = null
        var gone = 0.0
        val startNs = System.nanoTime()
        while (!over && System.nanoTime() - startNs < 20e9) {
            robot.loop(control = {
                if (drive.follower.following()) {
                    val now = drive.follower.currentPath()
                    if (now !== path) { path = now; gone = 0.0 }
                    gone = minOf(1.0, gone + 0.04)
                    place(now.get(gone))
                }
                val far = drive.pose.y() > RobotConfig.Field.LENGTH_INCHES / 2
                limelight.tags = if (!cameraOn()) emptyList() else tags(far, up = far == farUp(fed), lowered)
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
        robot.stop()
        assertTrue("didn't finish: $steps", over)
        assertTrue("parked at $end", hypot(end.x() - 16.0, end.y() - 106.0) < 2.0)
        assertTrue("faults: $events", events.none { "FAULT" in it })
    }

    /** Two tags of our CELL on that half: 48 in up when raised. A lowered one's show only when asked, 35 in up and looking upright, as from the side. */
    private fun tags(far: Boolean, up: Boolean, lowered: Boolean): List<TagSighting> {
        if (!up && !lowered) return emptyList()
        val z = if (up) 53.96 else 33.74
        return listOf(if (far) 31 else 35, if (far) 32 else 36).mapIndexed { i, id ->
            val centre = CameraPoint(if (i == 0) -2.75 else 2.75, 0.0, z)
            TagSighting(id, centre.txDeg, centre.tyDeg, centre)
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
            .forEach { put(it, MotorProbe().device) }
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
    fun tippedByThePreloadItShootsTheGardenOnTheFarSideThenBothFlowers() {
        run(farUp = { it in 1..2 })
        assertEquals(
            opening + listOf(
                "To far shot", "Shoot GARDEN", "FED",
                "Into far FLOWER", "To far shot", "Shoot first FLOWER", "FED",
                "To red FLOWER", "Into red FLOWER", "To audience shot", "Shoot second FLOWER", "FED", "Park",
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
                "To red FLOWER", "Into red FLOWER", "To far shot", "Shoot first FLOWER", "FED",
                "Into far FLOWER", "To far shot", "Shoot second FLOWER", "FED", "Park",
            ),
            steps,
        )
    }

    /** The GARDEN volley didn't tip it either, and the camera misses that until the look on the far side. */
    @Test
    fun aFarCellThatIsNotUpSendsItBackOnce() {
        run(farUp = { false }, cameraOn = { steps.lastOrNull() != "Into red FLOWER" })
        assertEquals(
            opening + listOf(
                "Shoot GARDEN", "FED",
                "To red FLOWER", "Into red FLOWER", "To far shot", "To audience shot", "Shoot first FLOWER", "FED",
                "To far FLOWER", "Into far FLOWER", "To far shot", "To audience shot", "Shoot second FLOWER", "FED", "Park",
            ),
            steps,
        )
    }

    /** From the side a lowered CELL's tags can pass for upright; their height gives them away. */
    @Test
    fun itNeverShootsAtALoweredCell() {
        run(farUp = { it >= 2 }, lowered = true)
        assertEquals(4, fed)
    }

    @Test
    fun anUnfedBurstSkipsThePickupAndTriesAgain() {
        run(farUp = { it >= 1 }, cameraOn = { steps.lastOrNull() != "Shoot GARDEN" })
        assertEquals(
            opening + listOf("To far shot", "Shoot GARDEN", "UNFED", "Shoot first FLOWER", "FED", "Into far FLOWER", "To far shot", "Shoot second FLOWER", "FED", "Park"),
            steps,
        )
    }

    @Test
    fun theDeadlineParksFromTheAudienceHalf() {
        ThreeTipConfig.audienceParkAtMs = 700.0
        run(farUp = { it >= 1 })
        assertEquals("Park", steps.last())
        assertTrue("$steps", "To far shot" !in steps)
    }

    @Test
    fun theDeadlineParksFromTheFarHalf() {
        ThreeTipConfig.parkAtMs = 0.0
        run(farUp = { it >= 1 })
        assertEquals(opening + listOf("To far shot", "Park"), steps)
    }
}
