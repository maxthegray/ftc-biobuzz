package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Pose
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.limelightvision.LLResult
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import java.net.InetAddress
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.core.logging.TelemetryBag
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.core.sim.deviceProxy
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * The real autos up to their first shot, with the camera unplugged and a flywheel that never spins.
 * In real time, because Ivy's waits use the system clock.
 */
class MatchAutoTest {
    private val saved = listOf(RedAutoConfig, ShotTuningConfig, ThreeTipConfig).map(::ConfigSnapshot)

    @Before
    fun shortWaits() {
        RedAutoConfig.preloadSettleMs = 500.0
        ShotTuningConfig.spinUpTimeoutMs = 1500.0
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

    private fun firstShot(auto: OpModeBase, alliance: Alliance, begin: () -> Unit = { call(auto, "onStart") }): Shot {
        auto.hardwareMap = hardware()
        val robot = Robot(auto.hardwareMap).also { it.alliance = alliance }
        set(auto, "robot", robot)
        set(auto, "telemetryBag", TelemetryBag(emptyList(), 50.0, Clock.SYSTEM))
        call(auto, "configure")
        var shot: String? = null
        robot.init()
        repeat(5) { robot.initTick() }
        Events.sink = { if (it.startsWith("BURST")) shot = shot ?: it }
        robot.start()
        val startNs = System.nanoTime()
        fun ms() = (System.nanoTime() - startNs) / 1e6
        begin()
        while (shot == null && ms() < 8000.0) {
            robot.loop(control = { call(auto, "onLoop") })
            Thread.sleep(5)
        }
        return Shot(shot ?: "no shot", ms()).also { robot.stop() }
    }

    private fun set(auto: OpModeBase, name: String, value: Any) =
        OpModeBase::class.java.getDeclaredField(name).apply { isAccessible = true }.set(auto, value)

    private fun call(auto: OpModeBase, name: String) {
        OpModeBase::class.java.getDeclaredMethod(name).apply { isAccessible = true }.invoke(auto)
    }

    private fun hardware() = FakeHardwareMap().apply {
        with(RobotConfig.Drive) { listOf(FRONT_LEFT_MOTOR, FRONT_RIGHT_MOTOR, BACK_LEFT_MOTOR, BACK_RIGHT_MOTOR) }
            .plus(listOf(RobotConfig.Shooter.MOTOR, RobotConfig.Transfer.MOTOR, RobotConfig.Intake.MOTOR))
            .forEach { put(it, MotorProbe().device) }
        RobotConfig.Turret.SERVOS
            .plus(listOf(RobotConfig.Shooter.HOOD_SERVO, RobotConfig.Transfer.APERTURE_SERVO))
            .plus(listOf(RobotConfig.Flower.LEFT_SERVO, RobotConfig.Flower.RIGHT_SERVO))
            .forEach { put(it, ServoProbe().device) }
        put(RobotConfig.Localization.PINPOINT, pinpoint())
        put(RobotConfig.Vision.LIMELIGHT, UnpluggedLimelight())
    }

    /**
     * Firmware 1, staying wherever it is told it is. The bulk read (18) starts with the status (1: ready)
     * and the loop time (under 2 means no data), and has registers 8 to 10 (x, y, heading) from byte 16.
     */
    private fun pinpoint(): GoBildaPinpointDriver {
        val pose = Array(3) { ByteArray(4) }
        return GoBildaPinpointDriver(
            deviceProxy(I2cDeviceSynchSimple::class.java) { name, args ->
                val register = args.firstOrNull() as? Int
                when {
                    name == "write" && register in 8..10 -> { pose[register!! - 8] = args[1] as ByteArray; null }
                    name != "read" -> null
                    register == 18 -> ByteArray(40).also { out -> out[0] = 1; out[4] = 2; pose.forEachIndexed { i, bytes -> bytes.copyInto(out, 16 + 4 * i) } }
                    else -> ByteArray(args[1] as Int).also { if (register == 2) it[0] = 1 }
                }
            },
            false,
        )
    }

    private class UnpluggedLimelight : Limelight3A(null, "limelight", InetAddress.getLoopbackAddress()) {
        override fun start() {}
        override fun stop() {}
        override fun pipelineSwitch(index: Int) = true
        override fun setPollRateHz(rateHz: Int) {}
        override fun isConnected() = false
        override fun getLatestResult(): LLResult? = null
    }

    private fun assertShootsAnywayAfterSettling(auto: OpModeBase, alliance: Alliance) {
        val shot = firstShot(auto, alliance)
        assertTrue(shot.event, shot.event.startsWith("BURST 1 distance=") && " forced" in shot.event)
        assertTrue("fed after ${shot.atMs} ms", shot.atMs >= RedAutoConfig.preloadSettleMs + ShotTuningConfig.spinUpTimeoutMs)
    }

    @Test
    fun redAutoShootsAPreloadThatIsNeverReady() = assertShootsAnywayAfterSettling(RedAuto(), Alliance.RED)

    @Test
    fun blueAutoShootsAPreloadThatIsNeverReady() = assertShootsAnywayAfterSettling(BlueAuto(), Alliance.BLUE)

    @Test
    fun noFlowerShootsAPreloadThatIsNeverReady() = assertShootsAnywayAfterSettling(RedAutoNoFlower(), Alliance.RED)

    /** No tags means the HIVE has tipped the other way, so there is nothing to shoot at. */
    @Test
    fun redAutoKeepsItsBallsWhenALaterShotSeesNoTags() {
        val auto = RedAuto()
        val shot = firstShot(auto, Alliance.RED) { Scheduler.schedule(auto.shootAt(Pose(48.0, 9.0, Math.PI), "FLOWER")) }
        assertTrue(shot.event, shot.event.startsWith("BURST 1 not fed") && "no goal" in shot.event)
    }

    /** From (48, 9) facing 180° the turret's axis is at (46.98, 9), and the CELL at (58, 57.38). */
    @Test
    fun withoutTheCameraTheMatchAutosMeasureFromTheTurret() {
        listOf(RedAuto(), RedAutoNoFlower()).forEach { auto ->
            assertEquals("distance=49.6", Regex("distance=\\S+").find(firstShot(auto, Alliance.RED).event)?.value)
        }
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
