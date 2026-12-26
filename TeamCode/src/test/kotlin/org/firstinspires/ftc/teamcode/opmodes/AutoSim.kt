package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.limelightvision.LLResult
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import java.net.InetAddress
import java.nio.ByteBuffer
import java.nio.ByteOrder
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.TelemetryBag
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.core.sim.deviceProxy
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem

/**
 * A real auto, configured and through init on fake hardware: the robot is wherever it was last told
 * or [place]d, and the flywheel never spins. In real time, because Ivy's waits use the system clock.
 */
internal class AutoSim(private val auto: OpModeBase, alliance: Alliance, private val cameraPlugged: Boolean = true) {
    val wheels = List(4) { MotorProbe() }
    private val at = Array(3) { ByteArray(4) }
    private var path: Path? = null
    private var pathNs = 0L

    val robot: Robot

    init {
        auto.hardwareMap = hardware()
        robot = Robot(auto.hardwareMap).also { it.alliance = alliance }
        set("robot", robot)
        set("telemetryBag", TelemetryBag(emptyList(), 50.0, Clock.SYSTEM))
        call("configure")
        robot.init()
        repeat(5) { robot.initTick() }
    }

    val drive get() = part("drive") as MecanumDriveSubsystem

    fun call(name: String) {
        OpModeBase::class.java.getDeclaredMethod(name).apply { isAccessible = true }.invoke(auto)
    }

    fun part(name: String): Any =
        MatchAuto::class.java.getDeclaredField(name).apply { isAccessible = true }.get(auto)

    /** Slides the robot along the path it follows, each taking [pathMs]. */
    fun slide(pathMs: Double) {
        if (!drive.follower.following()) return
        val now = drive.follower.currentPath()
        if (now !== path) { path = now; pathNs = System.nanoTime() }
        place(now.get(minOf(1.0, (System.nanoTime() - pathNs) / 1e6 / pathMs)))
    }

    private fun place(pose: Pose) {
        listOf(pose.x() * 25.4, pose.y() * 25.4, pose.heading()).forEachIndexed { i, v ->
            ByteBuffer.wrap(at[i]).order(ByteOrder.LITTLE_ENDIAN).putFloat(v.toFloat())
        }
    }

    private fun set(name: String, value: Any) =
        OpModeBase::class.java.getDeclaredField(name).apply { isAccessible = true }.set(auto, value)

    private fun hardware() = FakeHardwareMap().apply {
        with(RobotConfig.Drive) { listOf(FRONT_LEFT_MOTOR, FRONT_RIGHT_MOTOR, BACK_LEFT_MOTOR, BACK_RIGHT_MOTOR) }
            .plus(listOf(RobotConfig.Shooter.MOTOR, RobotConfig.Transfer.MOTOR, RobotConfig.Intake.MOTOR))
            .forEachIndexed { i, name -> put(name, (wheels.getOrNull(i) ?: MotorProbe()).device) }
        RobotConfig.Turret.SERVOS
            .plus(listOf(RobotConfig.Shooter.HOOD_SERVO, RobotConfig.Transfer.APERTURE_SERVO))
            .plus(listOf(RobotConfig.Flower.LEFT_SERVO, RobotConfig.Flower.RIGHT_SERVO))
            .forEach { put(it, ServoProbe().device) }
        put(RobotConfig.Localization.PINPOINT, pinpoint())
        put(RobotConfig.Vision.LIMELIGHT, IdleLimelight(cameraPlugged))
    }

    /**
     * Firmware 1, staying wherever it is told it is. The bulk read (18) starts with the status (1: ready)
     * and the loop time (under 2 means no data), and has registers 8 to 10 (x, y, heading) from byte 16.
     */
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

    private class IdleLimelight(private val plugged: Boolean) : Limelight3A(null, "limelight", InetAddress.getLoopbackAddress()) {
        override fun start() {}
        override fun stop() {}
        override fun pipelineSwitch(index: Int) = true
        override fun setPollRateHz(rateHz: Int) {}
        override fun isConnected() = plugged
        override fun getLatestResult(): LLResult? = null
    }
}
