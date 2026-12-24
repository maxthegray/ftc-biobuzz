package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.algorithm.Foresight
import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Scheduler
import com.pedropathing.revhub.drivetrains.Mecanum
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import java.io.File
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.WpiLog
import org.firstinspires.ftc.teamcode.core.sim.deviceProxy
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.TeleopInput
import org.firstinspires.ftc.teamcode.subsystems.PedroDriveFixture
import org.firstinspires.ftc.teamcode.subsystems.testForesightConfig
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class TimedPinpointLocalizerTest {
    private var readMs = 0L
    private val hardwareMap = PedroDriveFixture().hardwareMap.apply {
        put(
            RobotConfig.Localization.PINPOINT,
            GoBildaPinpointDriver(deviceProxy(I2cDeviceSynchSimple::class.java) { name, args ->
                if (name != "read") return@deviceProxy null
                Thread.sleep(readMs)
                // Firmware 1, which reads without a checksum.
                ByteArray(args[1] as Int).also { if (args[0] == 2) it[0] = 1 }
            }, false),
        )
    }
    private val localizer = TimedPinpointLocalizer(hardwareMap, Constants.localizerConfig)

    @Test
    fun theReadTimeIsTheI2cReadsAndIsReplacedEachUpdate() {
        readMs = 20
        localizer.update()
        assertTrue("${localizer.readNanos()}", localizer.readNanos() >= 20_000_000L)
        readMs = 0
        localizer.update()
        assertTrue("${localizer.readNanos()}", localizer.readNanos() < 20_000_000L)
    }

    @Test
    fun theDriveLogsTheReadInsideItsWriteAndZeroOnceTheFallbackStopsReading() {
        val logDir = File.createTempFile("pinpoint-logs", "").also {
            it.delete()
            it.mkdirs()
        }
        try {
            val robot = Robot(hardwareMap)
            robot.logEveryLoop = true
            val follower = Follower(localizer, Mecanum(hardwareMap, Constants.drivetrainConfig), Foresight(testForesightConfig()))
            val drive = robot.register(MecanumDriveSubsystem(follower))
            robot.enableFlightRecorder("PinpointTest", { null }, { null }, directory = logDir)
            robot.init()
            robot.start()
            readMs = 15
            robot.loop()
            Scheduler.schedule(drive.robotCentricFallbackCommand { TeleopInput(0.0, 0.0, 0.0) })
            robot.loop()
            robot.stop()

            val log = WpiLog.read(logDir.listFiles { f -> f.extension == "wpilog" }!!.single())
            val reads = log.longs("Drive/loop/pinpointNanos").map { it.second }
            val writes = log.longs("Drive/loop/writeHardwareNanos").map { it.second }
            assertEquals(2, reads.size)
            assertTrue("$reads in $writes", reads[0] in 15_000_000L..writes[0])
            assertEquals(0L, reads[1])
        } finally {
            logDir.deleteRecursively()
        }
    }
}
