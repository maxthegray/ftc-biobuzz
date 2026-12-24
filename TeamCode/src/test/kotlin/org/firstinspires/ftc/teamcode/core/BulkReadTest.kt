package org.firstinspires.ftc.teamcode.core

import com.qualcomm.robotcore.hardware.HardwareMap
import java.io.File
import org.firstinspires.ftc.teamcode.core.logging.WpiLog
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.junit.Assert.assertEquals
import org.junit.Test

class BulkReadTest {
    private val clock = FakeClock()
    private val robot = Robot(HardwareMap(null, null), clock)
    private val order = mutableListOf<String>()

    private fun hubTaking(label: String, ms: Double) = BulkRead(label) {
        order += label
        clock.advanceMs(ms)
    }

    @Test
    fun eachHubIsReadOncePerLoopBeforeTheSubsystemsAndTimedOnItsOwn() {
        val subsystem = robot.register(object : SubsystemBase("Arm") {
            override fun periodic() {
                order += name
                clock.advanceMs(0.5)
            }
        })
        robot.init()
        robot.bulkReads = listOf(hubTaking("control", 2.0), hubTaking("expansion2", 3.0))
        robot.start()
        robot.loop()

        assertEquals(listOf("control", "expansion2", "Arm"), order)
        assertEquals(listOf(2_000_000L, 3_000_000L), robot.bulkReads.map { it.nanos })
        assertEquals(500_000L, subsystem.periodicNanos)
        assertEquals(5_500_000L, robot.profile[LoopPhase.PERIODIC])
    }

    @Test
    fun aFailedBulkReadLeavesTheLoopRunning() {
        val subsystem = robot.register(object : SubsystemBase("Arm") {
            override fun periodic() { order += name }
        })
        robot.init()
        robot.bulkReads = listOf(BulkRead("control") { error("hub lost") }, hubTaking("expansion2", 3.0))
        robot.start()
        robot.loop()

        assertEquals(listOf("expansion2", subsystem.name), order)
    }

    @Test
    fun theFlightRecorderLogsEachHubsBulkRead() {
        val logDir = File.createTempFile("bulk-read-logs", "").also {
            it.delete()
            it.mkdirs()
        }
        try {
            robot.enableFlightRecorder("BulkReadTest", { null }, { null }, directory = logDir)
            robot.init()
            robot.bulkReads = listOf(hubTaking("control", 2.0), hubTaking("expansion2", 11.0))
            robot.start()
            repeat(2) { robot.loop() }
            robot.stop()

            val log = WpiLog.read(logDir.listFiles { f -> f.extension == "wpilog" }!!.single())
            assertEquals(listOf(2_000_000L, 2_000_000L), log.longs("loop/bulkRead/controlNanos").map { it.second })
            assertEquals(listOf(11_000_000L, 11_000_000L), log.longs("loop/bulkRead/expansion2Nanos").map { it.second })
        } finally {
            logDir.deleteRecursively()
        }
    }
}
