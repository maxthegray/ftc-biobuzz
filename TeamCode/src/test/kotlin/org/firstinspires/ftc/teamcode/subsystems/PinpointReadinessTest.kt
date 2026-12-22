package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.math.Pose
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import java.nio.ByteBuffer
import java.nio.ByteOrder
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.deviceProxy
import org.junit.Assert.*
import org.junit.Test

class PinpointReadinessTest {
    /** [autoPolicy]: separate status-fault callback, as the autos pass it. [firmware] 3 and up, as the robot has, can check its reads (CRC8). */
    private class Harness(autoPolicy: Boolean = false, firmware: Int = 3) {
        val hardware = PedroDriveFixture()
        val clock = FakeClock()
        var deviceStatusBits = 0
        var failReads = false
        var emptyReads = false
        var xMm = 0f
        val pinpoint = GoBildaPinpointDriver(deviceProxy(I2cDeviceSynchSimple::class.java) { name, args ->
            if (name == "read") {
                check(!failReads) { "I2C unavailable" }
                val bytes = ByteBuffer.allocate(args[1] as Int).order(ByteOrder.LITTLE_ENDIAN)
                val length = when (args[0] as Int) {
                    2 -> { bytes.putInt(firmware); 4 }
                    18 -> { bytes.putInt(deviceStatusBits); bytes.putInt(1000); bytes.putFloat(16, xMm); 40 }
                    else -> error("Unexpected Pinpoint register ${args[0]}")
                }
                if (firmware >= 3 && bytes.capacity() > length) bytes.put(length, crc8(bytes.array().copyOf(length)))
                if (emptyReads) ByteArray(bytes.capacity()) else bytes.array()
            } else null
        }, false)
        var faults = 0
        var statusFaults = 0
        val localizer = if (autoPolicy) {
            LocalizerSubsystem(hardware.follower, clock, onFault = { faults++ }, onStatusFault = { statusFaults++ })
        } else {
            LocalizerSubsystem(hardware.follower, clock, onFault = { faults++ }, onStatusFault = { faults++ })
        }
        val robot = Robot(hardware.hardwareMap, clock)

        init {
            hardware.hardwareMap.put(RobotConfig.Localization.PINPOINT, pinpoint)
            hardware.localizer.onRead = { pinpoint.update() }
            robot.register(hardware.drive)
            robot.register(localizer)
            robot.init()
            hardware.clearWrites()
        }

        fun initTick(ms: Double = 20.0) {
            clock.advanceMs(ms)
            robot.initTick()
        }
    }

    /** A failed I2C read comes back as all zeros: pose (0, 0, 0), NOT_READY (log 20261220-134955). */
    @Test
    fun anAllZeroReadKeepsThePoseAndIsNotAFault() {
        val h = Harness()
        h.deviceStatusBits = 1
        h.xMm = 1000f
        h.initTick()
        assertTrue(h.localizer.ready)
        h.robot.start()
        h.emptyReads = true
        h.clock.advanceMs(20.0)
        h.robot.loop()
        assertEquals(1000.0, h.pinpoint.getPosX(DistanceUnit.MM), 0.01)
        h.emptyReads = false
        h.xMm = 1010f
        repeat(2) {
            h.clock.advanceMs(20.0)
            h.robot.loop()
        }
        assertEquals(1010.0, h.pinpoint.getPosX(DistanceUnit.MM), 0.01)
        assertNull(h.localizer.statusFault)
        assertTrue(h.localizer.ready)
        assertEquals(0, h.faults)
    }

    @Test
    fun oldFirmwareWithoutChecksStillReads() {
        val h = Harness(firmware = 2)
        h.deviceStatusBits = 1
        h.xMm = 1000f
        h.initTick()
        h.robot.start()
        repeat(3) {
            h.clock.advanceMs(20.0)
            h.robot.loop()
        }
        assertTrue(h.localizer.ready)
        assertEquals(1000.0, h.pinpoint.getPosX(DistanceUnit.MM), 0.01)
        assertEquals(0, h.faults)
    }

    @Test
    fun aPinpointThatStaysSilentIsStillAFault() {
        val h = Harness()
        h.deviceStatusBits = 1
        h.initTick()
        h.robot.start()
        h.emptyReads = true
        repeat(7) {
            h.clock.advanceMs(20.0)
            h.robot.loop()
        }
        assertTrue(h.localizer.statusFault!!.contains("FAULT_BAD_READ"))
        assertEquals(1, h.faults)
    }

    @Test
    fun freshSdkStatusIsRefreshedBeforeTheWatchdogJudgesIt() {
        val h = Harness()
        h.deviceStatusBits = 1 // The device is ready; the SDK cache is still NOT_READY.
        assertEquals(DeviceStatus.NOT_READY, h.pinpoint.deviceStatus)
        assertFalse(h.localizer.ready)

        h.initTick()

        assertEquals(DeviceStatus.READY, h.pinpoint.deviceStatus)
        assertTrue(h.localizer.ready)
        assertNull(h.localizer.fault)
        assertEquals(1, h.hardware.localizer.reads)
        assertTrue(h.hardware.motors.all { it.writes.isEmpty() })
    }

    @Test
    fun calibrationIsAllowedDuringInitButDoesNotDeclareReadiness() {
        val h = Harness()
        h.initTick()
        assertFalse(h.localizer.ready)
        assertNull(h.localizer.fault)
        h.deviceStatusBits = 2
        h.initTick(100.0)
        assertFalse(h.localizer.ready)
        assertNull(h.localizer.fault)
        assertTrue(h.localizer.health().contains("waiting"))

        h.deviceStatusBits = 1
        h.initTick(100.0)
        assertTrue(h.localizer.ready)
        assertEquals(0, h.faults)
        assertTrue(h.hardware.motors.all { it.writes.isEmpty() })
    }

    @Test
    fun startupTimeoutUsesElapsedTimeAndLatchesOnce() {
        val h = Harness()
        h.deviceStatusBits = 2
        h.initTick(4999.0)
        assertNull(h.localizer.fault)
        h.initTick(1.0)
        assertTrue(h.localizer.statusFault!!.contains("timed out"))
        h.deviceStatusBits = 1
        h.initTick()
        assertFalse(h.localizer.ready)
        assertEquals(1, h.faults)
    }

    @Test
    fun missingPodsTripImmediatelyEvenDuringStartupGrace() {
        val h = Harness()
        h.deviceStatusBits = 12
        h.initTick()
        assertTrue(h.localizer.statusFault!!.contains("FAULT_NO_PODS_DETECTED"))
        assertFalse(h.localizer.ready)
        assertEquals(1, h.faults)
    }

    @Test
    fun startingBeforeReadyDoesNotReceiveAnActiveRunGracePeriod() {
        val h = Harness()
        h.deviceStatusBits = 2
        h.initTick()
        assertFalse(h.localizer.ready)
        assertNull(h.localizer.fault)
        h.robot.start()
        h.localizer.periodic()
        assertTrue(h.localizer.statusFault!!.contains("CALIBRATING"))
    }

    @Test
    fun losingReadyDuringInitIsAFaultInsteadOfRestartingTheGracePeriod() {
        val h = Harness()
        h.deviceStatusBits = 1
        h.initTick()
        h.deviceStatusBits = 0
        h.initTick()
        assertTrue(h.localizer.statusFault!!.contains("NOT_READY"))
    }

    @Test
    fun oneBadReadIsNotAFault() {
        val h = Harness()
        h.deviceStatusBits = 1
        h.initTick()
        h.deviceStatusBits = 32
        h.initTick()
        h.deviceStatusBits = 1
        h.initTick()
        assertTrue(h.localizer.ready)
        assertNull(h.localizer.fault)

        h.robot.start()
        h.clock.advanceMs(20.0)
        h.deviceStatusBits = 32
        h.robot.loop()
        h.deviceStatusBits = 1
        h.clock.advanceMs(20.0)
        h.robot.loop()
        assertNull(h.localizer.fault)
        assertEquals(0, h.faults)
    }

    @Test
    fun aRunOfBadReadsIsAFaultEvenBetweenStatusChecks() {
        val h = Harness()
        h.deviceStatusBits = 1
        h.initTick()
        h.robot.start()
        h.deviceStatusBits = 32
        // Each tick judges the status the previous tick's update read; the first still sees READY.
        repeat(5) {
            h.robot.loop()
            h.clock.advanceMs(20.0)
        }
        assertNull(h.localizer.statusFault)
        h.robot.loop()
        assertTrue(h.localizer.statusFault!!.contains("FAULT_BAD_READ"))
        assertEquals(1, h.faults)
    }

    @Test
    fun aStatusFaultLeavesThePoseChecksRunning() {
        val h = Harness(autoPolicy = true)
        h.deviceStatusBits = 1
        h.initTick()
        h.robot.start()
        h.deviceStatusBits = 12
        repeat(2) {
            h.clock.advanceMs(20.0)
            h.robot.loop()
        }
        assertTrue(h.localizer.statusFault!!.contains("FAULT_NO_PODS_DETECTED"))
        assertNull(h.localizer.fault)
        assertEquals(0, h.faults)
        assertEquals(1, h.statusFaults)

        h.hardware.localizer.measuredPose = Pose(Double.NaN, 0.0, 0.0)
        repeat(2) {
            h.clock.advanceMs(20.0)
            h.robot.loop()
        }
        assertTrue(h.localizer.fault!!.contains("non-finite"))
        assertEquals(1, h.faults)
        assertEquals(1, h.statusFaults)
    }

    @Test
    fun initReadFailureIsVisibleAndDoesNotWriteMotorPower() {
        val h = Harness()
        h.failReads = true
        h.initTick()
        assertTrue(h.localizer.fault!!.contains("I2C unavailable"))
        assertFalse(h.localizer.ready)
        assertTrue(h.hardware.motors.all { it.writes.isEmpty() })
    }

    @Test
    fun activeLoopUsesOnlyTheDriveUpdateToRefreshTheSensor() {
        val h = Harness()
        h.deviceStatusBits = 1
        h.initTick()
        h.robot.start()
        h.clock.advanceMs(20.0)
        h.robot.loop()
        assertEquals(2, h.hardware.localizer.reads)
        assertNull(h.localizer.fault)
    }

    private companion object {
        /** The checksum the Pinpoint appends to a read (goBILDA's driver: start 0x90, polynomial 0x31). */
        fun crc8(bytes: ByteArray): Byte = bytes.fold(0x90) { start, b ->
            (0 until 8).fold(start xor (b.toInt() and 0xff)) { crc, _ ->
                (if (crc and 0x80 != 0) (crc shl 1) xor 0x31 else crc shl 1) and 0xff
            }
        }.toByte()
    }
}
