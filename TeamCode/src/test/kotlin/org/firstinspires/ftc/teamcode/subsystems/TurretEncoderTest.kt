package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.CRServoProbe
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class TurretEncoderTest {
    private val clock = FakeClock()
    private val encoder = MotorProbe()

    private fun turret(encoderName: String?, reversed: Boolean = false): TurretSubsystem {
        val hardwareMap = FakeHardwareMap()
        RobotConfig.Turret.SERVOS.forEach { hardwareMap.put(it, CRServoProbe().device) }
        hardwareMap.put("enc", encoder.device)
        return TurretSubsystem(clock, encoderName = encoderName, encoderReversed = reversed).also { it.init(hardwareMap) }
    }

    @Test
    fun noEncoderMeansNoAngle() {
        assertNull(RobotConfig.Turret.ENCODER)
        val t = turret(RobotConfig.Turret.ENCODER)
        t.periodic()
        clock.advanceMs(500.0)
        t.periodic()
        assertNull(t.angleRad)
        assertEquals(0.0, t.stillForMs, 0.0)
    }

    @Test
    fun ticksBecomeRadians() {
        assertEquals(8192.0, RobotConfig.Turret.ENCODER_TICKS_PER_TURRET_REV, 0.0)
        val t = turret("enc")
        t.periodic()
        assertEquals(0.0, t.angleRad!!, 1e-12)
        encoder.position = 2048
        t.periodic()
        assertEquals(Math.PI / 2, t.angleRad!!, 1e-12)

        encoder.position = 0
        val r = turret("enc", reversed = true)
        r.periodic()
        encoder.position = 2048
        r.periodic()
        assertEquals(-Math.PI / 2, r.angleRad!!, 1e-12)
    }

    @Test
    fun theAngleIsZeroWhereverTheTurretStarts() {
        encoder.position = 5000
        val t = turret("enc")
        t.periodic()
        assertEquals(0.0, t.angleRad!!, 1e-12)
    }

    @Test
    fun stillTimerResetsOnMotion() {
        val t = turret("enc")
        t.periodic()
        clock.advanceMs(200.0)
        encoder.position = 5
        t.periodic()
        assertEquals(200.0, t.stillForMs, 1e-6)
        clock.advanceMs(100.0)
        encoder.position = 20
        t.periodic()
        assertEquals(0.0, t.stillForMs, 1e-6)
        clock.advanceMs(300.0)
        t.periodic()
        assertEquals(300.0, t.stillForMs, 1e-6)
    }
}
