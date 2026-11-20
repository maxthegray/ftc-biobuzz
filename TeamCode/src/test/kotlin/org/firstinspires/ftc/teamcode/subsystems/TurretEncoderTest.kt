package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.CRServoProbe
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class TurretEncoderTest {
    private val savedConfig = ConfigSnapshot(TurretConfig)
    private val clock = FakeClock()
    private val encoder = MotorProbe()

    @Before
    fun setUp() {
        Scheduler.reset()
        TurretZero.clear()
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        TurretZero.clear()
        savedConfig.restore()
    }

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
        encoder.position = 2048
        val t = turret("enc")
        t.periodic()
        assertEquals(Math.PI / 2, t.angleRad!!, 1e-12)

        val r = turret("enc", reversed = true)
        r.periodic()
        assertEquals(-Math.PI / 2, r.angleRad!!, 1e-12)
    }

    @Test
    fun zeroIsCountZeroSoAutosAngleCarriesIntoTeleop() {
        encoder.position = 2048
        val auto = turret("enc")
        auto.periodic()
        assertEquals(Math.PI / 2, auto.angleRad!!, 1e-12)

        val teleop = turret("enc")
        teleop.periodic()
        assertEquals(Math.PI / 2, teleop.angleRad!!, 1e-12)
    }

    @Test
    fun zeroHereLastsIntoTheNextOpMode() {
        encoder.position = 1000
        val t = turret("enc")
        t.periodic()
        Scheduler.schedule(t.zeroHere())
        Scheduler.execute()
        t.periodic()
        assertEquals(0.0, t.angleRad!!, 1e-12)

        encoder.position = 1000 + 2048
        val next = turret("enc")
        next.periodic()
        assertEquals(Math.PI / 2, next.angleRad!!, 1e-12)
    }

    @Test
    fun aCountJumpLosesTheAngleUntilZeroed() {
        encoder.position = 3000
        val t = turret("enc")
        t.periodic()
        encoder.position = 0
        t.periodic()
        assertNull(t.angleRad)
        assertTrue(t.angleLost)

        assertNull(turret("enc").also { it.periodic() }.angleRad)

        Scheduler.schedule(t.zeroHere())
        Scheduler.execute()
        t.periodic()
        assertFalse(t.angleLost)
        assertEquals(0.0, t.angleRad!!, 1e-12)
    }

    @Test
    fun manualPowerStopsAtTheTravelLimitAndEasesBeforeIt() {
        TurretConfig.slowZoneDeg = 20.0
        val t = TurretSubsystem(clock, encoderName = "enc", travel = Math.toRadians(-180.0)..Math.toRadians(180.0))
        val hardwareMap = FakeHardwareMap()
        RobotConfig.Turret.SERVOS.forEach { hardwareMap.put(it, CRServoProbe().device) }
        hardwareMap.put("enc", encoder.device)
        t.init(hardwareMap)
        var request = 0.4
        Scheduler.schedule(t.manual { request })

        encoder.position = ticksFor(170.0)
        t.periodic()
        Scheduler.execute()
        assertEquals(0.2, t.power, 1e-3)

        encoder.position = ticksFor(181.0)
        t.periodic()
        Scheduler.execute()
        assertEquals(0.0, t.power, 1e-12)

        request = -0.4
        Scheduler.execute()
        assertEquals(-0.4, t.power, 1e-12)
    }

    private fun ticksFor(deg: Double) = (deg / 360.0 * RobotConfig.Turret.ENCODER_TICKS_PER_TURRET_REV).toInt()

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
