package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Scheduler
import com.qualcomm.robotcore.hardware.DcMotor
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotCalibrationConfig
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.calibrationShot
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferConfig
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class ShotCalibrationTest {
    private val savedConfig = ConfigSnapshot(ShotCalibrationConfig)
    private val clock = FakeClock()
    private val flywheel = MotorProbe()
    private val feeder = MotorProbe()
    private val intakeMotor = MotorProbe()
    private val blocker = ServoProbe()
    private val shooter = ShooterSubsystem(clock)
    private val transfer = TransferSubsystem(clock)
    private val intake = IntakeSubsystem()
    private val subsystems = listOf(shooter, transfer, intake)
    private val shot = calibrationShot(clock, shooter, transfer, intake) { Shot(3000.0, 0.15) }

    @Before
    fun setUp() {
        Scheduler.reset()
        ShotCalibrationConfig.openMs = 2000.0
        ShotCalibrationConfig.feedMs = 500.0
        ShotCalibrationConfig.feedTps = 1500.0
        val hardwareMap = FakeHardwareMap().apply {
            put(RobotConfig.Shooter.MOTOR, flywheel.device)
            put(RobotConfig.Shooter.HOOD_SERVO, ServoProbe().device)
            put(RobotConfig.Transfer.MOTOR, feeder.device)
            put(RobotConfig.Transfer.BLOCKER_SERVO, blocker.device)
            put(RobotConfig.Intake.MOTOR, intakeMotor.device)
        }
        subsystems.forEach { it.init(hardwareMap) }
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun run(ms: Int) = repeat(ms / 10) {
        clock.advanceMs(10.0)
        subsystems.forEach { it.periodic() }
        Scheduler.execute()
        subsystems.forEach { it.writeHardware() }
    }

    private fun flywheelAt(rpm: Double) {
        val ticksPerSecond = rpm / 60.0 * RobotConfig.Shooter.TICKS_PER_MOTOR_REV / RobotConfig.Shooter.FLYWHEEL_REVS_PER_MOTOR_REV
        flywheel.velocity = if (RobotConfig.Shooter.ENCODER_REVERSED) -ticksPerSecond else ticksPerSecond
    }

    private fun feeding() = feeder.mode == DcMotor.RunMode.RUN_USING_ENCODER

    private fun assertAllOff() {
        assertFalse(Scheduler.isScheduled(shot))
        assertFalse(feeding())
        assertEquals(0.0, flywheel.power, 0.0)
        assertEquals(0.0, intakeMotor.power, 0.0)
        assertEquals(TransferConfig.blockerClosedPosition, blocker.position, 0.0)
    }

    @Test
    fun feedsForItsTimeOnceAtSpeedThenClosesAfterTheOpenTime() {
        Scheduler.schedule(shot)
        run(500)
        assertEquals(TransferConfig.blockerOpenPosition, blocker.position, 0.0)
        assertTrue(flywheel.power > 0.0)
        assertFalse(feeding())

        flywheelAt(3000.0)
        run(200)
        assertTrue(feeding())
        assertEquals(1500.0, feeder.targetVelocity, 0.0)
        assertTrue(intakeMotor.power > 0.0)

        flywheelAt(2000.0)
        run(200)
        assertTrue("keeps feeding through the RPM dip", feeding())

        run(400)
        assertFalse(feeding())
        assertEquals(0.0, intakeMotor.power, 0.0)
        assertEquals(TransferConfig.blockerOpenPosition, blocker.position, 0.0)
        assertTrue(flywheel.power > 0.0)

        run(800)
        assertAllOff()
    }

    @Test
    fun neverFeedsBelowSpeedAndCanFireAgain() {
        Scheduler.schedule(shot)
        repeat(210) {
            run(10)
            assertFalse(feeding())
        }
        assertAllOff()

        Scheduler.schedule(shot)
        flywheelAt(3000.0)
        run(400)
        assertTrue(feeding())
        Scheduler.cancel(shot)
        run(10)
        assertAllOff()
    }
}
