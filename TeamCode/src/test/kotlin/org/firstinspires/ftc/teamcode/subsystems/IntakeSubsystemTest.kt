package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import com.qualcomm.robotcore.hardware.DcMotor
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Before
import org.junit.Test

class IntakeSubsystemTest {
    private val savedConfig = ConfigSnapshot(IntakeConfig)
    private val motor = MotorProbe()
    private val intake = IntakeSubsystem()

    @Before
    fun setUp() {
        Scheduler.reset()
        val hardwareMap = FakeHardwareMap()
        hardwareMap.put(RobotConfig.Intake.MOTOR, motor.device)
        intake.init(hardwareMap)
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun tick() {
        Scheduler.execute()
        intake.writeHardware()
    }

    @Test
    fun collectAndEjectDriveTheMotorAndStopWhenInterrupted() {
        val collect = intake.collect()
        Scheduler.schedule(collect)
        tick()
        assertEquals(IntakeConfig.collectPower, motor.power, 0.0)

        Scheduler.schedule(intake.eject())
        tick()
        assertEquals(IntakeConfig.ejectPower, motor.power, 0.0)

        Scheduler.reset()
        Scheduler.schedule(collect)
        Scheduler.cancel(collect)
        intake.writeHardware()
        assertEquals(0.0, motor.power, 0.0)
    }

    @Test
    fun faultsAndStopZeroTheMotor() {
        Scheduler.schedule(intake.collect())
        tick()
        intake.onCommandFault()
        intake.writeHardware()
        assertEquals(0.0, motor.power, 0.0)

        Scheduler.reset()
        Scheduler.schedule(intake.collect())
        tick()
        intake.stop()
        assertEquals(0.0, motor.power, 0.0)
    }

    @Test
    fun spinAtHoldsAVelocityUntilInterrupted() {
        val spin = intake.spinAt { 800.0 }
        Scheduler.schedule(spin)
        tick()
        assertEquals(800.0, motor.targetVelocity, 0.0)
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, motor.mode)
        motor.velocity = 750.0
        intake.periodic()
        assertEquals(750.0, intake.velocityTps, 0.0)

        Scheduler.cancel(spin)
        intake.writeHardware()
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode)
        assertEquals(0.0, motor.power, 0.0)

        Scheduler.schedule(intake.spinAt { -300.0 })
        tick()
        assertEquals(-300.0, motor.targetVelocity, 0.0)
        Scheduler.schedule(intake.collect())
        tick()
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode)
        assertEquals(IntakeConfig.collectPower, motor.power, 0.0)
    }
}
