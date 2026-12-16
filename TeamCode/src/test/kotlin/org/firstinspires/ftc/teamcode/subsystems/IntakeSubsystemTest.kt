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
    fun manualRunsAtThePowerAskedUntilInterrupted() {
        var power = 1.0
        val manual = intake.manual { power }
        Scheduler.schedule(manual)
        tick()
        assertEquals(1.0, motor.power, 0.0)
        power = -1.0
        tick()
        assertEquals(-1.0, motor.power, 0.0)

        Scheduler.cancel(manual)
        intake.writeHardware()
        assertEquals(0.0, motor.power, 0.0)
    }
}
