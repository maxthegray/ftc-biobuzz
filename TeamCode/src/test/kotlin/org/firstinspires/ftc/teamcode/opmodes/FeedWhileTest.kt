package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Scheduler
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.subsystems.TransferConfig
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.junit.After
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class FeedWhileTest {
    private val savedConfig = ConfigSnapshot(TransferConfig)
    private val clock = FakeClock()
    private val motors = RobotConfig.Transfer.MOTORS.map { MotorProbe() }
    private val blocker = ServoProbe()
    private val transfer = TransferSubsystem(clock)
    private var ready = false
    private val gate = feedWhile({ ready }, transfer.feed())

    @Before
    fun setUp() {
        Scheduler.reset()
        transfer.init(
            FakeHardwareMap().apply {
                RobotConfig.Transfer.MOTORS.forEachIndexed { i, name -> put(name, motors[i].device) }
                put(RobotConfig.Transfer.BLOCKER_SERVO, blocker.device)
            },
        )
        Scheduler.schedule(gate)
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun tick(count: Int = 1) = repeat(count) {
        clock.advanceMs(100.0)
        Scheduler.execute()
        transfer.writeHardware()
    }

    private fun feeding() = motors.all { it.power == TransferConfig.feedPower }

    private fun idle() = motors.all { it.power == 0.0 } && blocker.position == TransferConfig.blockerClosedPosition

    @Test
    fun doesNotFeedUntilReady() {
        tick(5)
        assertTrue(idle())
    }

    @Test
    fun feedsOnlyWhileReadyAndResumesWithinOneHold() {
        ready = true
        tick(20)
        assertTrue(feeding())
        ready = false
        tick(3)
        assertTrue(idle())
        ready = true
        tick(20)
        assertTrue(feeding())
        ready = false
        tick(3)
        assertTrue(idle())
        assertTrue(Scheduler.isScheduled(gate))
    }
}
