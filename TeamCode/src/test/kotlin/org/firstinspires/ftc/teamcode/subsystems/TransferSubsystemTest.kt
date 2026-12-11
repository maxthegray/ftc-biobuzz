package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.behaviors.EndCondition
import com.qualcomm.robotcore.hardware.DcMotor
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class TransferSubsystemTest {
    private val savedConfig = ConfigSnapshot(TransferConfig)
    private val clock = FakeClock()
    private val motor = MotorProbe()
    private val blocker = ServoProbe()
    private val transfer = TransferSubsystem(clock)

    private fun hardwareWith(blocker: ServoProbe) = FakeHardwareMap().apply {
        put(RobotConfig.Transfer.MOTOR, motor.device)
        put(RobotConfig.Transfer.BLOCKER_SERVO, blocker.device)
    }

    @Before
    fun setUp() {
        Scheduler.reset()
        transfer.init(hardwareWith(blocker))
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun tick(ms: Double = 20.0) {
        clock.advanceMs(ms)
        Scheduler.execute()
        transfer.writeHardware()
    }

    private fun assertSafe() {
        assertEquals(0.0, motor.power, 0.0)
        assertEquals(TransferConfig.blockerClosedPosition, blocker.position, 0.0)
    }

    @Test
    fun theDefaultHoldsBallsBehindTheClosedBlocker() {
        Scheduler.schedule(transfer.defaultCommand!!)
        tick()
        assertSafe()
    }

    @Test
    fun stagingPushesBallsAgainstTheClosedBlocker() {
        Scheduler.schedule(transfer.stage())
        tick()
        assertEquals(TransferConfig.stagePower, motor.power, 0.0)
        assertEquals(TransferConfig.blockerClosedPosition, blocker.position, 0.0)
    }

    @Test
    fun feedingWaitsForTheBlockerToSwingClear() {
        val feed = transfer.feed()
        Scheduler.schedule(feed)
        tick(0.0)
        assertEquals(TransferConfig.blockerOpenPosition, blocker.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)

        tick(TransferConfig.blockerTravelMs - 1.0)
        assertFalse(transfer.blockerSettled)
        assertEquals(0.0, motor.power, 0.0)

        tick(1.0)
        assertTrue(transfer.blockerSettled)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)

        Scheduler.cancel(feed)
        transfer.writeHardware()
        assertSafe()
    }

    @Test
    fun aMagDumpOpensOnceReadyAndStaysOpenWhileItPauses() {
        var ready = false
        Scheduler.schedule(transfer.feed { ready })
        tick()
        assertSafe()

        ready = true
        tick(0.0)
        tick(TransferConfig.blockerTravelMs)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)

        ready = false
        tick()
        assertEquals(TransferConfig.blockerOpenPosition, blocker.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)

        ready = true
        tick()
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun aDelayedFirstWriteDoesNotConsumeTheBlockerTravelTime() {
        transfer.writeHardware()
        Scheduler.schedule(transfer.feed())
        clock.advanceMs(TransferConfig.blockerTravelMs + 50.0)
        Scheduler.execute()
        assertFalse(transfer.blockerSettled)
        assertEquals(TransferConfig.blockerClosedPosition, blocker.position, 0.0)

        transfer.writeHardware()
        assertEquals(TransferConfig.blockerOpenPosition, blocker.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)

        tick(TransferConfig.blockerTravelMs - 1.0)
        assertFalse(transfer.blockerSettled)
        assertEquals(0.0, motor.power, 0.0)

        tick(1.0)
        assertTrue(transfer.blockerSettled)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun theTravelTimerStartsAfterTheServoWriteReturns() {
        val slowBlocker = ServoProbe { from, to -> if (to != from) clock.advanceMs(TransferConfig.blockerTravelMs) }
        val slowTransfer = TransferSubsystem(clock)
        slowTransfer.init(hardwareWith(slowBlocker))
        Scheduler.schedule(slowTransfer.feed())
        Scheduler.execute()
        slowTransfer.writeHardware()
        assertFalse(slowTransfer.blockerSettled)

        clock.advanceMs(TransferConfig.blockerTravelMs - 1.0)
        Scheduler.execute()
        slowTransfer.writeHardware()
        assertEquals(0.0, motor.power, 0.0)

        clock.advanceMs(1.0)
        Scheduler.execute()
        slowTransfer.writeHardware()
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun aSecondFeedWaitsForTheBlockerAgain() {
        val feed = transfer.feed()
        Scheduler.schedule(feed)
        tick(0.0)
        tick(TransferConfig.blockerTravelMs)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
        Scheduler.cancel(feed)
        Scheduler.schedule(transfer.feed())
        tick(0.0)
        assertEquals(0.0, motor.power, 0.0)

        tick(TransferConfig.blockerTravelMs - 1.0)
        assertEquals(0.0, motor.power, 0.0)
        tick(1.0)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun anEndWithoutAStartLeavesTheRunningCommandAlone() {
        val stage = transfer.stage()
        Scheduler.schedule(stage)
        tick()
        transfer.feed().end(EndCondition.INTERRUPTED)
        tick()
        assertEquals(TransferConfig.stagePower, motor.power, 0.0)
    }

    @Test
    fun openAndFeedOpensAtOnceAndRunsAtTheVelocityOnlyWhileAsked() {
        var run = false
        val feed = transfer.openAndFeed({ run }) { 1500.0 }
        Scheduler.schedule(feed)
        tick(0.0)
        tick(TransferConfig.blockerTravelMs)
        assertEquals(TransferConfig.blockerOpenPosition, blocker.position, 0.0)
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode)

        run = true
        tick()
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, motor.mode)
        assertEquals(1500.0, motor.targetVelocity, 0.0)

        Scheduler.cancel(feed)
        transfer.writeHardware()
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode)
        assertSafe()
    }

    @Test
    fun stopEndsAVelocityFeed() {
        Scheduler.schedule(transfer.openAndFeed({ true }) { 1500.0 })
        tick(0.0)
        tick(TransferConfig.blockerTravelMs)
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, motor.mode)
        transfer.stop()
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode)
        assertEquals(0.0, motor.power, 0.0)
    }

    @Test
    fun faultsAndStopMakeTheTransferSafe() {
        Scheduler.schedule(transfer.feed())
        tick(0.0)
        tick(TransferConfig.blockerTravelMs)
        transfer.onCommandFault()
        transfer.writeHardware()
        assertSafe()

        Scheduler.reset()
        Scheduler.schedule(transfer.reverse())
        tick()
        transfer.stop()
        assertEquals(0.0, motor.power, 0.0)
        assertFalse(transfer.blockerOpen)
    }

    @Test
    fun manualRunsTheMotorAtAVelocityWithTheBlockerAsAsked() {
        var open = false
        val manual = transfer.manual(tps = { -500.0 }, open = { open })
        Scheduler.schedule(manual)
        tick()
        assertEquals(-500.0, motor.targetVelocity, 0.0)
        assertEquals(TransferConfig.blockerClosedPosition, blocker.position, 0.0)
        open = true
        tick()
        assertEquals(TransferConfig.blockerOpenPosition, blocker.position, 0.0)
        assertEquals(-500.0, motor.targetVelocity, 0.0)

        Scheduler.cancel(manual)
        transfer.writeHardware()
        assertSafe()
    }
}
