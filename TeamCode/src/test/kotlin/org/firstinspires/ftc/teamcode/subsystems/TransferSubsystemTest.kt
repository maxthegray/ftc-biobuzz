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
    private val aperture = ServoProbe()
    private var aimed = true
    private val transfer = TransferSubsystem(clock) { aimed }

    private fun hardwareWith(aperture: ServoProbe) = FakeHardwareMap().apply {
        put(RobotConfig.Transfer.MOTOR, motor.device)
        put(RobotConfig.Transfer.APERTURE_SERVO, aperture.device)
    }

    @Before
    fun setUp() {
        Scheduler.reset()
        transfer.init(hardwareWith(aperture))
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
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
    }

    /** The motor stops at once, the aperture a few loops later unless another command opens it. */
    private fun assertEndsSafe() {
        transfer.writeHardware()
        assertEquals(0.0, motor.power, 0.0)
        repeat(2) { transfer.writeHardware() }
        assertSafe()
    }

    @Test
    fun theDefaultHoldsBallsBehindTheClosedAperture() {
        Scheduler.schedule(transfer.defaultCommand!!)
        tick()
        assertSafe()
    }

    @Test
    fun stagingPushesBallsAgainstTheClosedAperture() {
        Scheduler.schedule(transfer.stage())
        tick()
        assertEquals(TransferConfig.stagePower, motor.power, 0.0)
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
    }

    @Test
    fun feedingWaitsForTheApertureToSwingClear() {
        val feed = transfer.feed()
        Scheduler.schedule(feed)
        tick(0.0)
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)

        tick(TransferConfig.apertureTravelMs - 1.0)
        assertFalse(transfer.apertureSettled)
        assertEquals(0.0, motor.power, 0.0)

        tick(1.0)
        assertTrue(transfer.apertureSettled)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)

        Scheduler.cancel(feed)
        assertEndsSafe()
    }

    @Test
    fun closeShutsTheApertureMidFeedToKeepTheRest() {
        var close = false
        Scheduler.schedule(transfer.feed(openNow = true, close = { close }) { !close })
        tick(0.0)
        tick(TransferConfig.apertureTravelMs)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)

        close = true
        tick()
        assertSafe()
    }

    @Test
    fun theApertureShutsMidFeedWhileTheTurretIsOffAndFeedsAgainAfter() {
        Scheduler.schedule(transfer.feed(openNow = true))
        tick()
        tick(TransferConfig.apertureTravelMs)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
        aimed = false
        tick()
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)
        aimed = true
        tick()
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)
        tick(TransferConfig.apertureTravelMs)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun withTheTurretOffByHandOnlyRunningBackwardsOpensTheAperture() {
        aimed = false
        var power = 1.0
        Scheduler.schedule(transfer.manual(power = { power }, open = { true }))
        tick()
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
        power = -1.0
        tick()
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
    }

    @Test
    fun theFeederButtonsNeverWaitForTheAperture() {
        val feed = transfer.feed()
        Scheduler.schedule(feed)
        tick()
        tick(TransferConfig.apertureTravelMs)
        Scheduler.cancel(feed)
        Scheduler.schedule(transfer.manual(power = { 1.0 }, open = { false }))
        tick()
        assertEquals(1.0, motor.power, 0.0)
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
    }

    @Test
    fun openNowSwingsTheApertureBeforeReadyButHoldsTheMotor() {
        var ready = false
        Scheduler.schedule(transfer.feed(openNow = true) { ready })
        tick(0.0)
        tick(TransferConfig.apertureTravelMs)
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)

        ready = true
        tick(0.0)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun aMagDumpOpensOnceReadyAndStaysOpenWhileItPauses() {
        var ready = false
        Scheduler.schedule(transfer.feed { ready })
        tick()
        assertSafe()

        ready = true
        tick(0.0)
        tick(TransferConfig.apertureTravelMs)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)

        ready = false
        tick()
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)

        ready = true
        tick()
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun aDelayedFirstWriteDoesNotConsumeTheApertureTravelTime() {
        transfer.writeHardware()
        Scheduler.schedule(transfer.feed())
        clock.advanceMs(TransferConfig.apertureTravelMs + 50.0)
        Scheduler.execute()
        assertFalse(transfer.apertureSettled)
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)

        transfer.writeHardware()
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)

        tick(TransferConfig.apertureTravelMs - 1.0)
        assertFalse(transfer.apertureSettled)
        assertEquals(0.0, motor.power, 0.0)

        tick(1.0)
        assertTrue(transfer.apertureSettled)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun theTravelTimerStartsAfterTheServoWriteReturns() {
        val slowAperture = ServoProbe { from, to -> if (to != from) clock.advanceMs(TransferConfig.apertureTravelMs) }
        val slowTransfer = TransferSubsystem(clock)
        slowTransfer.init(hardwareWith(slowAperture))
        Scheduler.schedule(slowTransfer.feed())
        Scheduler.execute()
        slowTransfer.writeHardware()
        assertFalse(slowTransfer.apertureSettled)

        clock.advanceMs(TransferConfig.apertureTravelMs - 1.0)
        Scheduler.execute()
        slowTransfer.writeHardware()
        assertEquals(0.0, motor.power, 0.0)

        clock.advanceMs(1.0)
        Scheduler.execute()
        slowTransfer.writeHardware()
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
    }

    @Test
    fun aSecondFeedWaitsForTheApertureAgain() {
        val feed = transfer.feed()
        Scheduler.schedule(feed)
        tick(0.0)
        tick(TransferConfig.apertureTravelMs)
        assertEquals(TransferConfig.feedPower, motor.power, 0.0)
        Scheduler.cancel(feed)
        assertEndsSafe()
        Scheduler.schedule(transfer.feed())
        tick(0.0)
        assertEquals(0.0, motor.power, 0.0)

        tick(TransferConfig.apertureTravelMs - 1.0)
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
    fun faultsAndStopMakeTheTransferSafe() {
        Scheduler.schedule(transfer.feed())
        tick(0.0)
        tick(TransferConfig.apertureTravelMs)
        transfer.onCommandFault()
        transfer.writeHardware()
        assertSafe()

        Scheduler.reset()
        Scheduler.schedule(transfer.reverse())
        tick()
        transfer.stop()
        assertEquals(0.0, motor.power, 0.0)
        assertFalse(transfer.apertureOpen)
    }

    @Test
    fun manualRunsTheMotorAtThePowerWithTheApertureAsAsked() {
        var open = false
        val manual = transfer.manual(power = { -1.0 }, open = { open })
        Scheduler.schedule(manual)
        tick()
        assertEquals(-1.0, motor.power, 0.0)
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
        open = true
        tick()
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
        assertEquals(-1.0, motor.power, 0.0)

        Scheduler.cancel(manual)
        assertEndsSafe()
    }
}
