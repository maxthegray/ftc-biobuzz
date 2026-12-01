package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.CRServoProbe
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.vision.GoalSighting
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class TurretTrackingTest {
    private val savedConfig = ConfigSnapshot(TurretConfig)
    private val clock = FakeClock()
    private val servos = RobotConfig.Turret.SERVOS.map { CRServoProbe() }
    private val turret = TurretSubsystem(clock)
    private val tracker = TurretTracker()

    private var tx: Double? = null
    private var frame = 1L
    private var turnRate = 0.0
    private var stick = 0.0
    private var overrideHeld = false

    @Before
    fun setUp() {
        Scheduler.reset()
        TurretConfig.kP = 0.02
        TurretConfig.kI = 0.0
        TurretConfig.kD = 0.0
        TurretConfig.kS = 0.03
        TurretConfig.maxTurretDegPerS = 300.0
        TurretConfig.maxPower = 0.5
        TurretConfig.onTargetDeg = 1.5
        TurretConfig.onTargetMs = 100.0
        TurretConfig.manualPower = 0.4
        TurretConfig.manualExponent = 1.0
        TurretConfig.manualDeadband = 0.1
        val hardwareMap = FakeHardwareMap()
        RobotConfig.Turret.SERVOS.forEachIndexed { i, name -> hardwareMap.put(name, servos[i].device) }
        turret.init(hardwareMap)
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun tick(ms: Double = 20.0) {
        clock.advanceMs(ms)
        Scheduler.execute()
        turret.writeHardware()
    }

    private fun track() = Scheduler.schedule(
        turret.track(
            goal = { tx?.let { GoalSighting(listOf(34), it, 10.0) } },
            frameNanos = { frame },
            robotTurnRate = { turnRate },
            manual = { stick },
            override = { overrideHeld },
        ),
    )

    @Test
    fun theCameraIgnoresTheStickWhileItSeesTheGoal() {
        tx = 10.0
        stick = 0.5
        track()
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertEquals(-(0.02 * 10.0 + 0.03), turret.power, 1e-9)
    }

    @Test
    fun theStickSteersUntilTheCameraSeesTheGoal() {
        stick = 0.5
        track()
        tick()
        assertEquals(AimMode.MANUAL, turret.aimMode)
        tx = 10.0
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
    }

    @Test
    fun theStickIsCurved() {
        TurretConfig.manualExponent = 2.0
        stick = -0.5
        track()
        tick()
        assertEquals(-0.25 * 0.4, turret.power, 1e-9)
    }

    @Test
    fun theOverrideLetsTheStickBeatTheCamera() {
        tx = 0.0
        stick = 0.5
        overrideHeld = true
        track()
        tick()
        assertEquals(AimMode.MANUAL, turret.aimMode)
        assertEquals(0.2, turret.power, 1e-9)
        tick(200.0)
        assertFalse(turret.onTarget)
    }

    @Test
    fun aCentredStickHandsTheTurretBackToTheCamera() {
        tx = 10.0
        stick = 0.5
        overrideHeld = true
        track()
        tick()
        stick = 0.05
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertEquals(-(0.02 * 10.0 + 0.03), turret.power, 1e-9)
    }

    @Test
    fun withNoGoalOnlyTheTurnFeedforwardRuns() {
        turnRate = Math.toRadians(150.0)
        track()
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
        assertEquals(-0.5, turret.power, 1e-9)
        assertEquals(-0.5, turret.turnTerm, 1e-9)
    }

    @Test
    fun theTurnFeedforwardAddsToTheStick() {
        stick = 0.5
        turnRate = Math.toRadians(150.0)
        track()
        tick()
        assertEquals(0.2 - 0.5, turret.power, 1e-9)
    }

    private fun sighting(tx: Double, vararg ids: Int = intArrayOf(34), centred: Boolean = false) =
        GoalSighting(ids.toList(), tx, 10.0, centred)

    @Test
    fun aGoalToTheRightTurnsTheTurretClockwise() {
        assertEquals(-(0.02 * 10.0 + 0.03), tracker.update(sighting(10.0), 1L, 0.0), 1e-9)
        assertEquals(0.02 * 10.0 + 0.03, tracker.update(sighting(-10.0), 2L, 0.0), 1e-9)
    }

    @Test
    fun theTurretCounterRotatesAgainstTheRobotsTurn() {
        val robotTurningLeft = Math.toRadians(150.0)
        assertEquals(-150.0 / 300.0, tracker.update(sighting(0.0), 1L, robotTurningLeft), 1e-9)
    }

    @Test
    fun noBreakawayPowerInsideTheOnTargetBand() {
        assertEquals(-0.02, tracker.update(sighting(1.0), 1L, 0.0), 1e-9)
    }

    @Test
    fun powerIsCappedAtMaxPower() {
        assertEquals(-0.5, tracker.update(sighting(60.0), 1L, 0.0), 1e-9)
    }

    @Test
    fun theDerivativeIsMeasuredBetweenFramesNotLoops() {
        TurretConfig.kP = 0.0
        TurretConfig.kS = 0.0
        TurretConfig.kD = 0.01
        tracker.update(sighting(10.0), 0L, 0.0)
        val afterNewFrame = tracker.update(sighting(8.0), 100_000_000L, 0.0)
        assertEquals(0.2, afterNewFrame, 1e-9)
        assertEquals(afterNewFrame, tracker.update(sighting(8.0), 100_000_000L, 0.0), 1e-9)
    }

    @Test
    fun aChangeInVisibleTagsIsNotMotion() {
        TurretConfig.kP = 0.0
        TurretConfig.kS = 0.0
        TurretConfig.kD = 0.01
        tracker.update(sighting(10.0, 34, 35), 0L, 0.0)
        assertEquals(0.0, tracker.update(sighting(6.0, 34), 100_000_000L, 0.0), 1e-9)
        assertEquals(0.0, tracker.update(sighting(4.0, 34, centred = true), 200_000_000L, 0.0), 1e-9)
        assertEquals(0.2, tracker.update(sighting(2.0, 34, centred = true), 300_000_000L, 0.0), 1e-9)
    }

    @Test
    fun theIntegralBuildsPerFrameAndIsCapped() {
        TurretConfig.kP = 0.0
        TurretConfig.kS = 0.0
        TurretConfig.kI = 0.1
        assertEquals(0.0, tracker.update(sighting(2.0), 0L, 0.0), 1e-9)
        assertEquals(-0.1 * 2.0 * 0.5, tracker.update(sighting(2.0), 500_000_000L, 0.0), 1e-9)
        assertEquals(-0.1 * 2.0 * 0.5, tracker.update(sighting(2.0), 500_000_000L, 0.0), 1e-9)
        assertEquals(-0.1 * 2.0 * 1.0, tracker.update(sighting(2.0), 1_000_000_000L, 0.0), 1e-9)
        assertEquals(-0.5, tracker.update(sighting(2.0), 60_000_000_000L, 0.0), 1e-9)
        assertEquals(0.1 * 2.0 * 0.5 - 0.5, tracker.update(sighting(-2.0), 60_500_000_000L, 0.0), 1e-9)
    }

    @Test
    fun theTermsAddUpToThePower() {
        TurretConfig.kI = 0.05
        TurretConfig.kD = 0.002
        tracker.update(sighting(10.0), 0L, 0.1)
        val power = tracker.update(sighting(8.0), 100_000_000L, 0.1)
        assertEquals(power, tracker.pTerm + tracker.iTerm + tracker.dTerm + tracker.turnTerm + tracker.kSTerm, 1e-9)
        assertEquals(-0.16, tracker.pTerm, 1e-9)
        assertEquals(-0.05 * 0.8, tracker.iTerm, 1e-9)
        assertEquals(0.04, tracker.dTerm, 1e-9)
        assertEquals(-0.03, tracker.kSTerm, 1e-9)
    }

    @Test
    fun losingTheGoalStopsTheTurretAndStartsFresh() {
        TurretConfig.kP = 0.0
        TurretConfig.kS = 0.0
        TurretConfig.kD = 0.01
        tracker.update(sighting(10.0), 0L, 0.0)
        tracker.update(sighting(8.0), 100_000_000L, 0.0)
        assertEquals(0.0, tracker.update(null, 200_000_000L, Math.toRadians(150.0)), 0.0)
        assertEquals(0.0, tracker.update(sighting(2.0), 300_000_000L, 0.0), 1e-9)
    }

    @Test
    fun trackingDrivesEveryServoAndStopsWhenInterrupted() {
        tx = 10.0
        track()
        tick()
        servos.forEach { assertEquals(-0.23, it.power, 1e-9) }
        Scheduler.schedule(turret.manual { 0.0 })
        tick()
        servos.forEach { assertEquals(0.0, it.power, 0.0) }
    }

    @Test
    fun onTargetNeedsTheGoalHeldInsideTheBand() {
        tx = 1.0
        track()
        tick()
        assertFalse(turret.onTarget)
        tick(TurretConfig.onTargetMs)
        assertTrue(turret.onTarget)

        tx = 3.0
        frame++
        tick()
        assertFalse(turret.onTarget)

        tx = null
        tick()
        assertFalse(turret.onTarget)
        assertTrue(turret.goalTxDeg.isNaN())
        servos.forEach { assertEquals(0.0, it.power, 0.0) }
    }

    @Test
    fun faultsAndStopZeroTheServos() {
        tx = 20.0
        track()
        tick()
        turret.onCommandFault()
        turret.writeHardware()
        servos.forEach { assertEquals(0.0, it.power, 0.0) }

        Scheduler.reset()
        Scheduler.schedule(turret.manual { 1.0 })
        tick()
        turret.stop()
        servos.forEach { assertEquals(0.0, it.power, 0.0) }
    }
}
