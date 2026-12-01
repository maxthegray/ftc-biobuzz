package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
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
    private val servos = RobotConfig.Turret.SERVOS.map { ServoProbe() }
    private val turret = TurretSubsystem(clock, travel = -100.0..100.0)

    private var tx: Double? = null
    private var captureNs = 0L
    private var headingDeg = 0.0
    private var stick = 0.0
    private var overrideHeld = false

    @Before
    fun setUp() {
        Scheduler.reset()
        TurretConfig.forwardPosition = 0.5
        TurretConfig.degPerPosition = 500.0
        TurretConfig.secondServoTrim = 0.01
        TurretConfig.maxTurretDegPerS = 400.0
        TurretConfig.servoLagMs = 100.0
        TurretConfig.cameraSmoothingMs = 0.0
        TurretConfig.cameraDeadbandDeg = 0.5
        TurretConfig.onTargetDeg = 1.5
        TurretConfig.onTargetMs = 100.0
        TurretConfig.manualDegPerS = 200.0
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
        turret.periodic()
        Scheduler.execute()
        turret.writeHardware()
    }

    /** A new camera frame whose image was taken [ageMs] ago. */
    private fun frame(txDeg: Double, ageMs: Double = 0.0) {
        tx = txDeg
        captureNs = clock.nanos() - (ageMs * 1e6).toLong()
    }

    private fun track() = Scheduler.schedule(
        turret.track(
            goal = { tx?.let { GoalSighting(listOf(34), it, 10.0) } },
            captureNanos = { captureNs },
            robotHeading = { Math.toRadians(headingDeg) },
            manual = { stick },
            override = { overrideHeld },
        ),
    )

    @Test
    fun theCameraPointsTheTurretAtTheGoal() {
        track()
        tick()
        frame(10.0)
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertEquals(-10.0, turret.targetDeg, 1e-9)
        assertEquals(0.5 - 10.0 / 500.0, servos[0].position, 1e-9)
        assertEquals(0.5 + 0.01 - 10.0 / 500.0, servos[1].position, 1e-9)
    }

    @Test
    fun framesTakenBeforeTheServosReactDontPushItFurther() {
        track()
        tick()
        frame(-20.0)
        tick()
        assertEquals(20.0, turret.targetDeg, 1e-9)

        // For 100 ms the servos haven't moved, so the camera still sees the goal 20° left.
        repeat(4) {
            frame(-20.0)
            tick()
            assertEquals(20.0, turret.targetDeg, 1e-9)
        }
        assertEquals(0.0, turret.angleDeg, 1e-9)

        repeat(10) { tick() }
        assertEquals(20.0, turret.angleDeg, 1e-9)
        frame(0.0)
        tick()
        assertEquals(20.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun theTargetGlidesToTheGoal() {
        TurretConfig.cameraSmoothingMs = 40.0
        track()
        tick()
        frame(-20.0)
        tick()
        val first = 20.0 * (1 - kotlin.math.exp(-20.0 / 40.0))
        assertEquals(first, turret.targetDeg, 1e-9)
        frame(-20.0)
        tick()
        assertEquals(first + (20.0 - first) * (1 - kotlin.math.exp(-20.0 / 40.0)), turret.targetDeg, 1e-9)
    }

    @Test
    fun aMovingGoalIsFollowedThroughTheDeadband() {
        TurretConfig.cameraDeadbandDeg = 1.0
        TurretConfig.goalStillDegPerS = 4.0
        TurretConfig.servoLagMs = 0.0
        TurretConfig.maxTurretDegPerS = 10000.0
        track()
        tick()
        // The goal drifts 0.4° per 20 ms frame (20°/s): every step is under the deadband.
        var goal = 0.0
        repeat(40) {
            goal += 0.4
            frame(-(goal - turret.angleDeg))
            tick()
        }
        assertTrue(turret.goalRateDegPerS > 15.0)
        assertEquals(goal, turret.targetDeg, 0.5)
    }

    @Test
    fun aTinyErrorIsLeftAlone() {
        track()
        tick()
        frame(0.3)
        tick()
        assertEquals(0.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun theRobotsTurnSinceTheImageIsTakenOff() {
        track()
        tick()
        frame(0.0)
        tick()
        repeat(5) {
            headingDeg += 6.0
            tick()
        }
        assertEquals(-30.0, turret.targetDeg, 1e-6)
    }

    @Test
    fun aLateFrameIsPlacedWhereTheRobotPointedThen() {
        TurretConfig.servoLagMs = 0.0
        track()
        tick()
        repeat(5) {
            headingDeg += 4.0
            tick()
        }
        // Taken 40 ms ago, two loops back: the robot was at 12° and the turret,
        // a loop behind its -8° command, at -4°, the goal dead ahead. The robot
        // is at 20° now, so the goal is at -4° - 8° = -12°.
        frame(0.0, ageMs = 40.0)
        tick()
        assertEquals(-12.0, turret.goalAngleDeg, 1e-6)
        assertEquals(-12.0, turret.targetDeg, 1e-6)
    }

    @Test
    fun withNoGoalTheTurretKeepsItsFieldDirection() {
        track()
        tick()
        headingDeg = 15.0
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
        assertEquals(-15.0, turret.targetDeg, 1e-6)
    }

    @Test
    fun theHeadingWrapsAroundWithoutAJump() {
        headingDeg = 350.0
        track()
        tick()
        headingDeg = 370.0 - 360.0
        tick()
        assertEquals(-20.0, turret.targetDeg, 1e-6)
    }

    @Test
    fun theStickTurnsTheTurretWithNoGoal() {
        track()
        tick()
        stick = 0.5
        tick(100.0)
        assertEquals(AimMode.MANUAL, turret.aimMode)
        assertEquals(0.5 * 200.0 * 0.1, turret.targetDeg, 1e-9)
    }

    @Test
    fun theCameraIgnoresTheStickUnlessOverridden() {
        track()
        tick()
        frame(10.0)
        stick = 1.0
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)

        overrideHeld = true
        tick()
        assertEquals(AimMode.MANUAL, turret.aimMode)
    }

    @Test
    fun aimingStopsAtTheTravelLimit() {
        track()
        tick()
        frame(-150.0)
        tick()
        assertEquals(100.0, turret.targetDeg, 1e-9)
        repeat(30) { tick() }
        assertFalse(turret.onTarget)
    }

    @Test
    fun onTargetWaitsForTheTurretToArriveAndSettle() {
        track()
        tick()
        frame(-40.0)
        tick()
        // The servos react 100 ms late and take 100 ms to turn 40°; then 100 ms on target.
        repeat(10) { tick() }
        assertFalse(turret.onTarget)
        repeat(10) { tick() }
        assertTrue(turret.onTarget)
    }

    @Test
    fun stoppingKeepsTheAngleButDropsTheGoal() {
        val command = turret.track(
            goal = { GoalSighting(listOf(34), 10.0, 10.0) },
            captureNanos = { 1L },
            robotHeading = { 0.0 },
        )
        Scheduler.schedule(command)
        tick()
        Scheduler.cancel(command)
        tick()
        assertEquals(AimMode.NONE, turret.aimMode)
        assertEquals(-10.0, turret.targetDeg, 1e-9)
        assertFalse(turret.onTarget)
        assertTrue(turret.goalTxDeg.isNaN())
    }
}
