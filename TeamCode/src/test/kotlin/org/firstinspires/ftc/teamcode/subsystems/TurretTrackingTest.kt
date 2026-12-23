package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.math.Velocity
import kotlin.math.atan2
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
    private val turret = TurretSubsystem(clock, travel = { -100.0..100.0 }, servoPositions = 0.0..1.0)

    private var tx: Double? = null
    private var captureNs = 0L
    private var headingDeg = 0.0
    private var velocity: Velocity? = Velocity.zero()
    private var distanceIn: Double? = null
    private var stick = 0.0
    private var overrideHeld = false
    private var odometryDeg = Double.NaN
    private var remembering = false

    @Before
    fun setUp() {
        Scheduler.reset()
        TurretConfig.forwardPosition = 0.5
        TurretConfig.degPerPosition = 500.0
        TurretConfig.maxTurretDegPerS = 400.0
        TurretConfig.servoLagMs = 100.0
        TurretConfig.cameraDeadbandDeg = 0.5
        TurretConfig.leadEnabled = true
        TurretConfig.leadMs = 100.0
        TurretConfig.maxLeadDeg = 10.0
        TurretConfig.onTargetDeg = 1.5
        TurretConfig.onTargetMs = 100.0
        TurretConfig.manualDegPerS = 200.0
        TurretConfig.manualExponent = 1.0
        TurretConfig.manualDeadband = 0.1
        TurretConfig.rememberMs = 2000.0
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

    /** A frame whose image is taken in the next tick, so the robot hasn't moved since. */
    private fun freshFrame(txDeg: Double) = frame(txDeg, ageMs = -20.0)

    private fun track() = Scheduler.schedule(
        turret.track(
            goal = { tx?.let { GoalSighting(listOf(34), it, 10.0, yawDeg = it, distanceIn = distanceIn) } },
            captureNanos = { captureNs },
            robotHeading = { Math.toRadians(headingDeg) },
            robotVelocity = { velocity },
            manual = { stick },
            override = { overrideHeld },
            odometryGoal = { odometryDeg },
            remember = { remembering },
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
        assertEquals(0.5 - 10.0 / 500.0, servos[1].position, 1e-9)
    }

    @Test
    fun theCameraTurnsTheTurretByYawNotTx() {
        Scheduler.schedule(
            turret.track(
                goal = { GoalSighting(listOf(34), txDeg = 5.5, tyDeg = 10.0, yawDeg = 7.0) },
                captureNanos = { 1L },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
            ),
        )
        tick()
        assertEquals(-7.0, turret.goalAngleDeg, 1e-9)
        assertEquals(-7.0, turret.aimErrorDeg, 1e-9)
        assertEquals(-7.0, turret.targetDeg, 1e-9)
        assertEquals(5.5, turret.goalTxDeg, 1e-9)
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

    /** Strafes left at 40 in/s past a goal [ahead] inches in front, seen once from the start, for [loops] of 20 ms. */
    private fun strafePastAGoalAhead(loops: Int, ahead: Double? = 60.0) {
        TurretConfig.leadEnabled = false
        distanceIn = ahead
        velocity = Velocity(0.0, 40.0, 0.0)
        track()
        tick()
        captureNs = clock.nanos()
        repeat(loops - 1) { tick() }
        tx = 0.0
        tick()
    }

    @Test
    fun theDrivingSinceTheImageIsTakenOff() {
        strafePastAGoalAhead(loops = 6)
        val driven = 40.0 * 0.120
        assertEquals(-Math.toDegrees(atan2(driven, 60.0)), turret.goalAngleDeg, 1e-6)
        assertEquals(turret.goalAngleDeg, turret.targetDeg, 1e-6)
    }

    @Test
    fun theAimKeepsUpWithTheDrivingBetweenFrames() {
        strafePastAGoalAhead(loops = 1)
        repeat(5) { tick() }
        assertEquals(-Math.toDegrees(atan2(40.0 * 0.120, 60.0)), turret.goalAngleDeg, 1e-6)
        assertEquals(turret.goalAngleDeg, turret.targetDeg, 1e-6)
    }

    @Test
    fun drivingStraightAtTheGoalDoesNotMoveTheAim() {
        velocity = Velocity(40.0, 0.0, 0.0)
        TurretConfig.leadEnabled = false
        distanceIn = 60.0
        track()
        tick()
        frame(0.0)
        repeat(6) { tick() }
        assertEquals(0.0, turret.goalAngleDeg, 1e-9)
    }

    @Test
    fun drivingWhileFacingSidewaysIsTakenOffInTheRobotsFrame() {
        // Facing field +Y with the goal ahead of it; driving field +X is to the robot's right, so the goal goes left.
        TurretConfig.leadEnabled = false
        headingDeg = 90.0
        distanceIn = 60.0
        velocity = Velocity(40.0, 0.0, 0.0)
        track()
        tick()
        frame(0.0)
        repeat(6) { tick() }
        assertEquals(Math.toDegrees(atan2(40.0 * 0.120, 60.0)), turret.goalAngleDeg, 1e-6)
    }

    @Test
    fun aHeadingResetWhileDrivingDoesNotSwingTheAim() {
        TurretConfig.leadEnabled = false
        distanceIn = 60.0
        velocity = Velocity(0.0, 40.0, 0.0)
        track()
        tick()
        frame(0.0)
        repeat(3) { tick() }
        // The driver squares up to a heading 90° higher: the same driving now reads as field -X.
        headingDeg = 90.0
        turret.headingReset(Math.toRadians(90.0))
        velocity = Velocity(-40.0, 0.0, 0.0)
        repeat(3) { tick() }
        assertEquals(-Math.toDegrees(atan2(40.0 * 0.120, 60.0)), turret.goalAngleDeg, 1e-6)
    }

    @Test
    fun withoutADistanceTheDrivingIsNotTakenOff() {
        strafePastAGoalAhead(loops = 6, ahead = null)
        assertEquals(0.0, turret.goalAngleDeg, 1e-9)
        assertEquals(0.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun aBadVelocityIsNotTakenForDriving() {
        TurretConfig.leadEnabled = false
        distanceIn = 60.0
        track()
        tick()
        frame(0.0)
        for (bad in listOf(null, Velocity(Double.NaN, 40.0, 0.0), Velocity(0.0, Double.POSITIVE_INFINITY, 0.0), Velocity(0.0, 40.0, Double.NaN))) {
            velocity = bad
            tick()
            assertEquals(0.0, turret.goalAngleDeg, 1e-9)
        }
        velocity = Velocity(0.0, 40.0, 0.0)
        tick()
        assertEquals(-Math.toDegrees(atan2(40.0 * 0.020, 60.0)), turret.goalAngleDeg, 1e-6)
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
    fun withNoGoalInViewTheTurretAimsWhereOdometryPutsIt() {
        track()
        tick()
        odometryDeg = 40.0
        repeat(20) { tick() }
        assertEquals(AimMode.ODOMETRY, turret.aimMode)
        assertEquals(40.0, turret.targetDeg, 1e-6)
        assertEquals(40.0, turret.goalAngleDeg, 1e-6)
        assertTrue(turret.onTarget)

        frame(5.0)
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
    }

    /** Tracks a goal [ahead] inches in front, then loses it; the turret remembers it. */
    private fun loseAGoalAhead(ahead: Double? = 60.0) {
        remembering = true
        distanceIn = ahead
        track()
        tick()
        freshFrame(0.0)
        tick()
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
        tx = null
    }

    @Test
    fun aLostGoalIsFollowedAsTheRobotDrivesAndTurns() {
        loseAGoalAhead()
        velocity = Velocity(0.0, 40.0, 0.0)
        repeat(50) { tick() }

        assertEquals(AimMode.REMEMBERED, turret.aimMode)
        assertEquals(Math.toDegrees(atan2(-40.0, 60.0)), turret.goalAngleDeg, 0.1)
        assertEquals(Math.hypot(40.0, 60.0), turret.goalDistanceIn, 0.1)

        velocity = Velocity.zero()
        headingDeg = 20.0
        repeat(40) { tick() }
        assertEquals(AimMode.REMEMBERED, turret.aimMode)
        assertEquals(Math.toDegrees(atan2(-40.0, 60.0)) - 20.0, turret.targetDeg, 0.1)
        assertTrue(turret.onTarget)
    }

    @Test
    fun aRememberedGoalIsNotOneInView() {
        loseAGoalAhead()
        repeat(20) { tick() }
        assertEquals(AimMode.REMEMBERED, turret.aimMode)
        assertTrue(turret.goalTxDeg.isNaN())
        assertFalse(turret.goalCentred)
    }

    @Test
    fun aGoalSeenAgainDoesNotCountAsMoving() {
        loseAGoalAhead()
        repeat(20) { tick() }
        freshFrame(6.0)
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertEquals(0.0, turret.goalRateDegPerS, 1e-9)
    }

    @Test
    fun theDistanceFollowsTheDrivingBetweenFrames() {
        distanceIn = 60.0
        velocity = Velocity(50.0, 0.0, 0.0)
        track()
        tick()
        freshFrame(0.0)
        tick()
        assertEquals(60.0, turret.goalDistanceIn, 1e-6)
        repeat(5) { tick() }
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertEquals(55.0, turret.goalDistanceIn, 1e-6)
    }

    @Test
    fun drivingPastARememberedGoalIsLed() {
        loseAGoalAhead()
        velocity = Velocity(0.0, 40.0, 0.0)
        tick()
        assertEquals(AimMode.REMEMBERED, turret.aimMode)
        assertEquals(-Math.toDegrees(40.0 / 60.0) * 0.1, turret.leadDeg, 0.05)
    }

    @Test
    fun aRememberedGoalComesBeforeOdometryUntilItIsTooOld() {
        loseAGoalAhead()
        odometryDeg = 30.0
        repeat(95) { tick() }
        assertEquals(AimMode.REMEMBERED, turret.aimMode)
        assertEquals(0.0, turret.targetDeg, 0.1)

        repeat(10) { tick() }
        assertEquals(AimMode.ODOMETRY, turret.aimMode)
        assertEquals(30.0, turret.targetDeg, 1e-6)
        assertTrue(turret.goalDistanceIn.isNaN())
    }

    @Test
    fun theStickDropsARememberedGoal() {
        loseAGoalAhead()
        tick()
        stick = 1.0
        repeat(5) { tick() }
        assertEquals(AimMode.MANUAL, turret.aimMode)
        assertTrue(turret.goalDistanceIn.isNaN())
        stick = 0.0
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
    }

    @Test
    fun losingOdometryDropsARememberedGoal() {
        loseAGoalAhead()
        tick()
        velocity = null
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
        velocity = Velocity.zero()
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
    }

    @Test
    fun aGoalWithoutADistanceIsNotRemembered() {
        loseAGoalAhead(ahead = null)
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
    }

    @Test
    fun aGoalIsRememberedOnlyWhenAsked() {
        loseAGoalAhead()
        remembering = false
        odometryDeg = 30.0
        tick()
        assertEquals(AimMode.ODOMETRY, turret.aimMode)
    }

    @Test
    fun aRememberedGoalSwingsTheTurretAroundAtTheEndOfItsReach() {
        val turret = TurretSubsystem(clock, travel = { -200.0..200.0 }, servoPositions = 0.0..1.0)
        val hardwareMap = FakeHardwareMap()
        RobotConfig.Turret.SERVOS.forEachIndexed { i, name -> hardwareMap.put(name, servos[i].device) }
        turret.init(hardwareMap)
        Scheduler.schedule(
            turret.track(
                goal = { tx?.let { GoalSighting(listOf(34), it, 10.0, yawDeg = it, distanceIn = 60.0) } },
                captureNanos = { captureNs },
                robotHeading = { Math.toRadians(headingDeg) },
                robotVelocity = { velocity },
                remember = { true },
            ),
        )
        fun step() {
            clock.advanceMs(20.0)
            turret.periodic()
            Scheduler.execute()
            turret.writeHardware()
        }
        step()
        freshFrame(0.0)
        step()
        tx = null
        repeat(70) {
            headingDeg += 3.0
            step()
        }
        repeat(5) { step() }
        assertEquals(AimMode.REMEMBERED, turret.aimMode)
        assertEquals(150.0, turret.targetDeg, 0.1)
        assertEquals(150.0, turret.goalAngleDeg, 0.1)
    }

    @Test
    fun aPreferredAngleKeepsTheTurretOnItsSideOfTheTurn() {
        val wide = TurretSubsystem(clock, travel = { -300.0..300.0 }, servoPositions = 0.0..1.0)
        val hardwareMap = FakeHardwareMap()
        RobotConfig.Turret.SERVOS.forEachIndexed { i, name -> hardwareMap.put(name, ServoProbe().device) }
        wide.init(hardwareMap)
        var prefer = Double.NaN
        Scheduler.schedule(
            wide.track(
                goal = { null },
                captureNanos = { 0L },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
                odometryGoal = { 170.0 },
                preferredDeg = { prefer },
            ),
        )
        repeat(3) { clock.advanceMs(20.0); wide.periodic(); Scheduler.execute(); wide.writeHardware() }
        assertEquals(170.0, wide.targetDeg, 1e-6)

        prefer = -90.0
        clock.advanceMs(20.0); wide.periodic(); Scheduler.execute(); wide.writeHardware()
        assertEquals(-190.0, wide.targetDeg, 1e-6)

        prefer = 0.0
        clock.advanceMs(20.0); wide.periodic(); Scheduler.execute(); wide.writeHardware()
        assertEquals(-190.0, wide.targetDeg, 1e-6)
    }

    @Test
    fun theOdometryAimTakesTheNearestTurn() {
        track()
        tick()
        stick = -1.0
        repeat(5) { tick(100.0) }
        stick = 0.0
        odometryDeg = 170.0
        tick()
        assertEquals(-100.0, turret.targetDeg, 1e-6)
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
            goal = { GoalSighting(listOf(34), 10.0, 10.0, yawDeg = 10.0) },
            captureNanos = { 1L },
            robotHeading = { 0.0 },
            robotVelocity = { Velocity(0.0, 0.0, 0.5) },
        )
        Scheduler.schedule(command)
        tick()
        assertEquals(-10.0 + turret.leadDeg, turret.targetDeg, 1e-9)
        assertTrue(turret.leadDeg < -2.0)
        Scheduler.cancel(command)
        tick()
        assertEquals(AimMode.NONE, turret.aimMode)
        assertEquals(-10.0, turret.targetDeg, 1e-9)
        assertFalse(turret.onTarget)
        assertTrue(turret.goalTxDeg.isNaN())
        assertEquals(0.0, turret.leadDeg, 1e-9)
    }

    private fun degPerS(omega: Double) = Velocity(0.0, 0.0, Math.toRadians(omega))

    @Test
    fun turningLeadsAgainstTheTurn() {
        velocity = degPerS(50.0)
        track()
        tick()
        frame(0.0)
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertEquals(-5.0, turret.leadDeg, 1e-9)
        assertEquals(-5.0, turret.targetDeg, 1e-9)
        assertEquals(0.5 - 5.0 / 500.0, servos[0].position, 1e-9)
        velocity = degPerS(-50.0)
        tick()
        assertEquals(5.0, turret.leadDeg, 1e-9)
    }

    @Test
    fun drivingPastTheGoalLeadsTheWayItSweeps() {
        distanceIn = 60.0
        headingDeg = 90.0
        track()
        tick()

        // Facing +Y with the goal ahead, field -X is the robot's left: the goal sweeps right.
        velocity = Velocity(-30.0, 0.0, 0.0)
        freshFrame(0.0)
        tick()
        assertEquals(-Math.toDegrees(30.0 / 60.0) * 0.1, turret.leadDeg, 1e-6)

        // Driving straight at it, it stays put.
        velocity = Velocity(0.0, 30.0, 0.0)
        tick()
        assertEquals(0.0, turret.leadDeg, 1e-6)
    }

    @Test
    fun drivingForwardPastAGoalOnTheLeftLeadsLeft() {
        distanceIn = 60.0
        track()
        tick()
        velocity = Velocity(30.0, 0.0, 0.0)
        freshFrame(-90.0)
        tick()
        assertEquals(90.0, turret.goalAngleDeg, 1e-9)
        assertEquals(Math.toDegrees(30.0 / 60.0) * 0.1, turret.leadDeg, 1e-6)
    }

    @Test
    fun turningAlsoSwingsTheTurretAxisSideways() {
        distanceIn = 60.0
        velocity = degPerS(50.0)
        track()
        tick()
        frame(0.0)
        tick()
        assertEquals(-5.0 * (1 + RobotConfig.Turret.AXIS_FORWARD_IN / 60.0), turret.leadDeg, 1e-6)
    }

    @Test
    fun theLeadIsCapped() {
        track()
        tick()
        frame(0.0)
        velocity = degPerS(300.0)
        tick()
        assertEquals(-10.0, turret.targetDeg, 1e-9)
        velocity = degPerS(-300.0)
        tick()
        assertEquals(10.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun theLedTargetStaysInsideTheTravel() {
        track()
        tick()
        frame(-98.0)
        velocity = degPerS(-50.0)
        tick()
        assertEquals(100.0, turret.targetDeg, 1e-9)
        velocity = Velocity.zero()
        tick()
        assertEquals(98.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun withTheLeadOffTheTargetIsTheAim() {
        TurretConfig.leadEnabled = false
        distanceIn = 60.0
        velocity = Velocity(30.0, 30.0, 2.0)
        track()
        tick()
        freshFrame(10.0)
        tick()
        assertEquals(0.0, turret.leadDeg, 1e-9)
        assertEquals(-10.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun theLeadDoesNotBuildUpAndTheCameraDoesNotCancelIt() {
        TurretConfig.cameraDeadbandDeg = 0.0
        velocity = degPerS(50.0)
        track()
        tick()
        repeat(100) {
            // The goal stays at 0° on the robot, wherever the led turret points.
            frame(turret.angleDeg)
            tick()
            assertEquals(-5.0, turret.targetDeg, 1e-6)
            assertEquals(0.0, turret.goalAngleDeg, 0.5)
        }
        // Really pointing 5° past the goal is an error, not on target.
        assertEquals(5.0, turret.aimErrorDeg, 1e-6)
        assertFalse(turret.onTarget)
        repeat(20) { tick() }
        assertEquals(-5.0, turret.targetDeg, 1e-6)
        velocity = Velocity.zero()
        tick()
        assertEquals(0.0, turret.targetDeg, 1e-6)
    }

    @Test
    fun aLostGoalKeepsOnlyTheTurningLead() {
        distanceIn = 60.0
        velocity = Velocity(0.0, 30.0, Math.toRadians(50.0))
        track()
        tick()
        freshFrame(0.0)
        tick()
        assertTrue(turret.leadDeg < -7.0)
        tx = null
        repeat(10) { tick() }
        assertEquals(AimMode.HOLD, turret.aimMode)
        assertEquals(-5.0, turret.leadDeg, 1e-9)
        assertEquals(-5.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun theStickAndAimAreNotLed() {
        velocity = degPerS(50.0)
        track()
        tick()
        assertEquals(-5.0, turret.targetDeg, 1e-9)
        stick = 0.5
        tick(100.0)
        assertEquals(AimMode.MANUAL, turret.aimMode)
        assertEquals(0.0, turret.leadDeg, 1e-9)
        assertEquals(10.0, turret.targetDeg, 1e-9)

        Scheduler.schedule(turret.aim { 30.0 })
        tick()
        assertEquals(0.0, turret.leadDeg, 1e-9)
        assertEquals(30.0, turret.targetDeg, 1e-9)
    }

    @Test
    fun withoutADistanceOnlyTheTurnIsLed() {
        velocity = Velocity(0.0, 30.0, Math.toRadians(50.0))
        track()
        tick()
        for (bad in listOf(null, Double.NaN, Double.POSITIVE_INFINITY, 0.0, -5.0)) {
            distanceIn = bad
            frame(0.0)
            tick()
            assertEquals(-5.0, turret.leadDeg, 1e-9)
        }
    }

    @Test
    fun aBadVelocityMeansNoLead() {
        distanceIn = 60.0
        track()
        tick()
        frame(10.0)
        for (bad in listOf(null, Velocity(Double.NaN, 0.0, 1.0), Velocity(0.0, Double.NaN, 1.0), Velocity(0.0, 0.0, Double.NaN), Velocity(0.0, 0.0, Double.POSITIVE_INFINITY))) {
            velocity = bad
            tick()
            assertEquals(0.0, turret.leadDeg, 1e-9)
            assertEquals(-10.0, turret.targetDeg, 1e-9)
        }
    }

    @Test
    fun aCommandThatReplacesTrackingSeesTheUnledAngle() {
        velocity = degPerS(50.0)
        track()
        tick()
        frame(10.0)
        tick()
        assertEquals(-15.0, turret.targetDeg, 1e-9)
        var frozen = Double.NaN
        Scheduler.schedule(instant { frozen = turret.targetDeg }.requiring(turret))
        assertEquals(-10.0, frozen, 1e-9)
    }

    /** The driver squares up and presses Triangle: the odometry heading snaps but the robot hasn't turned. */
    private fun resetHeading(toDeg: Double) {
        turret.headingReset(Math.toRadians(toDeg - headingDeg))
        headingDeg = toDeg
    }

    @Test
    fun aHeadingResetDoesNotMoveTheTurretWithoutAGoal() {
        headingDeg = 40.0
        track()
        stick = 0.5
        tick(100.0)
        stick = 0.0
        tick()
        val before = turret.targetDeg
        resetHeading(0.0)
        repeat(50) {
            tick()
            assertEquals(AimMode.HOLD, turret.aimMode)
            assertEquals(before, turret.targetDeg, 1e-6)
            assertEquals(0.0, turret.leadDeg, 1e-9)
        }

        // Real turning still counts, through the wrap too.
        headingDeg = 350.0
        tick()
        assertEquals(before + 10.0, turret.targetDeg, 1e-6)
    }

    @Test
    fun aHeadingResetDoesNotMoveTheTurretOffAGoal() {
        TurretConfig.cameraDeadbandDeg = 0.0
        headingDeg = 40.0
        track()
        tick()
        // The goal sits still at 30°; every image is 40 ms old, so some are from before the reset.
        val angles = mutableListOf<Double>()
        fun step() {
            angles.add(turret.angleDeg)
            frame(angles[maxOf(0, angles.size - 3)] - 30.0, ageMs = 40.0)
            tick()
        }
        // Let the aim settle without the camera's delay in the way.
        repeat(3) {
            frame(turret.angleDeg - 30.0)
            repeat(20) { tick() }
        }
        repeat(20) { step() }
        assertTrue(turret.onTarget)
        resetHeading(0.0)
        repeat(50) {
            step()
            assertEquals(30.0, turret.targetDeg, 1e-6)
            assertEquals(30.0, turret.goalAngleDeg, 1e-6)
            assertEquals(0.0, turret.goalRateDegPerS, 1e-6)
            assertTrue(turret.onTarget)
        }
    }

    @Test
    fun theLeadUsesTheResetHeading() {
        distanceIn = 60.0
        headingDeg = 90.0
        track()
        tick()
        resetHeading(0.0)
        tick()
        // Facing the new +X with the goal ahead, field +Y is the robot's left: the goal sweeps right.
        velocity = Velocity(0.0, 30.0, 0.0)
        freshFrame(0.0)
        tick()
        assertEquals(-Math.toDegrees(30.0 / 60.0) * 0.1, turret.leadDeg, 1e-6)
    }

    @Test
    fun withoutAHeadingOnlyTheTurnIsLed() {
        distanceIn = 60.0
        headingDeg = Double.NaN
        velocity = Velocity(0.0, 30.0, Math.toRadians(50.0))
        track()
        tick()
        frame(0.0)
        tick()
        assertEquals(-5.0, turret.leadDeg, 1e-9)
    }

    @Test
    fun theReachEndsWhereTheServosRunOut() {
        assertEquals(-100.0, turret.reachDeg().start, 1e-9)
        assertEquals(100.0, turret.reachDeg().endInclusive, 1e-9)
        TurretConfig.forwardPosition = 0.1
        assertEquals(-50.0, turret.reachDeg().start, 1e-9)
        TurretConfig.degPerPosition = -500.0
        assertEquals(50.0, turret.reachDeg().endInclusive, 1e-9)
    }

    @Test
    fun anUnpoweredServoGetsNoCommand() {
        Scheduler.schedule(turret.aim { 20.0 })
        tick()
        val heldRight = servos[1].position
        turret.servoPower = "left"
        Scheduler.schedule(turret.aim { 40.0 })
        tick()
        assertEquals(0.5 + 40.0 / 500.0, servos[0].position, 1e-9)
        assertEquals(heldRight, servos[1].position, 1e-9)
        turret.servoPower = "both"
        tick()
        assertEquals(servos[0].position, servos[1].position, 1e-9)
    }

    @Test
    fun theServosAreNeverSentPastTheirSafePositions() {
        val safe = TurretSubsystem(clock, travel = { -1000.0..1000.0 })
        val hardwareMap = FakeHardwareMap()
        val probes = RobotConfig.Turret.SERVOS.map { ServoProbe() }
        RobotConfig.Turret.SERVOS.forEachIndexed { i, name -> hardwareMap.put(name, probes[i].device) }
        safe.init(hardwareMap)
        val positions = RobotConfig.Turret.SERVO_POSITIONS
        assertEquals((positions.start - 0.5) * 500.0, safe.reachDeg().start, 1e-9)
        assertEquals((positions.endInclusive - 0.5) * 500.0, safe.reachDeg().endInclusive, 1e-9)
        for (deg in listOf(-1000.0, 1000.0)) {
            Scheduler.schedule(safe.aim { deg })
            repeat(3) {
                clock.advanceMs(20.0)
                safe.periodic()
                Scheduler.execute()
                safe.writeHardware()
            }
            assertTrue("sent ${probes[0].position}", probes[0].position in positions)
        }
    }
}
