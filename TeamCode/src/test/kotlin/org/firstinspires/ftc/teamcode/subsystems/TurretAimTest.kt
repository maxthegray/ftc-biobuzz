package org.firstinspires.ftc.teamcode.subsystems

import kotlin.math.asin
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.vision.GoalSighting
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class TurretAimTest {
    private val savedConfig = ConfigSnapshot(TurretConfig)
    private val aim = TurretAim()
    private val eps = 1e-9

    @Before
    fun setUp() {
        TurretConfig.angleKP = 0.01
        TurretConfig.angleKD = 0.0
        TurretConfig.kS = 0.03
        TurretConfig.maxPower = 0.5
        TurretConfig.maxTurretDegPerS = 300.0
        TurretConfig.onTargetDeg = 1.5
        TurretConfig.holdMs = 300.0
    }

    @After
    fun tearDown() = savedConfig.restore()

    private fun ms(t: Double) = (t * 1e6).toLong()
    private fun rad(deg: Double) = Math.toRadians(deg)
    private fun goal(tx: Double, distance: Double? = null) = GoalSighting(listOf(34), tx, 10.0, distanceIn = distance)

    private fun step(
        tMs: Double,
        angleDeg: Double = 0.0,
        headingDeg: Double = 0.0,
        goal: GoalSighting? = null,
        frame: Long = 0L,
        captureMs: Double = tMs,
        pivotDeg: Double? = null,
        turnDegPerS: Double = 0.0,
        travelDeg: ClosedFloatingPointRange<Double>? = -180.0..180.0,
    ): Double = aim.update(
        TurretAim.Input(
            nowNanos = ms(tMs),
            angleRad = rad(angleDeg),
            angleRateRadPerS = 0.0,
            headingRad = rad(headingDeg),
            goal = goal,
            frameNanos = frame,
            captureNanos = ms(captureMs),
            pivotDirectionRad = pivotDeg?.let(::rad),
            robotTurnRateRadPerS = rad(turnDegPerS),
            travel = travelDeg?.let { rad(it.start)..rad(it.endInclusive) },
        ),
    )

    private val targetDeg get() = Math.toDegrees(aim.targetRad)

    @Test
    fun aFrameAimsFromWhereTheCameraPointedWhenTheImageWasTaken() {
        for (t in 0..100 step 10) step(t.toDouble(), angleDeg = t / 10.0)
        step(110.0, angleDeg = 11.0, goal = goal(0.0), frame = 1L, captureMs = 50.0)
        assertEquals(AimMode.CAMERA, aim.mode)
        assertEquals(5.0, targetDeg, 1e-6)
    }

    @Test
    fun aGoalToTheLeftTurnsTheTurretCounterclockwise() {
        val power = step(0.0, goal = goal(-10.0), frame = 1L)
        assertEquals(10.0, targetDeg, 1e-6)
        assertEquals(0.01 * 10.0 + 0.03, power, eps)
    }

    @Test
    fun aRobotTurnBetweenFramesKeepsTheGoalsFieldDirection() {
        step(0.0, goal = goal(-10.0), frame = 1L)
        step(20.0, headingDeg = 20.0, goal = goal(-10.0), frame = 1L)
        assertEquals(-10.0, targetDeg, 1e-6)
    }

    @Test
    fun aLostGoalIsHeldThenThePivotTakesOver() {
        step(0.0, goal = goal(-10.0), frame = 1L)
        step(300.0, pivotDeg = 90.0)
        assertEquals(AimMode.HOLD, aim.mode)
        assertEquals(10.0, targetDeg, 1e-6)
        step(301.0, pivotDeg = 90.0, headingDeg = 30.0)
        assertEquals(AimMode.PIVOT, aim.mode)
        assertEquals(60.0, targetDeg, 1e-6)
    }

    @Test
    fun noGoalAndNoPoseStopsTheTurret() {
        assertEquals(0.0, step(0.0), 0.0)
        assertEquals(AimMode.NONE, aim.mode)
        assertTrue(aim.targetRad.isNaN())
    }

    @Test
    fun travelLimitsUnwindTheLongWayRound() {
        step(0.0, angleDeg = 170.0, pivotDeg = -170.0)
        assertEquals(-170.0, targetDeg, 1e-6)
        step(10.0, angleDeg = 170.0, pivotDeg = -170.0, travelDeg = null)
        assertEquals(190.0, targetDeg, 1e-6)
    }

    @Test
    fun aDirectionOutsideTheTravelStopsAtTheNearestLimit() {
        step(0.0, pivotDeg = 170.0, travelDeg = -90.0..90.0)
        assertEquals(90.0, targetDeg, 1e-6)
        step(10.0, pivotDeg = -100.0, travelDeg = -90.0..90.0)
        assertEquals(-90.0, targetDeg, 1e-6)
    }

    @Test
    fun theTurretAxisSeesTheGoalAtASmallerAngleThanTheLens() {
        val lever = RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN
        val tx = -rad(10.0)
        val expected = tx - asin(lever * sin(tx) / 45.0)
        assertEquals(expected, TurretAim.axisBearingRad(goal(10.0, 45.0)), eps)
        assertTrue(expected > tx)
        assertEquals(tx, TurretAim.axisBearingRad(goal(10.0)), eps)
    }

    @Test
    fun theTurnFeedforwardCounterRotates() {
        step(0.0, pivotDeg = 0.0, turnDegPerS = 150.0)
        assertEquals(-0.5, aim.turnTerm, eps)
    }
}
