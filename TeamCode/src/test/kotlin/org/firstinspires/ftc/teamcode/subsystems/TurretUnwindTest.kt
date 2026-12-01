package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.CRServoProbe
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.vision.GoalSighting
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class TurretUnwindTest {
    private val savedConfig = ConfigSnapshot(TurretConfig)
    private val clock = FakeClock()
    private val encoder = MotorProbe()
    private lateinit var turret: TurretSubsystem

    private var tx: Double? = null
    private var turnDegPerS = 0.0
    private var stick = 0.0
    private var overrideHeld = false
    private var angleDeg = 0.0

    @Before
    fun setUp() {
        Scheduler.reset()
        TurretZero.clear()
        TurretConfig.kP = 0.02
        TurretConfig.kS = 0.03
        TurretConfig.maxPower = 0.5
        TurretConfig.maxTurretDegPerS = 300.0
        TurretConfig.onTargetDeg = 1.5
        TurretConfig.angleKP = 0.02
        TurretConfig.unwindDoneDeg = 5.0
        TurretConfig.recentreDeg = 45.0
        TurretConfig.recentreGainDeg = 30.0
        TurretConfig.recentreAfterMs = 500.0
        TurretConfig.slowZoneDeg = 20.0
        TurretConfig.manualPower = 0.4
        TurretConfig.manualDeadband = 0.1
        useTravel(200.0)
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        TurretZero.clear()
        savedConfig.restore()
    }

    private fun useTravel(eachWayDeg: Double) {
        encoder.position = 0
        angleDeg = 0.0
        turret = TurretSubsystem(clock, encoderName = "enc", travel = Math.toRadians(-eachWayDeg)..Math.toRadians(eachWayDeg))
        val hardwareMap = FakeHardwareMap()
        RobotConfig.Turret.SERVOS.forEach { hardwareMap.put(it, CRServoProbe().device) }
        hardwareMap.put("enc", encoder.device)
        turret.init(hardwareMap)
        turret.periodic()
    }

    /** Turns the turret to [deg] in steps under the encoder's jump check. */
    private fun turnTo(deg: Double) {
        while (angleDeg != deg) {
            angleDeg = if (deg > angleDeg) minOf(deg, angleDeg + 20.0) else maxOf(deg, angleDeg - 20.0)
            encoder.position = (angleDeg / 360.0 * RobotConfig.Turret.ENCODER_TICKS_PER_TURRET_REV).toInt()
            turret.periodic()
        }
    }

    private fun tick(ms: Double = 20.0) {
        clock.advanceMs(ms)
        turret.periodic()
        Scheduler.execute()
    }

    private fun track() = Scheduler.schedule(
        turret.track(
            goal = { tx?.let { GoalSighting(listOf(34), it, 10.0) } },
            frameNanos = { 1L },
            robotTurnRate = { Math.toRadians(turnDegPerS) },
            manual = { stick },
            override = { overrideHeld },
        ),
    )

    @Test
    fun aCameraAnglePastALimitSwingsTheLongWayRound() {
        turnTo(195.0)
        tx = -10.0
        track()
        tick()
        assertEquals(AimMode.UNWIND, turret.aimMode)
        assertEquals(-155.0, turret.targetDeg, 0.1)
        assertEquals(-0.5, turret.power, 1e-9)
    }

    @Test
    fun theSwingEndsNearItsTargetAndTheCameraTakesOver() {
        turnTo(195.0)
        tx = -10.0
        track()
        tick()
        turnTo(-152.0)
        tick()
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertTrue(turret.targetDeg.isNaN())
    }

    @Test
    fun theSwingTargetFollowsARobotTurn() {
        turnTo(195.0)
        tx = -10.0
        track()
        tick()
        tx = null
        turnDegPerS = 90.0
        tick(100.0)
        assertEquals(AimMode.UNWIND, turret.aimMode)
        assertEquals(-164.0, turret.targetDeg, 0.1)
    }

    @Test
    fun theStickCancelsASwing() {
        turnTo(195.0)
        tx = -10.0
        track()
        tick()
        stick = 0.5
        overrideHeld = true
        tick()
        assertEquals(AimMode.MANUAL, turret.aimMode)
        stick = 0.0
        overrideHeld = false
        tx = null
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
        assertEquals(195.0, turret.targetDeg, 0.1)
    }

    @Test
    fun anEncoderHoldKeepsTheTurretsFieldDirection() {
        track()
        tick()
        assertEquals(AimMode.HOLD, turret.aimMode)
        assertEquals(0.0, turret.targetDeg, 1e-9)
        turnDegPerS = 90.0
        tick(400.0)
        assertEquals(-36.0, turret.targetDeg, 1e-6)
        assertTrue(turret.power < 0)
    }

    @Test
    fun aHoldPastALimitSwingsTheLongWayRound() {
        turnTo(190.0)
        track()
        tick()
        turnDegPerS = -200.0
        tick(100.0)
        assertEquals(AimMode.UNWIND, turret.aimMode)
        assertEquals(-150.0, turret.targetDeg, 0.1)
    }

    @Test
    fun anIdleHoldNearALimitRecentresAfterAPause() {
        useTravel(270.0)
        turnTo(250.0)
        track()
        tick()
        tick(400.0)
        assertEquals(AimMode.HOLD, turret.aimMode)
        tick(200.0)
        assertEquals(AimMode.UNWIND, turret.aimMode)
        assertEquals(-110.0, turret.targetDeg, 0.1)
    }

    @Test
    fun aSmallGainIsNotWorthARecentre() {
        turnTo(190.0)
        track()
        tick()
        tick(1000.0)
        assertEquals(AimMode.HOLD, turret.aimMode)
    }

    @Test
    fun theCameraNeverRecentres() {
        useTravel(270.0)
        turnTo(250.0)
        tx = 0.0
        track()
        repeat(50) { tick() }
        assertEquals(AimMode.CAMERA, turret.aimMode)
    }

    @Test
    fun equivalentAngles() {
        val r = Math::toRadians
        val pm200 = r(-200.0)..r(200.0)
        assertEquals(r(-155.0), TurretSubsystem.nearestInside(r(205.0), r(195.0), pm200), 1e-9)
        assertEquals(r(170.0), TurretSubsystem.nearestInside(r(170.0), r(150.0), pm200), 1e-9)
        assertEquals(r(-110.0), TurretSubsystem.mostCentred(r(250.0), r(-270.0)..r(270.0)), 1e-9)
        assertEquals(r(90.0), TurretSubsystem.nearestInside(r(170.0), 0.0, r(-90.0)..r(90.0)), 1e-9)
    }
}
