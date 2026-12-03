package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.AnalogProbe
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

class TurretEncoderTest {
    private val savedConfig = ConfigSnapshot(TurretConfig)
    private val clock = FakeClock()
    private val servos = RobotConfig.Turret.SERVOS.map { ServoProbe() }
    private val encoder = AnalogProbe()
    private val turret = TurretSubsystem(clock)
    private val ratio = RobotConfig.Turret.ENCODER_TURNS_PER_TURRET_TURN

    /** Where the turret really points; [follow] makes it sit at the servo command plus [servoErrorDeg]. */
    private var physicalDeg = 0.0
    private var follow = false
    private var servoErrorDeg = 0.0
    private var unplugged = false

    @Before
    fun setUp() {
        Scheduler.reset()
        TurretConfig.forwardPosition = 0.5
        TurretConfig.degPerPosition = 589.0
        TurretConfig.secondServoTrim = 0.0
        TurretConfig.encoderForwardDeg = 123.0
        TurretConfig.encoderReversed = true
        TurretConfig.trimGainPerS = 2.0
        TurretConfig.maxTrimDeg = 8.0
        TurretConfig.cameraSmoothingMs = 0.0
        TurretConfig.cameraDeadbandDeg = 0.0
        val hardwareMap = FakeHardwareMap()
        RobotConfig.Turret.SERVOS.forEachIndexed { i, name -> hardwareMap.put(name, servos[i].device) }
        hardwareMap.put(RobotConfig.Turret.ENCODER, encoder.device)
        turret.init(hardwareMap)
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun tick(ms: Double = 20.0) {
        clock.advanceMs(ms)
        if (follow && servos[0].position.isFinite()) {
            physicalDeg = (servos[0].position - 0.5) * 589.0 + servoErrorDeg
        }
        val encoderDeg = (-physicalDeg * ratio + TurretConfig.encoderForwardDeg).mod(360.0)
        encoder.volts = if (unplugged) 0.0 else encoderDeg / 360.0 * 3.3
        turret.periodic()
        Scheduler.execute()
        turret.writeHardware()
    }

    @Test
    fun theMeasuredAngleFollowsTheTurretPastOneEncoderTurn() {
        Scheduler.schedule(turret.aim { 0.0 })
        tick()
        while (physicalDeg < 200.0) {
            physicalDeg += 5.0
            tick()
            assertEquals(physicalDeg, turret.measuredDeg, 1e-6)
        }
    }

    @Test
    fun aStillTurretTakesTheReadingNearestItsTarget() {
        physicalDeg = 120.0
        Scheduler.schedule(turret.aim { 0.0 })
        tick()
        // One encoder reading fits every 114.6° of turret: next to 0° it reads as 5.4°.
        assertEquals(120.0 - 360.0 / ratio, turret.measuredDeg, 1e-6)
        Scheduler.schedule(turret.aim { 118.0 })
        repeat(15) { tick() }
        assertEquals(120.0, turret.measuredDeg, 1e-6)
        assertEquals(120.0, turret.angleDeg, 1e-6)
    }

    @Test
    fun theTrimCorrectsAServoThatStopsShort() {
        follow = true
        servoErrorDeg = -3.0
        Scheduler.schedule(turret.aim { 30.0 })
        repeat(400) { tick() }
        assertEquals(3.0, turret.trimDeg, 0.2)
        assertEquals(30.0, turret.measuredDeg, 0.3)
    }

    @Test
    fun theTrimStopsAtItsLimit() {
        follow = true
        servoErrorDeg = -12.0
        Scheduler.schedule(turret.aim { 30.0 })
        repeat(400) { tick() }
        assertEquals(8.0, turret.trimDeg, 1e-9)
    }

    @Test
    fun theCameraIsReadAgainstTheMeasuredAngle() {
        physicalDeg = 7.0
        Scheduler.schedule(
            turret.track(
                goal = { GoalSighting(listOf(34), 2.0, 10.0) },
                captureNanos = { clock.nanos() },
                robotHeading = { 0.0 },
            ),
        )
        tick()
        tick()
        // The servo model says 0°, but the encoder sees 7°: the goal is 2° right of that.
        assertEquals(5.0, turret.goalAngleDeg, 1e-6)
    }

    @Test
    fun anUnpluggedEncoderFallsBackToTheServoModel() {
        unplugged = true
        Scheduler.schedule(turret.aim { 0.0 })
        tick()
        Scheduler.schedule(turret.aim { 90.0 })
        repeat(40) { tick() }
        assertTrue(turret.encoderFault)
        assertTrue(turret.measuredDeg.isNaN())
        assertEquals(0.0, turret.trimDeg, 1e-9)
        assertEquals(90.0, turret.angleDeg, 1e-9)
    }

    @Test
    fun aWorkingEncoderNeverFaults() {
        follow = true
        Scheduler.schedule(turret.aim { 0.0 })
        tick()
        Scheduler.schedule(turret.aim { 90.0 })
        repeat(40) { tick() }
        Scheduler.schedule(turret.aim { -200.0 })
        repeat(40) { tick() }
        assertFalse(turret.encoderFault)
        assertEquals(-200.0, turret.measuredDeg, 0.5)
    }
}
