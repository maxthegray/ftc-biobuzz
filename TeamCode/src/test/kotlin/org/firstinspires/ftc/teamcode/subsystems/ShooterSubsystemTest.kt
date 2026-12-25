package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Velocity
import com.qualcomm.robotcore.hardware.DcMotor
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.vision.GoalSighting
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

class ShooterSubsystemTest {
    private val savedConfig = ConfigSnapshot(ShooterConfig)
    private val clock = FakeClock()
    private val motor = MotorProbe()
    private val hoodServo = ServoProbe()
    private val turretServos = RobotConfig.Turret.SERVOS.map { ServoProbe() }
    private var volts = 12.0
    private val shooter = ShooterSubsystem(clock) { volts }
    private val turret = TurretSubsystem(clock)
    private var goalTx: Double? = null

    @Before
    fun setUp() {
        Scheduler.reset()
        val hardwareMap = FakeHardwareMap()
        hardwareMap.put(RobotConfig.Shooter.MOTOR, motor.device)
        hardwareMap.put(RobotConfig.Shooter.HOOD_SERVO, hoodServo.device)
        RobotConfig.Turret.SERVOS.forEachIndexed { i, name -> hardwareMap.put(name, turretServos[i].device) }
        shooter.init(hardwareMap)
        turret.init(hardwareMap)
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun setRpm(rpm: Double) {
        val ticksPerSecond = rpm / 60.0 * RobotConfig.Shooter.TICKS_PER_MOTOR_REV / RobotConfig.Shooter.FLYWHEEL_REVS_PER_MOTOR_REV
        motor.velocity = if (RobotConfig.Shooter.ENCODER_REVERSED) -ticksPerSecond else ticksPerSecond
    }

    private fun tick(ms: Double = 20.0) {
        clock.advanceMs(ms)
        shooter.periodic()
        Scheduler.execute()
        shooter.writeHardware()
    }

    private fun spin(shot: () -> Shot?) = Scheduler.schedule(shooter.spin(shot))

    @Test
    fun idleByDefault() {
        Scheduler.schedule(shooter.defaultCommand!!)
        tick()
        assertEquals(0.0, motor.power, 0.0)
        assertEquals(0.0, shooter.targetRpm, 0.0)
    }

    @Test
    fun feedforwardPlusProportional() {
        ShooterConfig.kP = 0.0005
        setRpm(2900.0)
        spin { Shot(3000.0, 0.2) }
        tick()
        val expected = ShooterConfig.kV * 3000.0 + ShooterConfig.kS + ShooterConfig.kP * 100.0
        assertEquals(0.55, expected, 1e-9)
        assertEquals(expected, motor.power, 1e-9)
        assertEquals(2900.0, shooter.rpm, 1e-6)
        assertEquals(3000.0, shooter.targetRpm, 0.0)
        assertEquals(0.2, hoodServo.position, 0.0)
        assertEquals(0.2, shooter.hood, 0.0)
    }

    @Test
    fun preSpinStopsAtItsCap() {
        Scheduler.schedule(shooter.preSpin { 60.0 })
        tick()
        assertTrue(shotRpm(60.0) > ShooterConfig.preSpinMaxRpm)
        assertEquals(ShooterConfig.preSpinMaxRpm, shooter.targetRpm, 0.0)
        assertEquals(shotHood(60.0), shooter.hood, 0.0)
    }

    @Test
    fun preSpinBelowItsCapIsTheShotsOwnSpeed() {
        Scheduler.schedule(shooter.preSpin { 26.0 })
        tick()
        assertEquals(shotRpm(26.0), shooter.targetRpm, 0.0)
    }

    /** With the goal out of view at the press (NaN), the shot uses the last distance's speed, not the cap. */
    @Test
    fun aShotAfterPreSpinWaitsForItsFullSpeed() {
        setRpm(ShooterConfig.preSpinMaxRpm)
        Scheduler.schedule(shooter.preSpin { 60.0 })
        repeat(20) { tick() }
        assertTrue(shooter.atSpeed)
        Scheduler.schedule(shooter.forDistance { Double.NaN })
        repeat(20) {
            tick()
            assertEquals(shotRpm(60.0), shooter.targetRpm, 0.0)
            assertFalse(shooter.atSpeed)
        }
        setRpm(shotRpm(60.0))
        repeat(20) { tick() }
        assertTrue(shooter.atSpeed)
    }

    @Test
    fun voltageCompensated() {
        ShooterConfig.kP = 0.0005
        ShooterConfig.kS = 0.02
        setRpm(2900.0)
        volts = 10.0
        spin { Shot(3000.0, 0.2) }
        tick()
        val feedforward = (ShooterConfig.kV * 3000.0 + ShooterConfig.kS) * 12.0 / 10.0
        assertEquals(feedforward + ShooterConfig.kP * 100.0, motor.power, 1e-9)

        volts = Double.NaN
        tick()
        assertEquals(ShooterConfig.kV * 3000.0 + ShooterConfig.kS + ShooterConfig.kP * 100.0, motor.power, 1e-9)
    }

    @Test
    fun powerIsClampedToForwardOnly() {
        setRpm(6000.0)
        spin { Shot(1000.0, 0.1) }
        tick()
        assertEquals(0.0, motor.power, 0.0)

        setRpm(0.0)
        spin { Shot(6000.0, 0.1) }
        tick()
        assertEquals(1.0, motor.power, 0.0)

        spin { Shot(0.0, 0.1) }
        setRpm(500.0)
        tick()
        assertEquals(0.0, motor.power, 0.0)
        assertEquals(0.0, shooter.targetRpm, 0.0)
    }

    @Test
    fun brakesOverSpeedAndCoastsOnceInsideTheBand() {
        ShooterConfig.kP = 0.0005
        setRpm(2300.0)
        spin { Shot(2100.0, 0.2) }
        repeat(20) { tick() }
        assertTrue(shooter.braking)
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, motor.zeroPowerBehavior)
        assertEquals(0.0, motor.power, 0.0)

        setRpm(2140.0)
        repeat(20) { tick() }
        assertFalse(shooter.braking)
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.zeroPowerBehavior)
    }

    /** Its speed reads in 43 rpm steps, so holding a speed shows single readings over the band. */
    @Test
    fun holdingASpeedNeverBrakes() {
        spin { Shot(2061.0, 0.2) }
        repeat(60) { i ->
            setRpm(if (i % 3 == 2) 2142.86 else 2100.0)
            tick()
            assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.zeroPowerBehavior)
        }
    }

    @Test
    fun aBallSlowingTheWheelGetsPowerAtOnce() {
        setRpm(2300.0)
        spin { Shot(2100.0, 0.2) }
        repeat(20) { tick() }
        setRpm(2000.0)
        tick()
        assertTrue(shooter.smoothedRpm > 2100.0 + ShooterConfig.atSpeedRpm)
        assertFalse(shooter.braking)
        assertEquals(1.0, motor.power, 0.0)
    }

    @Test
    fun turnedOffItCoasts() {
        setRpm(2300.0)
        val command = shooter.spin { Shot(2100.0, 0.2) }
        Scheduler.schedule(command)
        repeat(20) { tick() }
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, motor.zeroPowerBehavior)
        Scheduler.cancel(command)
        shooter.writeHardware()
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.zeroPowerBehavior)

        spin { Shot(0.0, 0.2) }
        tick()
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.zeroPowerBehavior)
    }

    @Test
    fun nullShotHoldsTheLastTarget() {
        var shot: Shot? = Shot(2500.0, 0.25)
        spin { shot }
        tick()
        shot = null
        tick()
        assertEquals(2500.0, shooter.targetRpm, 0.0)
        assertEquals(0.25, hoodServo.position, 0.0)
    }

    @Test
    fun noShotEverUsesTheDefaults() {
        spin { null }
        tick()
        assertEquals(ShooterConfig.defaultRpm, shooter.targetRpm, 0.0)
        assertEquals(ShooterConfig.defaultHood, hoodServo.position, 0.0)
    }

    @Test
    fun hoodIsClampedToItsRange() {
        spin { Shot(3000.0, 0.9) }
        tick()
        assertEquals(RobotConfig.Shooter.HOOD_MAX, hoodServo.position, 0.0)
        spin { Shot(3000.0, -0.5) }
        tick()
        assertEquals(RobotConfig.Shooter.HOOD_MIN, hoodServo.position, 0.0)
    }

    @Test
    fun theHoodStaysPutWhenSpinEnds() {
        val command = shooter.spin { Shot(3000.0, 0.2) }
        Scheduler.schedule(command)
        tick()
        Scheduler.cancel(command)
        shooter.writeHardware()
        assertEquals(0.0, motor.power, 0.0)
        assertEquals(0.0, shooter.targetRpm, 0.0)
        assertEquals(0.2, hoodServo.position, 0.0)
    }

    @Test
    fun atSpeedNeedsToStayInsideTheBand() {
        setRpm(3000.0 - ShooterConfig.atSpeedRpm)
        spin { Shot(3000.0, 0.2) }
        tick(0.0)
        tick(0.0)
        tick(ShooterConfig.atSpeedMs - 1.0)
        assertFalse(shooter.atSpeed)
        tick(1.0)
        assertTrue(shooter.atSpeed)

        setRpm(3000.0 - ShooterConfig.atSpeedRpm - 1.0)
        tick()
        assertFalse(shooter.atSpeed)
        setRpm(3000.0)
        tick(0.0)
        assertFalse(shooter.atSpeed)
    }

    @Test
    fun atSpeedHoldsThroughTheRpmReadingsSteps() {
        spin { Shot(2061.0, 0.2) }
        repeat(30) { i ->
            setRpm(if (i % 3 == 2) 2142.86 else 2100.0)
            tick()
        }
        assertTrue(shooter.atSpeed)
    }

    @Test
    fun atSpeedDropsInTheTickTheTargetJumps() {
        var shot = Shot(3000.0, 0.2)
        setRpm(3000.0)
        spin { shot }
        tick(0.0)
        tick(0.0)
        tick(ShooterConfig.atSpeedMs)
        assertTrue(shooter.atSpeed)

        shot = Shot(3000.0 + ShooterConfig.atSpeedRpm - 1.0, 0.2)
        tick(0.0)
        assertTrue(shooter.atSpeed)

        shot = Shot(3600.0, 0.2)
        tick(0.0)
        assertEquals(3600.0, shooter.targetRpm, 0.0)
        assertFalse(shooter.atSpeed)
    }

    @Test
    fun faultsAndStopCutPower() {
        spin { Shot(3000.0, 0.2) }
        tick()
        shooter.onCommandFault()
        shooter.writeHardware()
        assertEquals(0.0, motor.power, 0.0)
        assertEquals(0.0, shooter.targetRpm, 0.0)

        Scheduler.reset()
        spin { Shot(3000.0, 0.2) }
        tick()
        shooter.stop()
        assertEquals(0.0, motor.power, 0.0)
    }

    private fun forDistance(distanceIn: () -> Double) = Scheduler.schedule(shooter.forDistance(distanceIn))

    @Test
    fun forDistanceUsesTheShotFunctionsAndHoldsTheLastShotWithoutADistance() {
        var distance = 60.0
        forDistance { distance }
        tick()
        val hood = shotHood(60.0).coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
        assertEquals(shotRpm(60.0), shooter.targetRpm, 1e-9)
        assertEquals(hood, hoodServo.position, 1e-9)

        distance = Double.NaN
        tick()
        assertEquals(shotRpm(60.0), shooter.targetRpm, 1e-9)
        assertEquals(hood, hoodServo.position, 1e-9)
    }

    @Test
    fun forDistanceUsesTheDefaultsUntilTheFirstShot() {
        forDistance { Double.NaN }
        tick()
        assertEquals(ShooterConfig.defaultRpm, shooter.targetRpm, 0.0)
        assertEquals(ShooterConfig.defaultHood, hoodServo.position, 0.0)
    }

    @Test
    fun readyToFireNeedsTheSpeedAndACentredGoalOnTarget() {
        var centred = true
        setRpm(3000.0)
        spin { Shot(3000.0, 0.2) }
        tick(0.0)
        tick(0.0)
        tick(ShooterConfig.atSpeedMs)
        assertTrue(shooter.atSpeed)
        assertFalse(readyToFire(shooter, turret))

        goalTx = 10.0
        Scheduler.schedule(
            turret.track(
                goal = { goalTx?.let { GoalSighting(listOf(34), it, 10.0, yawDeg = it, centred = centred) } },
                captureNanos = { clock.nanos() },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
            ),
        )
        tick(1000.0)
        assertFalse(turret.onTarget)
        assertFalse(readyToFire(shooter, turret))

        goalTx = 0.0
        tick(1000.0)
        tick(1000.0)
        assertTrue(turret.onTarget)
        assertTrue(readyToFire(shooter, turret))

        // One tag, so the turret is on the tag and not the middle of the CELL.
        centred = false
        tick()
        assertTrue(turret.onTarget)
        assertFalse(readyToFire(shooter, turret))
        centred = true
        tick()
        assertTrue(readyToFire(shooter, turret))

        setRpm(0.0)
        tick()
        assertFalse(shooter.atSpeed)
        assertFalse(readyToFire(shooter, turret))
    }

    @Test
    fun holdHoodMovesTheHoodWithTheFlywheelOff() {
        var hood = 0.25
        Scheduler.schedule(shooter.holdHood { hood })
        tick()
        assertEquals(0.25, hoodServo.position, 0.0)
        assertEquals(0.0, motor.power, 0.0)
        hood = 5.0
        tick()
        assertEquals(RobotConfig.Shooter.HOOD_MAX, hoodServo.position, 0.0)
    }

    @Test
    fun aReversedEncoderStillReadsForwardRpm() {
        // Log 20280608-195715: full forward power, the encoder counted backwards.
        motor.velocity = -3000.0 / 60.0 * RobotConfig.Shooter.TICKS_PER_MOTOR_REV / RobotConfig.Shooter.FLYWHEEL_REVS_PER_MOTOR_REV
        spin { Shot(3000.0, 0.2) }
        tick()
        assertEquals(3000.0, shooter.rpm, 1e-6)
        assertTrue(motor.power < 1.0)
    }
}
