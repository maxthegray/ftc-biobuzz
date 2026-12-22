package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Velocity
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.sim.ConfigSnapshot
import org.firstinspires.ftc.teamcode.core.sim.FakeClock
import org.firstinspires.ftc.teamcode.core.sim.FakeHardwareMap
import org.firstinspires.ftc.teamcode.core.sim.MotorProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.opmodes.diagnostics.ShotTuningConfig
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferConfig
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/** Bursts against the turret's servo model (no encoder), with the flywheel always at the speed it is asked for. */
class BurstTest {
    private val savedConfig = ConfigSnapshot(TurretConfig)
    private val clock = FakeClock()
    private val feeder = MotorProbe()
    private val flywheel = MotorProbe()
    private val aperture = ServoProbe()
    private val robot = Robot(FakeHardwareMap(), clock)
    private val turret = TurretSubsystem(clock)
    private val shooter = ShooterSubsystem(clock)
    private val transfer = TransferSubsystem(clock) { turret.nearAim }
    private val intake = IntakeSubsystem()
    private val burst = Burst(robot, shooter, transfer, intake, turret, { 50.0 }, { false }, { "odometry" })
    private var goalDeg = 0.0

    @Before
    fun setUp() {
        Scheduler.reset()
        val hardwareMap = FakeHardwareMap().apply {
            put(RobotConfig.Transfer.MOTOR, feeder.device)
            put(RobotConfig.Transfer.APERTURE_SERVO, aperture.device)
            put(RobotConfig.Shooter.MOTOR, flywheel.device)
            put(RobotConfig.Shooter.HOOD_SERVO, ServoProbe().device)
            put(RobotConfig.Intake.MOTOR, MotorProbe().device)
            RobotConfig.Turret.SERVOS.forEach { put(it, ServoProbe().device) }
        }
        listOf(turret, shooter, transfer, intake).forEach { it.init(hardwareMap) }
        Scheduler.schedule(
            turret.track(
                goal = { null },
                captureNanos = { 0L },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
                odometryGoal = { goalDeg },
            ),
        )
        run(500.0)
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        savedConfig.restore()
    }

    private fun run(ms: Double, check: () -> Unit = {}) = repeat((ms / 20.0).toInt()) {
        clock.advanceMs(20.0)
        val ticks = shooter.targetRpm / 60.0 * RobotConfig.Shooter.TICKS_PER_MOTOR_REV / RobotConfig.Shooter.FLYWHEEL_REVS_PER_MOTOR_REV
        flywheel.velocity = if (RobotConfig.Shooter.ENCODER_REVERSED) -ticks else ticks
        listOf(turret, shooter, transfer, intake).forEach { it.periodic() }
        Scheduler.execute()
        listOf(turret, shooter, transfer, intake).forEach { it.writeHardware() }
        check()
    }

    private fun shut() = aperture.position == TransferConfig.apertureClosedPosition && feeder.power == 0.0

    private fun start(command: Command) = command.also { Scheduler.schedule(it) }

    @Test
    fun aKingshotWaitsForTheTurretToComeWithinTheLimit() {
        goalDeg = 170.0
        run(40.0)
        start(burst.command(override = true, held = { true }))
        var firstFed = Double.NaN
        run(2500.0) {
            if (turret.offAimDeg > TurretConfig.maxShotOffDeg) {
                assertTrue(shut())
                assertNull(burst.fed)
            }
            if (firstFed.isNaN() && feeder.power > 0.0) firstFed = turret.offAimDeg
        }
        assertNotNull(burst.fed)
        assertEquals(0.0, firstFed, TurretConfig.maxShotOffDeg)
    }

    @Test
    fun aKingshotStopsWhenTheTurretSwingsAwayMidFeed() {
        start(burst.command(override = true, held = { true }))
        run(1000.0)
        assertTrue(feeder.power > 0.0)
        goalDeg = 170.0
        run(40.0)
        assertTrue(shut())
        assertEquals("shut before the turret has moved", 0.0, turret.angleDeg, 5.0)
        run(2000.0)
        assertTrue(feeder.power > 0.0)
    }

    @Test
    fun aForcedAutoShotFarOffTheGoalWaitsForASwingThenKeepsTheBalls() {
        TurretConfig.maxTurretDegPerS = 0.0
        goalDeg = 100.0
        run(40.0)
        val shot = start(burst.command(forceAtTimeout = true))
        run(ShotTuningConfig.spinUpTimeoutMs + 1000.0) { assertTrue(shut()) }
        assertTrue(Scheduler.isScheduled(shot))
        run(1500.0) { assertTrue(shut()) }
        assertFalse(Scheduler.isScheduled(shot))
        assertNull(burst.fed)
    }

    @Test
    fun aForcedAutoShotALittleOffStillFeeds() {
        TurretConfig.maxTurretDegPerS = 0.0
        goalDeg = 10.0
        run(40.0)
        start(burst.command(forceAtTimeout = true))
        run(ShotTuningConfig.spinUpTimeoutMs + 500.0)
        assertTrue(burst.fed!!.endsWith("forced"))
        assertTrue(feeder.power > 0.0)
    }
}
