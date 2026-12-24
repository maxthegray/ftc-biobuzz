package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.infinite
import com.pedropathing.math.Velocity
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.Events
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
    private val intakeMotor = MotorProbe()
    private val intake = IntakeSubsystem()
    private val burst = Burst(robot, shooter, transfer, intake, turret, { 50.0 }, { if (ready) emptyList() else waitingOn }, { hand }, { hand })
    private val shot by lazy { burst.command() }
    private var goalDeg = 0.0
    private var ready = false
    private var waitingOn = listOf("turret")
    private var hand = 0.0
    private var shutForMs = Double.NaN
    private var flywheelAt = 1.0
    private val events = mutableListOf<String>()

    @Before
    fun setUp() {
        Scheduler.reset()
        val hardwareMap = FakeHardwareMap().apply {
            put(RobotConfig.Transfer.MOTOR, feeder.device)
            put(RobotConfig.Transfer.APERTURE_SERVO, aperture.device)
            put(RobotConfig.Shooter.MOTOR, flywheel.device)
            put(RobotConfig.Shooter.HOOD_SERVO, ServoProbe().device)
            put(RobotConfig.Intake.MOTOR, intakeMotor.device)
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
        Events.sink = events::add
    }

    @After
    fun tearDown() {
        Scheduler.reset()
        Events.reset()
        savedConfig.restore()
    }

    private fun run(ms: Double, check: () -> Unit = {}) = repeat((ms / 20.0).toInt()) {
        clock.advanceMs(20.0)
        val ticks = flywheelAt * shooter.targetRpm / 60.0 * RobotConfig.Shooter.TICKS_PER_MOTOR_REV / RobotConfig.Shooter.FLYWHEEL_REVS_PER_MOTOR_REV
        flywheel.velocity = if (RobotConfig.Shooter.ENCODER_REVERSED) -ticks else ticks
        listOf(turret, shooter, transfer, intake).forEach { it.periodic() }
        Scheduler.execute()
        listOf(turret, shooter, transfer, intake).forEach { it.writeHardware() }
        shutForMs = if (aperture.position == TransferConfig.apertureOpenPosition) Double.NaN else if (shutForMs.isNaN()) 0.0 else shutForMs + 20.0
        if (shutForMs < TransferConfig.apertureTravelMs - 20.0) assertTrue("fed while closing", feeder.power <= 0.0)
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
    fun pressingAgainWhileABurstFeedsDoesNotStopTheFeeder() {
        val kingshot = burst.command(override = true)
        ready = true
        burst.press(shot)
        run(400.0)
        assertTrue(feeder.power > 0.0)
        burst.press(shot)
        run(100.0) { assertTrue(feeder.power > 0.0) }
        burst.press(kingshot, override = true)
        run(100.0) { assertTrue(feeder.power > 0.0) }
        assertEquals(1, burst.count)
    }

    @Test
    fun aNormalShotDoesNotReplaceAWaitingKingshot() {
        goalDeg = 170.0
        run(40.0)
        val kingshot = burst.command(override = true)
        burst.press(kingshot, override = true)
        run(100.0)
        assertNull(burst.fed)
        burst.press(shot)
        run(100.0)
        assertTrue(Scheduler.isScheduled(kingshot))
        assertFalse(Scheduler.isScheduled(shot))
        assertTrue(burst.overriding)
        run(2500.0)
        assertTrue(events.toString(), events.first().contains(" override waited=") && !events.first().contains("presses"))
    }

    @Test
    fun pressingAWaitingKingshotAgainRestartsItsWait() {
        TurretConfig.maxTurretDegPerS = 0.0
        goalDeg = 100.0
        run(40.0)
        val kingshot = burst.command(override = true)
        burst.press(kingshot, override = true)
        run(ShotTuningConfig.spinUpTimeoutMs - 500.0)
        burst.press(kingshot, override = true)
        run(1000.0)
        assertTrue(Scheduler.isScheduled(kingshot))
    }

    @Test
    fun aKingshotPressTurnsTheWaitingShotIntoAKingshot() {
        burst.press(shot)
        run(500.0)
        assertNull(burst.fed)
        assertFalse(burst.overriding)
        burst.press(burst.command(override = true), override = true)
        assertTrue(burst.overriding)
        run(40.0)
        assertTrue(Scheduler.isScheduled(shot))
        assertTrue(feeder.power > 0.0)
        assertEquals(1, burst.count)
    }

    @Test
    fun theShotAfterAKingshotIsNormalAgain() {
        burst.press(shot)
        run(500.0)
        burst.press(burst.command(override = true), override = true)
        while (Scheduler.isScheduled(shot)) run(20.0)
        burst.press(shot)
        run(1000.0)
        assertFalse(burst.overriding)
        assertNull(burst.fed)
        ready = true
        run(100.0)
        assertTrue(events.toString(), events.last().startsWith("BURST 2 ") && events.last().endsWith(" waited=1.0s (turret 1.0s)"))
    }

    @Test
    fun pressingAWaitingShotAgainDoesNotMakeTheFlywheelProveItsSpeedAgain() {
        burst.press(shot)
        run(600.0)
        assertTrue(shooter.atSpeed)
        burst.press(shot)
        run(300.0) { assertTrue(shooter.atSpeed) }
    }

    @Test
    fun pressingAWaitingShotAgainRestartsItsTimeLimit() {
        burst.press(shot)
        run(ShotTuningConfig.spinUpTimeoutMs - 500.0)
        burst.press(shot)
        run(1000.0)
        assertTrue(Scheduler.isScheduled(shot))
        assertEquals(1, burst.count)
        run(ShotTuningConfig.spinUpTimeoutMs)
        assertFalse(Scheduler.isScheduled(shot))
    }

    @Test
    fun aPressOnceTheFeedHasEndedStartsAnotherBurst() {
        ready = true
        burst.press(shot)
        run(400.0)
        while (feeder.power > 0.0) run(20.0)
        assertTrue(Scheduler.isScheduled(shot))
        burst.press(shot)
        run(400.0)
        assertEquals(2, burst.count)
        assertTrue(feeder.power > 0.0)
    }

    @Test
    fun aPressWorksAfterABurstWasCutOffMidFeed() {
        ready = true
        burst.press(shot)
        run(400.0)
        assertTrue(feeder.power > 0.0)
        Scheduler.cancel(shot)
        run(100.0)
        burst.press(shot)
        run(400.0)
        assertEquals(2, burst.count)
        assertTrue(feeder.power > 0.0)
    }

    @Test
    fun aShotThatReplacesARunningOneDoesNotTwitchTheAperture() {
        var button = false
        val next = burst.command(override = true, held = { true })
        Scheduler.schedule(infinite { if (button) { button = false; Scheduler.schedule(next) } })
        start(burst.command(override = true, held = { true }))
        run(1000.0)
        assertTrue(feeder.power > 0.0)
        button = true
        run(1000.0) { assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0) }
        assertTrue(Scheduler.isScheduled(next))
        assertEquals(2, burst.count)
        assertTrue(feeder.power > 0.0)
    }

    /** Runs [shot] to its end with R2 held; returns how long the aperture had been shutting when the feeder started, ms. */
    private fun shutBeforeR2Feeds(shot: Command, ms: Double): Double {
        start(shot)
        val r2 = transfer.manual(power = { 1.0 }, open = { false })
        var shutMs = Double.NaN
        var ended = false
        run(ms) {
            val open = aperture.position == TransferConfig.apertureOpenPosition
            if (shutMs.isNaN() || !ended || feeder.power == 0.0) shutMs = if (open) Double.NaN else (if (shutMs.isNaN()) 0.0 else shutMs + 20.0)
            if (!open && shutMs < TransferConfig.apertureTravelMs - 20.0) assertEquals(0.0, feeder.power, 0.0)
            if (!ended && !Scheduler.isScheduled(shot)) {
                ended = true
                Scheduler.schedule(r2)
            }
        }
        assertTrue(ended)
        assertEquals(1.0, feeder.power, 0.0)
        return shutMs
    }

    @Test
    fun theApertureIsShutByTheTimeR2FeedsAfterABurst() {
        val shut = shutBeforeR2Feeds(burst.command(override = true), 4000.0)
        assertNotNull(burst.fed)
        assertTrue("$shut", shut in TransferConfig.apertureTravelMs - 20.0..TransferConfig.apertureTravelMs + 60.0)
    }

    @Test
    fun theApertureIsShutByTheTimeR2FeedsAfterABurstThatNeverFed() {
        val shut = shutBeforeR2Feeds(burst.command(), ShotTuningConfig.spinUpTimeoutMs + 1000.0)
        assertNull(burst.fed)
        assertTrue("$shut", shut in TransferConfig.apertureTravelMs - 20.0..TransferConfig.apertureTravelMs + 60.0)
    }

    @Test
    fun theIntakeStopsWithTheFeederWhenTheTurretSwingsAway() {
        start(burst.command(override = true, held = { true }))
        run(1000.0)
        assertTrue(intakeMotor.power > 0.0)
        goalDeg = 170.0
        run(60.0)
        assertTrue(shut())
        assertEquals(0.0, intakeMotor.power, 0.0)
    }

    @Test
    fun forwardsDoesNothingWhileABurstWaitsAndNeverMovesTheAperture() {
        hand = 1.0
        start(burst.command())
        run(40.0)
        run(1500.0) {
            assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
            assertEquals(0.0, feeder.power, 0.0)
            assertEquals(0.0, intakeMotor.power, 0.0)
        }
        ready = true
        run(40.0)
        assertNotNull(burst.fed)
        assertEquals(1.0, feeder.power, 0.0)
        assertEquals(1.0, intakeMotor.power, 0.0)
    }

    @Test
    fun theButtonsWorkWhileABurstWaitsForATurretTooFarOffToShoot() {
        TurretConfig.maxTurretDegPerS = 0.0
        goalDeg = 100.0
        run(40.0)
        hand = 1.0
        start(burst.command())
        run(60.0)
        run(1500.0) {
            assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
            assertEquals(1.0, feeder.power, 0.0)
            assertEquals(1.0, intakeMotor.power, 0.0)
        }
        assertNull(burst.fed)
    }

    /** With the op-mode's own button commands before and after the burst, as the robot runs them. */
    @Test
    fun buttonsHeldFromTheFirstBallOnOnlyBlipTheIntakeAtTheHandover() {
        hand = 1.0
        val buttons = listOf(intake.manual { hand }, transfer.manual(power = { hand }, open = { false }))
        Scheduler.schedule(infinite { buttons.filterNot { Scheduler.isScheduled(it) }.forEach { if (!Scheduler.isScheduled(shot)) Scheduler.schedule(it) } })
        run(100.0)
        var intakeOffMs = 0.0
        var feederOffMs = 0.0
        val count = { if (intakeMotor.power == 0.0) intakeOffMs += 20.0; if (feeder.power == 0.0) feederOffMs += 20.0 }
        start(shot)
        run(1000.0)
        ready = true
        run(40.0)
        assertNotNull(burst.fed)
        assertEquals(TransferConfig.apertureOpenPosition, aperture.position, 0.0)
        run(3000.0, count)
        assertFalse(Scheduler.isScheduled(shot))
        assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
        assertTrue("intake $intakeOffMs", intakeOffMs <= 100.0)
        assertTrue("feeder $feederOffMs", feederOffMs <= TransferConfig.apertureTravelMs + 100.0)
    }

    @Test
    fun backwardsRunsAtOnceAnywhereInABurst() {
        start(burst.command(override = true, held = { true }))
        run(100.0)
        hand = -1.0
        run(20.0)
        assertEquals(-1.0, feeder.power, 0.0)
        assertEquals(-1.0, intakeMotor.power, 0.0)
        run(1500.0)
        assertNotNull(burst.fed)
        assertEquals(-1.0, feeder.power, 0.0)
        assertEquals(-1.0, intakeMotor.power, 0.0)
    }

    @Test
    fun theButtonsWorkWhileTheTurretIsTooFarOffToShoot() {
        start(burst.command(override = true, held = { true }))
        run(1000.0)
        TurretConfig.maxTurretDegPerS = 0.0
        goalDeg = 100.0
        hand = 1.0
        run(300.0)
        run(500.0) {
            assertEquals(1.0, feeder.power, 0.0)
            assertEquals(1.0, intakeMotor.power, 0.0)
            assertEquals(TransferConfig.apertureClosedPosition, aperture.position, 0.0)
        }
    }

    @Test
    fun aFinishedBurstShutsTheApertureWithNothingRunningAfterIt() {
        val shot = start(burst.command(override = true))
        run(3000.0)
        assertFalse(Scheduler.isScheduled(shot))
        assertTrue(shut())
    }

    @Test
    fun aForcedAutoShotFarOffTheGoalWaitsForASwingThenKeepsTheBalls() {
        TurretConfig.maxTurretDegPerS = 0.0
        goalDeg = 100.0
        run(40.0)
        val shot = start(burst.command(forceAtTimeout = { true }))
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
        start(burst.command(forceAtTimeout = { true }))
        run(ShotTuningConfig.spinUpTimeoutMs + 500.0)
        assertTrue(burst.fed!!.endsWith("forced"))
        assertTrue(feeder.power > 0.0)
    }

    @Test
    fun aShotIsOnlyForcedIfItStillShouldBeAtItsTimeLimit() {
        var goalSeen = true
        val lost = start(burst.command(forceAtTimeout = { goalSeen }))
        run(200.0)
        goalSeen = false
        run(ShotTuningConfig.spinUpTimeoutMs) { assertEquals(0.0, feeder.power, 0.0) }
        assertFalse(Scheduler.isScheduled(lost))
        assertNull(burst.fed)

        start(burst.command(forceAtTimeout = { goalSeen }))
        run(200.0)
        goalSeen = true
        run(ShotTuningConfig.spinUpTimeoutMs)
        assertTrue(burst.fed!!.endsWith("forced"))
    }

    @Test
    fun aShotThatHadToWaitSaysHowLongAndForWhat() {
        waitingOn = listOf("flywheel slow")
        burst.press(shot)
        run(300.0)
        waitingOn = listOf("turret")
        run(1600.0)
        ready = true
        run(100.0)
        assertTrue(events.toString(), events.single().startsWith("BURST 1 distance=50.0 rpm="))
        assertTrue(events.toString(), events.single().endsWith(" source=camera waited=1.9s (turret 1.6s, flywheel slow 0.3s)"))
    }

    @Test
    fun theFeederSaysWhatAShotWaitsOnUntilItFeeds() {
        waitingOn = listOf("robot moving", "flywheel slow")
        burst.press(shot)
        run(100.0)
        assertEquals("robot moving, flywheel slow", transfer.waitingOn)
        ready = true
        run(100.0) { assertEquals("", transfer.waitingOn) }
    }

    @Test
    fun aKingshotSaysWhatWouldStopANormalShotUntilOneWouldFeed() {
        waitingOn = listOf("robot moving")
        val kingshot = start(burst.command(override = true, held = { true }))
        run(1000.0)
        assertTrue(feeder.power > 0.0)
        assertEquals(listOf("kingshot", "", "robot moving"), listOf(transfer.shot, transfer.waitingOn, transfer.skipping))
        ready = true
        run(20.0)
        assertEquals("", transfer.skipping)
        ready = false
        run(100.0) { assertEquals("a normal shot would be feeding by now", "", transfer.skipping) }
        Scheduler.cancel(kingshot)
        run(20.0)
        assertEquals("", transfer.shot)
    }

    @Test
    fun theDipFromAKingshotsOwnBallsIsNotHeldAgainstANormalShot() {
        waitingOn = listOf("robot moving", "flywheel slow")
        start(burst.command(override = true, held = { true }))
        run(60.0)
        assertEquals("robot moving, flywheel slow", transfer.skipping)
        run(1000.0)
        flywheelAt = 0.8
        run(200.0)
        assertFalse(shooter.atSpeed)
        assertEquals("robot moving", transfer.skipping)
    }

    @Test
    fun aWaitingShotTurnedIntoAKingshotSaysSo() {
        burst.press(shot)
        run(100.0)
        assertEquals(listOf("normal", ""), listOf(transfer.shot, transfer.skipping))
        burst.press(burst.command(override = true), override = true)
        run(40.0)
        assertEquals(listOf("kingshot", "turret"), listOf(transfer.shot, transfer.skipping))
    }

    @Test
    fun aShotForcedAtItsTimeLimitSaysWhatItSkipped() {
        start(burst.command(forceAtTimeout = { true }, timeoutMs = 400.0))
        run(200.0)
        assertEquals(listOf("normal", "turret", ""), listOf(transfer.shot, transfer.waitingOn, transfer.skipping))
        run(260.0)
        assertEquals(listOf("forced", "", "turret"), listOf(transfer.shot, transfer.waitingOn, transfer.skipping))
    }

    @Test
    fun theFeederSaysTheTurretPausedAFeed() {
        val kingshot = start(burst.command(override = true, held = { true }))
        run(1000.0)
        assertEquals("", transfer.waitingOn)
        goalDeg = 170.0
        run(40.0)
        assertEquals("turret", transfer.waitingOn)
        Scheduler.cancel(kingshot)
        run(20.0)
        assertEquals("", transfer.waitingOn)
    }

    @Test
    fun aShotThatWasReadyWaitedForNothing() {
        ready = true
        burst.press(shot)
        run(100.0)
        assertTrue(events.toString(), events.single().endsWith(" source=camera waited=0.0s"))
    }

    @Test
    fun repeatPressesAreOneShotThatWaitedFromTheFirst() {
        burst.press(shot)
        run(600.0)
        burst.press(shot)
        run(400.0)
        burst.press(shot)
        ready = true
        run(100.0)
        assertTrue(events.toString(), events.single().startsWith("BURST 1 distance=50.0 rpm="))
        assertTrue(events.toString(), events.single().endsWith(" source=camera waited=1.0s (turret 1.0s) presses=3"))
    }

    @Test
    fun aWaitingShotTurnedKingshotSaysWhen() {
        burst.press(shot)
        run(600.0)
        burst.press(burst.command(override = true), override = true)
        run(100.0)
        assertTrue(events.toString(), events.single().endsWith(" source=camera override waited=0.6s (turret 0.6s) presses=2, kingshot after 0.6s"))
    }

    @Test
    fun aCancelledShotSaysWhatItWaitedForAndTheNextCountsAfresh() {
        burst.press(shot)
        run(300.0)
        burst.press(shot)
        run(300.0)
        Scheduler.cancel(shot)
        burst.press(shot)
        run(400.0)
        ready = true
        run(100.0)
        assertEquals("BURST 1 cancelled after 0.6s (turret 0.6s) presses=2", events.first())
        assertTrue(events.toString(), events[1].startsWith("BURST 2 ") && events[1].endsWith(" waited=0.4s (turret 0.4s)"))
    }

    @Test
    fun aKingshotOnlySaysItWaitedForWhatHoldsAKingshotUp() {
        waitingOn = listOf("robot moving")
        goalDeg = 170.0
        run(40.0)
        burst.press(burst.command(override = true), override = true)
        run(2500.0)
        assertTrue(events.toString(), Regex(""".* override waited=0\.\ds \(turret 0\.\ds, flywheel slow 0\.\ds\)""").matches(events.first()))
    }

    @Test
    fun aShotThatNeverFedSaysWhatItWaitedFor() {
        start(burst.command(timeoutMs = 1000.0))
        run(1500.0)
        assertEquals(listOf("BURST 1 not fed: never ready to fire, waited=1.0s (turret 1.0s)"), events)
    }

    @Test
    fun aFinishedShotSaysHowFarTheAimAndSpeedDriftedWhileItFed() {
        start(burst.command(feedMs = 800.0))
        run(500.0)
        ready = true
        run(200.0)
        TurretConfig.maxTurretDegPerS = 0.0
        goalDeg = 6.0
        flywheelAt = 0.9
        run(200.0)
        goalDeg = 0.0
        flywheelAt = 1.0
        val low = 0.9 * shooter.targetRpm
        run(2000.0)
        assertEquals(2, events.size)
        assertEquals(String.format(java.util.Locale.US, "BURST 1 done: fed 0.8s, aim off up to 6.0°, rpm down to %.0f", low), events[1])
    }

    @Test
    fun aShotCutOffMidFeedSaysSo() {
        ready = true
        burst.press(shot)
        run(400.0)
        Scheduler.cancel(shot)
        run(100.0)
        assertTrue(events.toString(), events[1].startsWith("BURST 1 cut off: fed 0.4s, aim off up to "))
    }

    @Test
    fun aMadeMarkKeepsTheShotLineWithoutTheWait() {
        ready = true
        burst.press(shot)
        run(100.0)
        assertTrue(burst.fed!!.endsWith("source=camera"))
    }
}
