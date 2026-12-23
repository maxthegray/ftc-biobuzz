package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Velocity
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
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
    private val turret = TurretSubsystem(clock, travel = { -270.0..270.0 }, servoPositions = 0.0..1.0)
    private val ratio = RobotConfig.Turret.ENCODER_TURNS_PER_TURRET_TURN

    /** What the encoder reads with the turret at 0°: anything, it has no zero. */
    private val encoderZeroDeg = 123.0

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
        TurretConfig.encoderReversed = true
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
        encoder.volts = if (unplugged) 0.0 else encoderVolts()
        turret.periodic()
        Scheduler.execute()
        turret.writeHardware()
    }

    private fun encoderVolts() = (-physicalDeg * ratio + encoderZeroDeg).mod(360.0) / 360.0 * RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS

    @Test
    fun theFirstStopIsTakenAsTheCommand() {
        Scheduler.schedule(turret.aim { 0.0 })
        tick()
        assertTrue(turret.measuredDeg.isNaN())
        repeat(40) { tick() }
        assertTrue("not before the servos can have moved", turret.measuredDeg.isNaN())
        repeat(20) { tick() }
        assertEquals(0.0, turret.measuredDeg, 1e-6)
        assertTrue(turret.stopErrorDeg.isNaN())
        assertFalse(turret.encoderFault)
    }

    @Test
    fun trackingHoldsTheFrontUntilTheEncoderIsZeroedThere() {
        physicalDeg = 40.0
        Scheduler.schedule(
            turret.track(
                goal = { GoalSighting(listOf(34), 20.0, 10.0, yawDeg = 20.0) },
                captureNanos = { clock.nanos() },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
            ),
        )
        tick()
        follow = true
        repeat(40) {
            tick()
            assertEquals(AimMode.ZEROING, turret.aimMode)
            assertEquals(0.0, turret.targetDeg, 1e-6)
        }
        repeat(30) { tick() }
        assertEquals(AimMode.CAMERA, turret.aimMode)
        assertEquals(physicalDeg, turret.measuredDeg, 1e-6)
    }

    @Test
    fun aTurretParkedAtItsFarEndStillZeroesAtTheFront() {
        physicalDeg = 376.0
        Scheduler.schedule(
            turret.track(
                goal = { null },
                captureNanos = { 0L },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
                odometryGoal = { -100.0 },
            ),
        )
        // The servos start 0.35 s after Start and turn 241°/s: at the front after 1.9 s.
        repeat(18) { tick() }
        while (physicalDeg > 0.0) {
            physicalDeg = (physicalDeg - 4.82).coerceAtLeast(0.0)
            tick()
            assertEquals(AimMode.ZEROING, turret.aimMode)
        }
        repeat(20) { tick() }
        assertEquals(AimMode.ODOMETRY, turret.aimMode)
        assertEquals(0.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun aStillTurretUnderAJitteringCommandStillAnchorsTheMeasuredAngle() {
        var jitter = 0
        Scheduler.schedule(turret.aim { if (jitter++ % 4 < 2) -8.0 else -4.0 })
        repeat(30) { tick() }
        assertTrue("not before the servos can have moved", turret.measuredDeg.isNaN())
        repeat(30) { tick() }
        assertEquals(-6.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun aCommandWanderingPastTheBandNeverAnchors() {
        var jitter = 0
        Scheduler.schedule(turret.aim { if (jitter++ % 4 < 2) -10.0 else 0.0 })
        repeat(100) { tick() }
        assertTrue(turret.measuredDeg.isNaN())
    }

    @Test
    fun theMeasuredAngleFollowsTheTurretPastOneEncoderTurn() {
        startAt(0.0)
        while (physicalDeg < 200.0) {
            physicalDeg += 5.0
            tick()
            assertEquals(physicalDeg, turret.measuredDeg, 1e-6)
        }
    }

    /** Turns the turret to [deg] at 300°/s. */
    private fun moveTo(deg: Double) {
        while (abs(deg - physicalDeg) > 1e-9) {
            physicalDeg += (deg - physicalDeg).coerceIn(-6.0, 6.0)
            tick()
        }
    }

    @Test
    fun aStopOffTheCommandIsReportedAndKeepsTheMeasuredAngle() {
        startAt(0.0)
        Scheduler.schedule(turret.aim { 30.0 })
        moveTo(25.0)
        repeat(40) { tick() }
        assertEquals(-5.0, turret.stopErrorDeg, 1e-6)
        assertTrue(turret.health().contains("off its command"))
        assertEquals(25.0, turret.measuredDeg, 1e-6)
        assertEquals(25.0, turret.angleDeg, 1e-6)
        assertFalse(turret.encoderFault)

        Scheduler.schedule(turret.aim { 60.0 })
        moveTo(60.0)
        repeat(40) { tick() }
        assertEquals(0.0, turret.stopErrorDeg, 1e-6)
    }

    @Test
    fun aTurretThatLandsShortIsTrimmedOntoItsTarget() {
        follow = true
        startAt(0.0)
        servoErrorDeg = -3.0
        Scheduler.schedule(turret.aim { 40.0 })
        repeat(150) { tick() }
        assertEquals(40.0, turret.measuredDeg, 0.6)
        assertEquals(3.0, turret.trimDeg, 0.6)
        assertFalse(turret.encoderFault)

        Scheduler.schedule(turret.aim { 100.0 })
        tick()
        assertEquals("a target far from where it was learned starts it over", 0.0, turret.trimDeg, 0.0)
    }

    @Test
    fun aTurretThatLandsShortIsCorrectedInOneJump() {
        follow = true
        startAt(0.0)
        follow = false
        Scheduler.schedule(turret.aim { 40.0 })
        moveTo(35.0)
        var ticks = 0
        while (turret.trimDeg == 0.0 && ticks < 50) {
            tick()
            ticks++
        }
        assertEquals("the whole shortfall at once", 5.0, turret.trimDeg, 0.1)
        assertTrue("soon after it stopped, took ${ticks * 20} ms", ticks * 20 <= 320)

        // The servos start up to 0.23 s late: the same shortfall isn't added again meanwhile.
        repeat(11) {
            tick()
            assertEquals(5.0, turret.trimDeg, 0.1)
        }
        moveTo(40.0)
        repeat(50) { tick() }
        assertEquals(5.0, turret.trimDeg, 0.1)
    }

    @Test
    fun aTurretStillShortAfterAJumpIsPushedHarderUpToTheLimit() {
        follow = true
        startAt(0.0)
        follow = false
        Scheduler.schedule(turret.aim { 40.0 })
        moveTo(38.0)
        val trims = mutableListOf<Double>()
        repeat(200) {
            tick()
            if (trims.lastOrNull() != turret.trimDeg) trims += turret.trimDeg
        }
        assertEquals(listOf(0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 15.0), trims.map { Math.round(it * 10) / 10.0 })
    }

    @Test
    fun theTrimIsOffWhenDisabled() {
        TurretConfig.trimEnabled = false
        follow = true
        startAt(0.0)
        servoErrorDeg = -3.0
        Scheduler.schedule(turret.aim { 40.0 })
        repeat(150) { tick() }
        assertEquals(37.0, turret.measuredDeg, 1e-6)
        assertEquals(0.0, turret.trimDeg, 0.0)
    }

    @Test
    fun smallCommandStepsOnAStuckTurretDoNotMoveTheMeasuredAngle() {
        startAt(0.0)
        for (step in 1..6) {
            Scheduler.schedule(turret.aim { -13.5 * step })
            repeat(40) { tick() }
        }
        assertEquals(0.0, turret.measuredDeg, 1e-6)
        assertEquals(0.0, turret.angleDeg, 1e-6)
    }

    @Test
    fun aStopFarOffTheCommandKeepsTheMeasuredAngle() {
        startAt(0.0)
        Scheduler.schedule(turret.aim { 40.0 })
        moveTo(20.0)
        repeat(40) { tick() }
        assertEquals(-20.0, turret.stopErrorDeg, 1e-6)
        assertEquals(20.0, turret.measuredDeg, 1e-6)
        assertEquals(20.0, turret.angleDeg, 1e-6)
    }

    @Test
    fun aJamKeepsTheMeasuredAngleAndEndsWhenTheTurretMoves() {
        startAt(0.0)
        for (stuckDeg in listOf(80.0, 57.0, -65.0)) {
            Scheduler.schedule(turret.aim { stuckDeg })
            moveTo(stuckDeg)
            repeat(40) { tick() }
            assertFalse(turret.encoderFault)
            Scheduler.schedule(turret.aim { 180.0 })
            repeat(100) {
                tick()
                assertEquals(stuckDeg, turret.measuredDeg, 1e-6)
                assertEquals("aims by the encoder through the jam", stuckDeg, turret.angleDeg, 1e-6)
            }
            assertTrue("stuck at $stuckDeg", turret.encoderFault)
            assertTrue(turret.health().contains("possible jam"))

            moveTo(180.0)
            assertFalse(turret.encoderFault)
            repeat(40) { tick() }
            assertEquals(180.0, turret.measuredDeg, 1e-6)
            assertEquals(180.0, turret.angleDeg, 1e-6)
        }
    }

    @Test
    fun beforeStartThereIsNoFault() {
        physicalDeg = 40.0
        repeat(100) {
            clock.advanceMs(20.0)
            encoder.volts = encoderVolts()
            turret.periodic()
        }
        assertFalse(turret.encoderFault)
        assertTrue(turret.measuredDeg.isNaN())
    }

    @Test
    fun theFirstStopWaitsForTheServosToMoveAfterStart() {
        // Init: the servos are off and the turret sits 22° from where they will put it.
        physicalDeg = 22.0
        repeat(100) {
            clock.advanceMs(20.0)
            encoder.volts = encoderVolts()
            turret.periodic()
        }
        Scheduler.schedule(turret.aim { 0.0 })
        repeat(17) { tick() } // the servos start 340 ms after Start
        moveTo(0.0)
        repeat(60) { tick() }
        assertEquals(0.0, turret.measuredDeg, 1e-6)
        assertTrue(turret.stopErrorDeg.isNaN())
    }

    @Test
    fun recalibratingTakesTheNextStopAsTheCommand() {
        startAt(0.0)
        physicalDeg = 20.0
        tick()
        turret.recalibrated()
        repeat(40) { tick() }
        assertEquals(0.0, turret.measuredDeg, 1e-6)
        assertTrue(turret.stopErrorDeg.isNaN())
    }

    @Test
    fun aLongGapBetweenReadsStartsOver() {
        startAt(0.0)
        physicalDeg = 90.0
        tick(150.0)
        assertTrue(turret.measuredDeg.isNaN())
        Scheduler.schedule(turret.aim { 90.0 })
        repeat(40) { tick() }
        assertEquals(90.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun theCameraIsReadAgainstTheMeasuredAngle() {
        startAt(0.0)
        physicalDeg = 7.0
        Scheduler.schedule(
            turret.track(
                goal = { GoalSighting(listOf(34), 2.0, 10.0, yawDeg = 2.0) },
                captureNanos = { clock.nanos() },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
            ),
        )
        tick()
        tick()
        // The servo model says 0°, but the encoder sees 7°: the goal is 2° right of that.
        assertEquals(5.0, turret.goalAngleDeg, 1e-6)
    }

    @Test
    fun anUnpluggedEncoderIsAFault() {
        unplugged = true
        startAt(0.0)
        Scheduler.schedule(turret.aim { 90.0 })
        repeat(40) { tick() }
        assertTrue(turret.encoderFault)
    }

    @Test
    fun aBigStepFromStillNeverReadsAWholeEncoderTurnOff() {
        Scheduler.schedule(turret.aim { 0.0 })
        repeat(110) { tick(10.0) }
        for (target in listOf(71.5, 0.0, 90.0, -90.0, 180.0, -180.0)) {
            // The turret starts 120 ms after the step, turns at 300°/s and then holds still for 300 ms.
            Scheduler.schedule(turret.aim { target })
            repeat(12 + (abs(target - physicalDeg) / 3.0).toInt() + 30) { loop ->
                if (loop >= 12) physicalDeg += (target - physicalDeg).coerceIn(-3.0, 3.0)
                tick(10.0)
                assertEquals("to $target, loop $loop", physicalDeg, turret.measuredDeg, 1e-6)
            }
        }
    }

    @Test
    fun aReadCaughtHalfwayThroughTheWrapIsSkipped() {
        startAt(0.0)
        val volts = encoderVolts()
        moveTo(3.0)
        // The output slews through half its range for one read as it wraps.
        encoder.volts = (volts + RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS / 2).mod(RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS)
        clock.advanceMs(20.0)
        turret.periodic()
        assertEquals(3.0, turret.measuredDeg, 1e-6)
        moveTo(6.0)
        assertEquals(6.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun aMeasuredAngleOutsideTheReachStartsOver() {
        startAt(250.0)
        Scheduler.schedule(turret.aim { 260.0 })
        // The turret really is at 290°: the encoder must have lost count.
        moveTo(290.0)
        assertTrue(turret.measuredDeg.isNaN())
        repeat(60) { tick() }
        assertEquals(260.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun aWorkingEncoderNeverFaults() {
        for (target in listOf(0.0, 90.0, -200.0, 260.0)) {
            Scheduler.schedule(turret.aim { target })
            repeat(11) { tick() } // the servos start 220 ms late
            moveTo(target)
            repeat(40) {
                tick()
                assertFalse(turret.encoderFault)
            }
            assertEquals(target, turret.measuredDeg, 1e-6)
        }
    }

    @Test
    fun aLongStillThenASuddenMoveIsNotAFault() {
        follow = true
        Scheduler.schedule(turret.aim { 0.0 })
        repeat(100) { tick() }
        follow = false
        Scheduler.schedule(turret.aim { 90.0 })
        repeat(6) { tick() } // the servos start 120 ms late
        moveTo(90.0)
        follow = true
        repeat(40) { tick() }
        assertFalse(turret.encoderFault)
        assertEquals(90.0, turret.measuredDeg, 0.5)
    }

    /**
     * Tracks for [seconds] at 10 ms: each command reaches the turret 150 ms
     * late, at 350°/s at most. Images are 50 ms old and show the goal at field
     * angle [goalFieldDeg] when it is within 25° of the camera.
     */
    private fun trackFor(
        seconds: Double,
        turnDegPerS: Double = 0.0,
        stick: Double = 0.0,
        goalFieldDeg: Double? = null,
        jammed: Boolean = false,
        check: (headingDeg: Double) -> Unit = {},
    ) {
        Scheduler.schedule(
            turret.track(
                goal = { seenTx?.let { GoalSighting(listOf(34), it, 10.0, yawDeg = it) } },
                captureNanos = { clock.nanos() - 50_000_000L },
                robotHeading = { Math.toRadians(wrappedHeadingDeg) },
                robotVelocity = { Velocity(0.0, 0.0, Math.toRadians(turnDegPerS)) },
                manual = { stick },
            ),
        )
        val commands = ArrayDeque<Double>()
        val txs = ArrayDeque<Double?>()
        var headingDeg = wrappedHeadingDeg
        repeat((seconds * 100).toInt()) {
            headingDeg += turnDegPerS * 0.01
            wrappedHeadingDeg = wrap(headingDeg)
            if (commands.size >= 15) {
                val command = commands.removeFirst()
                if (!jammed) physicalDeg += (command - physicalDeg).coerceIn(-3.5, 3.5)
            }
            txs.addLast(goalFieldDeg?.let { wrap(physicalDeg + headingDeg - it) }?.takeIf { abs(it) < 25.0 })
            if (txs.size > 5) seenTx = txs.removeFirst()
            tick(10.0)
            commands.addLast((servos[0].position - 0.5) * 589.0)
            check(headingDeg)
        }
    }

    private var seenTx: Double? = null
    private var wrappedHeadingDeg = 0.0
    private fun wrap(deg: Double) = (deg + 180.0).mod(360.0) - 180.0

    private fun startAt(deg: Double) {
        Scheduler.schedule(turret.aim { deg })
        tick()
        moveTo(deg)
        repeat(60) { tick() }
    }

    private fun swings(targets: List<Double>): Int = targets.zipWithNext().count { (a, b) -> abs(b - a) > 180.0 }

    @Test
    fun theStickSwingsTheTurretAroundAtEitherLimit() {
        for (side in listOf(1.0, -1.0)) {
            startAt(side * 260.0)
            val targets = mutableListOf<Double>()
            trackFor(0.5, stick = side) { targets += turret.targetDeg }
            assertEquals(1, swings(targets))
            val aim = turret.targetDeg
            assertTrue(side * aim in -90.0..90.0)
            trackFor(2.0)
            assertEquals(aim, physicalDeg, 1.0)
            assertEquals(physicalDeg, turret.measuredDeg, 1e-6)
            assertFalse(turret.encoderFault)
        }
    }

    @Test
    fun aSpinningRobotKeepsTheTurretsFieldDirection() {
        for (turn in listOf(90.0, -90.0)) {
            wrappedHeadingDeg = 0.0
            startAt(0.0)
            val targets = mutableListOf<Double>()
            var worst = 0.0
            trackFor(12.0, turnDegPerS = turn) {
                targets += turret.targetDeg
                worst = maxOf(worst, abs(turret.targetDeg))
            }
            // Three turns of the robot: the first swing at 270°, then one every 360°.
            assertEquals(3, swings(targets))
            assertTrue(worst <= 270.0)
            trackFor(2.0)
            assertEquals(0.0, wrap(physicalDeg + wrappedHeadingDeg), 2.0)
            assertEquals(physicalDeg, turret.measuredDeg, 1e-6)
            assertFalse(turret.encoderFault)
        }
    }

    @Test
    fun theCameraSwingsAroundAndIsOnTargetOnlyAfterItLands() {
        TurretConfig.cameraDeadbandDeg = 1.0
        for (side in listOf(1.0, -1.0)) {
            wrappedHeadingDeg = 0.0
            seenTx = null
            startAt(side * 250.0)
            val goal = side * 250.0
            trackFor(1.0, goalFieldDeg = goal)
            assertTrue(turret.onTarget)
            val targets = mutableListOf<Double>()
            trackFor(1.0, turnDegPerS = -side * 30.0, goalFieldDeg = goal) { heading ->
                targets += turret.targetDeg
                if (turret.onTarget) assertEquals(0.0, wrap(goal - heading - physicalDeg), 5.0)
                if (abs(turret.targetDeg - physicalDeg) > 30.0) assertFalse(turret.onTarget)
                assertTrue(abs(turret.goalRateDegPerS) < 60.0)
            }
            trackFor(2.0, goalFieldDeg = goal) { targets += turret.targetDeg }
            assertEquals(1, swings(targets))
            assertEquals(AimMode.CAMERA, turret.aimMode)
            assertTrue(turret.onTarget)
            assertEquals(wrap(goal - wrappedHeadingDeg), physicalDeg, 1.5)
            assertFalse(turret.encoderFault)
        }
    }

    @Test
    fun theTurretIsNotNearItsAimAnywhereInASwingWithTheGoalOutOfView() {
        startAt(250.0)
        trackFor(1.0, goalFieldDeg = 250.0)
        assertTrue(turret.nearAim)
        var swinging = 0
        var lostMidSwing = 0
        trackFor(1.0, turnDegPerS = -30.0, goalFieldDeg = 250.0) {
            if (abs(turret.targetDeg - physicalDeg) > 40.0) {
                swinging++
                if (turret.aimErrorDeg.isNaN()) lostMidSwing++
                assertFalse(turret.nearAim)
            }
        }
        assertTrue(swinging > 0)
        assertTrue(lostMidSwing > 0)
        trackFor(2.0, goalFieldDeg = 250.0)
        assertTrue(turret.nearAim)
    }

    @Test
    fun aTurretStillZeroingIsNotNearItsAim() {
        Scheduler.schedule(
            turret.track(
                goal = { null },
                captureNanos = { 0L },
                robotHeading = { 0.0 },
                robotVelocity = { Velocity.zero() },
            ),
        )
        repeat(10) { tick() }
        assertEquals(AimMode.ZEROING, turret.aimMode)
        assertFalse(turret.nearAim)
    }

    @Test
    fun aTurningRobotSwingsTheTurretBeforeTheGoalReachesTheEnd() {
        TurretConfig.leadMs = 200.0
        TurretConfig.maxLeadDeg = 60.0
        wrappedHeadingDeg = 0.0
        startAt(-200.0)
        val targets = mutableListOf<Double>()
        var aimAtSwing = Double.NaN
        trackFor(1.0, turnDegPerS = 150.0) {
            if (targets.isNotEmpty() && abs(turret.targetDeg - targets.last()) > 180.0 && aimAtSwing.isNaN()) aimAtSwing = targets.last() - turret.leadDeg
            targets += turret.targetDeg
        }
        assertEquals(1, swings(targets))
        assertTrue("swung with the aim at $aimAtSwing", aimAtSwing > -255.0)
    }

    @Test
    fun aJammedTurretDoesNotSwing() {
        startAt(200.0)
        val targets = mutableListOf<Double>()
        trackFor(3.0, stick = 1.0, jammed = true) { if (turret.encoderFault) targets += turret.targetDeg }
        assertTrue(turret.encoderFault)
        assertEquals(0, swings(targets))
        assertEquals(200.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun aSmallMoveTheServosHaveNotStartedYetIsNotTrimmed() {
        startAt(0.0)
        var target = 0.0
        Scheduler.schedule(turret.aim { target })
        follow = false
        physicalDeg = 0.0
        repeat(40) { tick() }
        assertEquals(0.0, turret.trimDeg, 1e-9)

        // The servos start 200 ms after the target moves.
        target = 1.8
        repeat(10) {
            tick()
            assertEquals(0.0, turret.trimDeg, 1e-9)
        }
        physicalDeg = 1.8
        repeat(40) { tick() }
        assertEquals(0.0, turret.trimDeg, 1e-9)
    }

    /** True goal angle minus true turret angle, degrees: at the end of the steady motion, then from 0.5 s after it stops. */
    private class Trail(val steadyDeg: Double, val stopped: List<Double>) {
        val worstStoppedDeg get() = stopped.maxOf { abs(it) }
        val lastSecondSwingDeg get() = stopped.takeLast(100).let { it.max() - it.min() }
    }

    /**
     * Closed loop at 10 ms: the robot turns or strafes for 1.5 s and then stops,
     * the turret reaches each command [lagMs] late (at most 450°/s), the
     * camera's images are 50 ms old, and odometry is a loop old.
     */
    private fun simulate(lagMs: Int, lead: Boolean, turnDegPerS: Double = 0.0, strafeInPerS: Double = 0.0): Trail {
        TurretConfig.leadEnabled = lead
        TurretConfig.leadMs = 140.0
        TurretConfig.maxLeadDeg = 10.0
        TurretConfig.cameraDeadbandDeg = 1.0
        var headingDeg = 0.0
        var y = 0.0
        var speed = 0.0
        val goalX = 70.0
        val txs = ArrayDeque<Double>()
        val commands = ArrayDeque<Double>()
        var tx: Double? = null
        var distanceIn = goalX
        var odometryHeadingDeg = 0.0
        var odometryVelocity = Velocity.zero()
        startAt(0.0)
        Scheduler.schedule(
            turret.track(
                goal = { tx?.let { GoalSighting(listOf(34), it, 10.0, yawDeg = it, centred = true, distanceIn = distanceIn) } },
                captureNanos = { clock.nanos() - 50_000_000L },
                robotHeading = { Math.toRadians(odometryHeadingDeg) },
                robotVelocity = { odometryVelocity },
            ),
        )
        var steadyDeg = Double.NaN
        val stopped = mutableListOf<Double>()
        for (loop in 0 until 500) {
            val moving = loop in 50 until 200
            speed += ((if (moving) 1.0 else 0.0) - speed).coerceIn(-0.05, 0.05)
            headingDeg += turnDegPerS * speed * 0.01
            y += strafeInPerS * speed * 0.01
            if (commands.size * 10 >= lagMs) physicalDeg += (commands.removeFirst() - physicalDeg).coerceIn(-4.5, 4.5)

            // The turret's axis is ahead of the robot's centre; the robot strafes along field Y.
            val h = Math.toRadians(headingDeg)
            val axisX = RobotConfig.Turret.AXIS_FORWARD_IN * cos(h)
            val axisY = y + RobotConfig.Turret.AXIS_FORWARD_IN * sin(h)
            val goalDeg = Math.toDegrees(atan2(-axisY, goalX - axisX)) - headingDeg
            txs.addLast(physicalDeg - goalDeg)
            if (txs.size > 5) tx = txs.removeFirst()
            distanceIn = hypot(axisY, goalX - axisX)

            tick(10.0)
            commands.addLast((servos[0].position - 0.5) * 589.0)
            odometryHeadingDeg = headingDeg
            odometryVelocity = Velocity(0.0, strafeInPerS * speed, Math.toRadians(turnDegPerS * speed))
            if (loop == 199) steadyDeg = goalDeg - physicalDeg
            if (loop >= 270) stopped += goalDeg - physicalDeg
        }
        assertFalse(turret.encoderFault)
        return Trail(steadyDeg, stopped)
    }

    /** At rest again, on the goal and not swinging, from 0.5 s after the robot stops. */
    private fun assertSettled(trail: Trail) {
        assertEquals(0.0, trail.worstStoppedDeg, 1.0)
        assertEquals(0.0, trail.lastSecondSwingDeg, 0.1)
    }

    @Test
    fun withoutTheLeadTheTurretTrailsASteadyTurn() {
        assertEquals(-8.8, simulate(lagMs = 140, lead = false, turnDegPerS = 60.0).steadyDeg, 0.5)
    }

    @Test
    fun theLeadKeepsTheTurretOnTheGoalInASteadyTurn() {
        val trail = simulate(lagMs = 140, lead = true, turnDegPerS = 60.0)
        assertEquals(0.0, trail.steadyDeg, 1.5)
        assertSettled(trail)
    }

    @Test
    fun aFasterTurretOnlyRunsALittleAhead() {
        val trail = simulate(lagMs = 100, lead = true, turnDegPerS = 60.0)
        assertEquals(1.5, trail.steadyDeg, 1.0)
        assertSettled(trail)
    }

    @Test
    fun aSlowerTurretOnlyTrailsALittle() {
        val trail = simulate(lagMs = 180, lead = true, turnDegPerS = 60.0)
        assertEquals(-3.3, trail.steadyDeg, 1.0)
        assertSettled(trail)
    }

    @Test
    fun theLeadFollowsTheGoalWhileStrafing() {
        val trail = simulate(lagMs = 140, lead = true, strafeInPerS = 30.0)
        assertEquals(0.0, trail.steadyDeg, 2.5)
        assertSettled(trail)
    }
}
