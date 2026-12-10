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
        TurretConfig.encoderForwardDeg = 123.0
        TurretConfig.encoderReversed = true
        TurretConfig.trimDeadbandDeg = 1.0
        TurretConfig.maxTrimDeg = 8.0
        TurretConfig.boostGain = 0.0
        TurretConfig.maxBoostDeg = 30.0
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
        encoder.volts = if (unplugged) 0.0 else encoderDeg / 360.0 * RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS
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
    fun aTurretLeftTurnedReadsRightOnceItArrives() {
        physicalDeg = 120.0
        Scheduler.schedule(turret.aim { 0.0 })
        tick()
        // One encoder reading fits every 122.7° of turret: next to 0° it reads as -2.7°.
        assertEquals(120.0 - 360.0 / ratio, turret.measuredDeg, 1e-6)
        moveTo(0.0)
        repeat(15) { tick() }
        assertFalse(turret.encoderFault)
        assertEquals(0.0, turret.measuredDeg, 1e-6)
        assertEquals(0.0, turret.angleDeg, 1e-6)
    }

    /** Turns the turret to [deg] at 300°/s. */
    private fun moveTo(deg: Double) {
        while (abs(deg - physicalDeg) > 1e-9) {
            physicalDeg += (deg - physicalDeg).coerceIn(-6.0, 6.0)
            tick()
        }
    }

    @Test
    fun aJamKeepsTheMeasuredAngleAndEndsWhenTheTurretMoves() {
        // 100, 123 and 245 from the target: where a wrong encoder turn looks closer to it.
        for (stuckDeg in listOf(80.0, 57.0, -65.0)) {
            Scheduler.schedule(turret.aim { stuckDeg })
            moveTo(stuckDeg)
            repeat(40) { tick() }
            assertFalse(turret.encoderFault)
            Scheduler.schedule(turret.aim { 180.0 })
            repeat(100) {
                tick()
                assertEquals(stuckDeg, turret.measuredDeg, 1e-6)
            }
            assertTrue("stuck at $stuckDeg", turret.encoderFault)
            assertTrue(turret.health().contains("possible jam"))
            assertEquals(0.0, turret.trimDeg, 0.0)

            moveTo(180.0)
            assertFalse(turret.encoderFault)
            repeat(40) { tick() }
            assertEquals(180.0, turret.measuredDeg, 1e-6)
            assertEquals(180.0, turret.angleDeg, 1e-6)
        }
    }

    @Test
    fun aTurretStuckFromTheStartIsAFault() {
        physicalDeg = 40.0
        Scheduler.schedule(turret.aim { 0.0 })
        repeat(40) { tick() }
        assertTrue(turret.encoderFault)
        assertEquals(40.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun beforeStartThereIsNoFault() {
        physicalDeg = 40.0
        repeat(100) {
            clock.advanceMs(20.0)
            encoder.volts = (-physicalDeg * ratio + TurretConfig.encoderForwardDeg).mod(360.0) / 360.0 * RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS
            turret.periodic()
        }
        assertFalse(turret.encoderFault)
    }

    @Test
    fun recalibratingStartsTheEncoderOver() {
        physicalDeg = 80.0
        Scheduler.schedule(turret.aim { 0.0 })
        repeat(40) { tick() }
        assertTrue(turret.encoderFault)
        TurretConfig.encoderForwardDeg = turret.encoderRawDeg
        physicalDeg = 0.0
        turret.recalibrated()
        repeat(40) { tick() }
        assertFalse(turret.encoderFault)
        assertEquals(0.0, turret.measuredDeg, 1e-6)
    }

    @Test
    fun theTrimCorrectsAServoThatStopsShort() {
        follow = true
        servoErrorDeg = -3.0
        Scheduler.schedule(turret.aim { 30.0 })
        repeat(400) { tick() }
        assertEquals(3.0, turret.trimDeg, 1e-6)
        assertEquals(30.0, turret.measuredDeg, 1e-6)
    }

    /**
     * Runs [seconds] at 10 ms with the servos starting 220 ms late and stopping
     * [servoErrorDeg] off, [playDeg] to the near side of where they were sent.
     * Returns every trim.
     */
    private fun settle(seconds: Double, playDeg: Double, commands: ArrayDeque<Double>): List<Double> =
        List((seconds * 100).toInt()) {
            if (commands.size >= 22) {
                val to = commands.removeFirst() + servoErrorDeg
                val rest = physicalDeg.coerceIn(to - playDeg, to + playDeg)
                physicalDeg += (rest - physicalDeg).coerceIn(-3.5, 3.5)
            }
            tick(10.0)
            commands.addLast((servos[0].position - 0.5) * 589.0)
            turret.trimDeg
        }

    @Test
    fun theTrimSnapsTheTurretOntoItsTarget() {
        servoErrorDeg = 5.0
        val commands = ArrayDeque<Double>()
        for (target in listOf(0.0, 90.0, -90.0, -80.0, 8.0)) {
            Scheduler.schedule(turret.aim { target })
            settle(2.5, playDeg = 0.0, commands)
            assertEquals("to $target", target, physicalDeg, 1.0)
            assertEquals(-5.0, turret.trimDeg, 1.0)
        }
    }

    @Test
    fun theBoostPushesPastTheTargetOnlyWhileTheTurretIsShort() {
        TurretConfig.boostGain = 0.5
        fun commandDeg() = (servos[0].position - 0.5) * 589.0
        startAt(0.0)
        Scheduler.schedule(turret.aim { 10.0 })
        tick()
        tick()
        assertEquals(15.0, commandDeg(), 1e-6)
        TurretConfig.boostGain = 5.0
        tick()
        assertEquals(40.0, commandDeg(), 1e-6)
        moveTo(10.0)
        tick()
        assertEquals(10.0, commandDeg(), 1e-6)

        // Never past the travel, and not on a long move.
        startAt(260.0)
        Scheduler.schedule(turret.aim { 270.0 })
        repeat(2) { tick() }
        assertEquals(270.0, commandDeg(), 1e-6)
        Scheduler.schedule(turret.aim { 190.0 })
        repeat(2) { tick() }
        assertEquals(190.0, commandDeg(), 1e-6)
    }

    @Test
    fun theTrimStillLandsTheTurretWithTheBoostOn() {
        TurretConfig.boostGain = 0.3
        servoErrorDeg = 5.0
        val commands = ArrayDeque<Double>()
        Scheduler.schedule(turret.aim { 30.0 })
        settle(2.5, playDeg = 0.0, commands)
        assertEquals(30.0, physicalDeg, 1.0)
        assertEquals(1, settle(2.0, playDeg = 0.0, commands).distinct().size)
    }

    @Test
    fun theTrimSettlesAcrossPlayAndThenStaysPut() {
        servoErrorDeg = 2.0
        val commands = ArrayDeque<Double>()
        for (target in listOf(0.0, 90.0, -90.0, 0.0)) {
            Scheduler.schedule(turret.aim { target })
            settle(4.0, playDeg = 3.0, commands)
            assertEquals("to $target", target, physicalDeg, 1.0)
            assertEquals(1, settle(2.0, playDeg = 3.0, commands).distinct().size)
        }
    }

    @Test
    fun atTheEndOfTheServosTheTrimDoesNotWindUp() {
        TurretConfig.forwardPosition = 0.4
        servoErrorDeg = 5.0 + 0.1 * 589.0
        val commands = ArrayDeque<Double>()
        Scheduler.schedule(turret.aim { -300.0 })
        repeat(3) { settle(1.0, playDeg = 0.0, commands) }
        assertEquals(0.0, servos[0].position, 0.0)
        assertTrue(turret.measuredDeg > turret.targetDeg + 4.0)
        assertEquals(0.0, turret.trimDeg, 0.0)
    }

    @Test
    fun aNewTargetIsNotTakenForAnError() {
        val commands = ArrayDeque<Double>()
        Scheduler.schedule(turret.aim { 0.0 })
        settle(1.0, playDeg = 0.0, commands)
        Scheduler.schedule(turret.aim { 10.0 })
        assertEquals(listOf(0.0), settle(1.0, playDeg = 0.0, commands).distinct())
    }

    @Test
    fun theTrimLeavesATinyErrorAlone() {
        follow = true
        servoErrorDeg = -0.8
        Scheduler.schedule(turret.aim { 30.0 })
        repeat(200) { tick() }
        assertEquals(0.0, turret.trimDeg, 0.0)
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
                robotVelocity = { Velocity.zero() },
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
        assertEquals(0.0, turret.trimDeg, 1e-9)
        assertEquals(90.0, turret.angleDeg, 1e-9)
    }

    @Test
    fun aBigStepFromStillNeverReadsAWholeEncoderTurnOff() {
        Scheduler.schedule(turret.aim { 0.0 })
        repeat(30) { tick(10.0) }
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
                goal = { seenTx?.let { GoalSighting(listOf(34), it, 10.0) } },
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
        repeat(40) { tick() }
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
    fun aJammedTurretDoesNotSwing() {
        startAt(200.0)
        val targets = mutableListOf<Double>()
        trackFor(3.0, stick = 1.0, jammed = true) { if (turret.encoderFault) targets += turret.targetDeg }
        assertTrue(turret.encoderFault)
        assertEquals(0, swings(targets))
        assertEquals(200.0, turret.measuredDeg, 1e-6)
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
        physicalDeg = 0.0
        Scheduler.schedule(
            turret.track(
                goal = { tx?.let { GoalSighting(listOf(34), it, 10.0, centred = true, distanceIn = distanceIn) } },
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
