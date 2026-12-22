package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.TeleopInput
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * Every op-mode starts from its own start pose, whatever the Pinpoint still
 * holds from the previous run. One [PedroDriveFixture.OdometryProbe] is shared
 * between runs to model the same device across op-modes.
 */
class FreshLocalizationTest {

    @Before
    fun clearHandoff() = PoseHandoff.clear()

    @After
    fun resetEvents() = Events.reset()

    private class Run(
        odometry: PedroDriveFixture.OdometryProbe,
        startingPose: Pose = Pose.zero(),
        handoffAlliance: Alliance? = null,
    ) {
        val hardware = PedroDriveFixture(localizer = odometry)
        val robot = Robot(hardware.hardwareMap, hardware.clock)
        val drive = robot.register(hardware.drive)
        val localizer = robot.register(
            LocalizerSubsystem(
                hardware.follower,
                hardware.clock,
                isFollowing = drive::isFollowing,
                onFault = {},
                onStatusFault = {},
                startingPose = startingPose,
                handoffAlliance = handoffAlliance,
            ),
        )
        var input = TeleopInput(0.0, 0.0, 0.0)

        init {
            drive.defaultCommand = drive.teleopCommand { input }
            hardware.clearWrites()
        }

        /**
         * INIT pressed, then [ticks] init-loop iterations. Returns, per tick, the
         * pose the robot code sees and whether the localizer reports ready.
         */
        fun init(ticks: Int = 1): List<Pair<Pose, Boolean>> {
            robot.init()
            return List(ticks) {
                hardware.clock.advanceMs(20.0)
                robot.initTick()
                drive.pose to localizer.ready
            }
        }

        fun startAndDrive(to: Pose, ticks: Int = 3) {
            robot.start()
            input = TeleopInput(0.5, 0.0, 0.0)
            repeat(ticks) {
                hardware.clock.advanceMs(20.0)
                robot.loop()
            }
            hardware.localizer.measuredPose = to
            hardware.clock.advanceMs(20.0)
            robot.loop()
        }
    }

    private fun assertPose(expected: Pose, actual: Pose) =
        assertArrayEquals(
            doubleArrayOf(expected.x(), expected.y(), expected.heading()),
            doubleArrayOf(actual.x(), actual.y(), actual.heading()),
            1e-9,
        )

    @Test
    fun consecutiveTeleopRunsEachStartAtZero() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        val first = Run(pinpoint)
        first.init()
        first.startAndDrive(to = Pose(30.0, 10.0, 1.2))
        first.robot.stop()
        assertPose(Pose(30.0, 10.0, 1.2), pinpoint.devicePose)

        // The first read after the reset is a sample from before it.
        pinpoint.staleReadsAfterSetPose = 1
        val second = Run(pinpoint)
        val writesBefore = pinpoint.setPoseCalls.size
        val ticks = second.init(ticks = 3)
        // The stale read is rejected and the reset re-written before anything sees it.
        ticks.forEach { assertPose(Pose.zero(), it.first) }
        assertEquals(listOf(false, true, true), ticks.map { it.second })
        // One write at INIT, one re-write after the stale read.
        assertEquals(2, pinpoint.setPoseCalls.size - writesBefore)
        assertTrue(pinpoint.setPoseCalls.takeLast(2).all { it.x() == 0.0 && it.y() == 0.0 && it.heading() == 0.0 })
        // INIT reads and writes the pose; it never commands the motors.
        assertTrue(second.hardware.motors.all { it.writes.isEmpty() })

        second.robot.start()
        second.robot.loop()
        assertPose(Pose.zero(), second.drive.pose)
        assertArrayEquals(DoubleArray(4), second.hardware.powers(), 0.0)
    }

    @Test
    fun healthyAutoHandsItsFinalPoseToTheNextTeleop() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        val auto = Run(pinpoint, startingPose = Pose(8.0, 56.0, Math.PI / 2), handoffAlliance = Alliance.RED)
        auto.init()
        auto.startAndDrive(to = Pose(40.0, 60.0, Math.PI))
        auto.robot.stop()

        val taken = PoseHandoff.take(Alliance.RED, auto.hardware.clock.nanos())
        assertPose(Pose(40.0, 60.0, Math.PI), taken.pose!!)
        val teleop = Run(pinpoint, startingPose = taken.pose!!)
        teleop.init()
        assertTrue(teleop.localizer.ready)
        assertPose(Pose(40.0, 60.0, Math.PI), teleop.drive.pose)
    }

    /** What a RED auto hands over when stopped at [velocity], and the events it recorded. */
    private fun handoffAfterStoppingAt(velocity: Velocity): Pair<Pose?, List<String>> {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        val auto = Run(pinpoint, startingPose = Pose(8.0, 56.0, 0.0), handoffAlliance = Alliance.RED)
        val events = mutableListOf<String>()
        Events.sink = events::add
        auto.init()
        pinpoint.measuredVelocity = velocity
        auto.startAndDrive(to = Pose(20.0, 54.5, 0.56))
        auto.robot.stop()
        return PoseHandoff.take(Alliance.RED, auto.hardware.clock.nanos()).pose to events
    }

    /** Log 20261220-120903: stopped at 40 in/s and -143°/s, it coasted about 15 in and 60° further. */
    @Test
    fun autoStoppedWhileDrivingHandsNothingOver() {
        val (pose, events) = handoffAfterStoppingAt(Velocity(-17.0, 36.7, 0.0))
        assertNull(pose)
        assertEquals(listOf("NO POSE HANDOFF: auto stopped at 40 in/s, turning 0 deg/s"), events.filter { "HANDOFF" in it })
    }

    @Test
    fun autoStoppedWhileSpinningHandsNothingOver() {
        val (pose, events) = handoffAfterStoppingAt(Velocity(0.0, 0.0, Math.toRadians(-143.0)))
        assertNull(pose)
        assertEquals(listOf("NO POSE HANDOFF: auto stopped at 0 in/s, turning -143 deg/s"), events.filter { "HANDOFF" in it })
    }

    /** The fastest a parked auto was still moving at its end in the Dec 19-20 logs. */
    @Test
    fun autoStillSettlingAtItsParkHandsItsPoseOver() {
        val (pose, events) = handoffAfterStoppingAt(Velocity(10.0, 0.0, Math.toRadians(-27.0)))
        assertPose(Pose(20.0, 54.5, 0.56), pose!!)
        assertTrue(events.none { "HANDOFF" in it })
    }

    @Test
    fun autoWithAFaultedLocalizerHandsNothingOver() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        val auto = Run(pinpoint, startingPose = Pose(8.0, 56.0, 0.0), handoffAlliance = Alliance.RED)
        auto.init()
        auto.startAndDrive(to = Pose(Double.NaN, 60.0, 0.0))
        assertTrue(auto.localizer.fault != null)
        auto.robot.stop()

        assertNull(PoseHandoff.take(Alliance.RED, auto.hardware.clock.nanos()).pose)
    }

    @Test
    fun autoWhoseStartPoseWasNeverConfirmedHandsNothingOver() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        pinpoint.staleReadsAfterSetPose = Int.MAX_VALUE
        val auto = Run(pinpoint, startingPose = Pose(8.0, 56.0, 0.0), handoffAlliance = Alliance.RED)
        auto.robot.init()
        auto.robot.stop()

        assertNull(PoseHandoff.take(Alliance.RED, auto.hardware.clock.nanos()).pose)
    }

    @Test
    fun teleopAfterAutonomousDoesNotInheritTheAutonomousPose() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        val auto = Run(pinpoint, startingPose = Pose(8.0, 56.0, Math.PI / 2))
        auto.init()
        assertPose(Pose(8.0, 56.0, Math.PI / 2), auto.drive.pose)
        auto.startAndDrive(to = Pose(40.0, 60.0, Math.PI))
        auto.robot.stop()
        // No handoffAlliance: nothing is saved.
        assertNull(PoseHandoff.take(Alliance.RED, auto.hardware.clock.nanos()).pose)

        val teleop = Run(pinpoint)
        teleop.init()
        assertTrue(teleop.localizer.ready)
        assertPose(Pose.zero(), teleop.drive.pose)
        assertPose(Pose.zero(), pinpoint.devicePose)
    }

    @Test
    fun poseLeftByACrashedRunIsNeverReportedAsReady() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        val crashed = Run(pinpoint)
        crashed.init()
        crashed.startAndDrive(to = Pose(50.0, -20.0, 2.0))
        // No stop(): the previous op-mode died with the device holding its pose,
        // and it keeps returning old samples for a while after the next write.
        pinpoint.staleReadsAfterSetPose = 3

        val next = Run(pinpoint)
        next.robot.init()
        repeat(3) {
            next.hardware.clock.advanceMs(20.0)
            next.robot.initTick()
            assertFalse(next.localizer.ready)
            assertTrue(next.localizer.health().startsWith("waiting for start pose"))
        }
        next.hardware.clock.advanceMs(20.0)
        next.robot.initTick()
        assertTrue(next.localizer.ready)
        assertPose(Pose.zero(), next.drive.pose)
        assertNull(next.localizer.fault)
        assertTrue(next.hardware.motors.all { it.writes.isEmpty() })
    }

    @Test
    fun explicitAutonomousStartPoseWinsOverStaleSamples() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        pinpoint.measuredPose = Pose(100.0, 30.0, 1.0)
        pinpoint.staleReadsAfterSetPose = 2
        val start = Pose(8.0, 56.0, Math.PI / 2)

        val auto = Run(pinpoint, startingPose = start)
        val ticks = auto.init(ticks = 4)
        ticks.forEach { assertPose(start, it.first) }
        assertEquals(listOf(false, false, true, true), ticks.map { it.second })
        // Only the start pose is ever written: no zero, no restore.
        assertTrue(pinpoint.setPoseCalls.isNotEmpty())
        assertTrue(pinpoint.setPoseCalls.all { it.x() == start.x() && it.y() == start.y() && it.heading() == start.heading() })
        assertTrue(auto.hardware.motors.all { it.writes.isEmpty() })
    }

    @Test
    fun startPressedBeforeConfirmationKeepsReassertingTheStartPose() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        pinpoint.measuredPose = Pose(100.0, 30.0, 1.0)
        pinpoint.staleReadsAfterSetPose = 1
        val run = Run(pinpoint)
        run.robot.init()
        run.robot.start()
        repeat(3) {
            run.hardware.clock.advanceMs(20.0)
            run.robot.loop()
        }
        assertTrue(run.localizer.ready)
        assertPose(Pose.zero(), run.drive.pose)
    }

    @Test
    fun nudgingTheRobotLateInInitSnapsBackToTheStartPoseWithoutAFault() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        val start = Pose(8.0, 56.0, 0.0)
        val run = Run(pinpoint, start)
        run.init(ticks = 300)
        assertTrue(run.localizer.ready)

        pinpoint.measuredPose = Pose(9.0, 56.0, 0.05)
        repeat(2) {
            run.hardware.clock.advanceMs(20.0)
            run.robot.initTick()
        }
        assertNull(run.localizer.fault)
        assertNull(run.localizer.statusFault)
        assertTrue(run.localizer.ready)
        assertPose(start, run.drive.pose)
    }

    @Test
    fun aPinpointThatNeverAcceptsTheStartPoseFaults() {
        val pinpoint = PedroDriveFixture.OdometryProbe()
        pinpoint.measuredPose = Pose(100.0, 30.0, 1.0)
        pinpoint.staleReadsAfterSetPose = Int.MAX_VALUE
        val run = Run(pinpoint)
        run.robot.init()
        repeat(260) {
            run.hardware.clock.advanceMs(20.0)
            run.robot.initTick()
        }
        assertFalse(run.localizer.ready)
        assertNull(run.localizer.fault)
        assertTrue(run.localizer.statusFault!!.startsWith("start pose not confirmed"))
        assertEquals(0, run.hardware.motors.sumOf { it.writes.size })
    }
}
