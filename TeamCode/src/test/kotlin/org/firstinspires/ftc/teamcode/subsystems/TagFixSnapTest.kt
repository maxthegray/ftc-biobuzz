package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import kotlin.math.cos
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Robot
import org.firstinspires.ftc.teamcode.core.sim.AnalogProbe
import org.firstinspires.ftc.teamcode.core.sim.ServoProbe
import org.firstinspires.ftc.teamcode.vision.Level
import org.firstinspires.ftc.teamcode.vision.TagFix
import org.firstinspires.ftc.teamcode.vision.TagSighting
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/** The first tag fix snaps only after five fresh frames in a row agree. */
class TagFixSnapTest {

    private val robotX = 40.0
    private val robotY = 30.0
    private val headingRad = Math.toRadians(95.0)

    private val hardware = PedroDriveFixture()
    private val robot = Robot(hardware.hardwareMap, hardware.clock)
    private val drive = robot.register(hardware.drive)
    private val localizer = robot.register(
        LocalizerSubsystem(hardware.follower, hardware.clock, onFault = {}, onStatusFault = {}, startingPose = Pose(robotX, robotY, headingRad)),
    )
    private val limelight = LimelightSubsystem()
    private var headingKnown = true
    private val tagFix = TagFixSubsystem(limelight, TurretSubsystem(hardware.clock), drive, localizer, hardware.clock) { headingKnown }
    private var nextFrame = 1_000_000L

    @Before
    fun start() {
        robot.init()
        repeat(3) {
            hardware.clock.advanceMs(20.0)
            robot.initTick()
        }
        assertTrue(localizer.ready)
        robot.start()
        tick()
    }

    /** What the camera reports for raised tag [id] seen from the robot (turret at 0°). */
    private fun sighting(id: Int): TagSighting {
        val tag = TagFix.tagField(id, raised = true)!!
        val dx = tag.x - robotX
        val dy = tag.y - robotY
        val forward = dx * cos(headingRad) + dy * sin(headingRad) - RobotConfig.Turret.AXIS_FORWARD_IN
        val left = -dx * sin(headingRad) + dy * cos(headingRad)
        val level = Level(forward - RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN, left, TagFix.RAISED_HEIGHT_IN - RobotConfig.Turret.LENS_HEIGHT_IN)
        return TagSighting(id, 0.0, 0.0, level.toCamera())
    }

    private val good = (34..37).map { sighting(it) }

    private fun tick() {
        hardware.clock.advanceMs(20.0)
        robot.loop()
        tagFix.periodic()
    }

    private fun frame(tags: List<TagSighting> = good) {
        limelight.tags = tags
        limelight.frameNanos = nextFrame++
        tick()
    }

    private fun stale() {
        limelight.tags = emptyList()
        limelight.frameNanos = 0L
        tick()
    }

    @Test
    fun fiveAgreeingFramesSnap() {
        repeat(4) { frame() }
        assertEquals("agreeing 4/5", tagFix.status)
        frame()
        assertTrue(tagFix.snapped)
    }

    @Test
    fun aRejectedFrameRestartsTheCount() {
        repeat(4) { frame() }
        frame(good.take(1))
        assertEquals("one tag", tagFix.status)
        repeat(4) { frame() }
        assertFalse(tagFix.snapped)
        frame()
        assertTrue(tagFix.snapped)
    }

    @Test
    fun aBlockedFrameRestartsTheCount() {
        repeat(4) { frame() }
        headingKnown = false
        frame()
        assertEquals("press Triangle first", tagFix.status)
        headingKnown = true
        repeat(4) { frame() }
        assertFalse(tagFix.snapped)
        frame()
        assertTrue(tagFix.snapped)
    }

    @Test
    fun staleObservationsRestartTheCount() {
        repeat(4) { frame() }
        stale()
        repeat(4) { frame() }
        assertFalse(tagFix.snapped)
        frame()
        assertTrue(tagFix.snapped)
    }

    @Test
    fun rereadingTheSameFrameNeitherCountsNorResets() {
        repeat(4) { frame() }
        repeat(10) { tick() }
        assertEquals("agreeing 4/5", tagFix.status)
        assertFalse(tagFix.snapped)
        frame()
        assertTrue(tagFix.snapped)
    }

    /** Log 20261219-224007: while the turret still turned to the front, taken as 0°, 50 frames agreed on a spot 37 in off. */
    @Test
    fun aTurretStillZeroingBlocksTheSnap() {
        val encoder = AnalogProbe()
        RobotConfig.Turret.SERVOS.forEach { hardware.hardwareMap.put(it, ServoProbe().device) }
        hardware.hardwareMap.put(RobotConfig.Turret.ENCODER, encoder.device)
        val turret = TurretSubsystem(hardware.clock)
        turret.init(hardware.hardwareMap)
        val fix = TagFixSubsystem(limelight, turret, drive, localizer, hardware.clock) { headingKnown }
        Scheduler.schedule(
            turret.track(goal = { null }, captureNanos = { 0L }, robotHeading = { headingRad }, robotVelocity = { Velocity.zero() }),
        )
        fun turretFrame(volts: Double) {
            encoder.volts = volts
            turret.periodic()
            frame()
            turret.writeHardware()
            fix.periodic()
        }

        repeat(50) { turretFrame(volts = 1.0 + 0.02 * it) }
        assertEquals(AimMode.ZEROING, turret.aimMode)
        assertEquals("turret zeroing", fix.status)
        assertFalse(fix.snapped)

        repeat(60) { turretFrame(volts = 2.0) }
        assertEquals(0.0, turret.measuredDeg, 1e-6)
        assertTrue(fix.snapped)
    }
}
