package org.firstinspires.ftc.teamcode.core

import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import org.firstinspires.ftc.teamcode.RobotConfig
import org.junit.Assert.assertEquals
import org.junit.Test

class AllianceTest {

    private val eps = 1e-9

    private fun assertPose(expected: Pose, actual: Pose) {
        assertEquals("x", expected.x(), actual.x(), eps)
        assertEquals("y", expected.y(), actual.y(), eps)
        assertEquals("heading", expected.heading(), actual.heading(), eps)
    }

    @Test
    fun redIsIdentity() {
        val p = Pose(12.0, 34.0, 1.25)
        assertPose(p, Alliance.RED.mirror(p))
    }

    @Test
    fun blueRotatesAboutTheFieldCentre() {
        val l = RobotConfig.Field.LENGTH_INCHES
        assertPose(Pose(l - 10.0, l - 30.0, Math.PI), Alliance.BLUE.mirror(Pose(10.0, 30.0, 0.0)))
    }

    @Test
    fun mirroringTwiceIsTheIdentity() {
        val p = Pose(48.0, 96.0, 2.0)
        assertPose(p, Alliance.BLUE.mirror(Alliance.BLUE.mirror(p)))
    }

    @Test
    fun headingMirrorMatchesPoseMirrorHeading() {
        val p = Pose(20.0, 40.0, 0.7)
        val difference = Alliance.BLUE.mirror(p).heading() - Alliance.BLUE.mirror(p.heading())
        assertEquals(0.0, Angle.normalizeSigned(difference), eps)
        assertEquals(1.25, Alliance.RED.mirror(1.25), eps)
    }

    @Test
    fun poseFactoryTakesDegreesAndAppliesTheAllianceTransform() {
        val l = RobotConfig.Field.LENGTH_INCHES
        assertPose(Pose(8.0, 56.0, Math.PI / 2), Alliance.RED.poses().of(8.0, 56.0, 90.0))
        assertPose(Alliance.BLUE.mirror(Pose(8.0, 56.0, Math.PI / 2)), Alliance.BLUE.poses().of(8.0, 56.0, 90.0))
        assertEquals(l - 8.0, Alliance.BLUE.poses().of(8.0, 56.0, 90.0).x(), eps)
    }
}
