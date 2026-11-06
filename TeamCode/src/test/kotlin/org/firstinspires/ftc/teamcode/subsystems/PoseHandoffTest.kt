package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Before
import org.junit.Test

class PoseHandoffTest {

    private val pose = Pose(16.0, 106.0, Math.PI / 2)

    @Before
    fun clear() = PoseHandoff.clear()

    @Test
    fun nothingSavedMeansNoPose() {
        assertNull(PoseHandoff.take(Alliance.RED, 0L).pose)
    }

    @Test
    fun sameAllianceWithinTheLimitGetsThePose() {
        PoseHandoff.save(pose, Alliance.RED, 0L)
        assertEquals(pose, PoseHandoff.take(Alliance.RED, PoseHandoff.MAX_AGE_NS).pose)
    }

    @Test
    fun otherAllianceGetsNothing() {
        PoseHandoff.save(pose, Alliance.RED, 0L)
        val taken = PoseHandoff.take(Alliance.BLUE, 1L)
        assertNull(taken.pose)
        assertEquals("auto was RED", taken.note)
    }

    @Test
    fun tooOldGetsNothing() {
        PoseHandoff.save(pose, Alliance.RED, 0L)
        assertNull(PoseHandoff.take(Alliance.RED, PoseHandoff.MAX_AGE_NS + 1).pose)
    }

    @Test
    fun aPoseIsUsedOnlyOnceEvenWhenRejected() {
        PoseHandoff.save(pose, Alliance.RED, 0L)
        PoseHandoff.take(Alliance.BLUE, 1L)
        assertNull(PoseHandoff.take(Alliance.RED, 2L).pose)

        PoseHandoff.save(pose, Alliance.RED, 0L)
        PoseHandoff.take(Alliance.RED, 1L)
        assertNull(PoseHandoff.take(Alliance.RED, 2L).pose)
    }
}
