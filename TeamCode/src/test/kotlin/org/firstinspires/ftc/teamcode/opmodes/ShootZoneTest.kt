package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.math.Pose
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ShootZoneTest {
    private val midfield = Pose(29.0, 60.0)
    private val audience = Pose(45.0, 30.0)
    private val far = Pose(45.0, 116.0)

    @Test
    fun aGoodPoseRefusesOnlyOutsideTheZones() {
        assertTrue(outsideShootZones(midfield, poseKnown = true, tagsOffByIn = 1.0))
        assertFalse(outsideShootZones(audience, poseKnown = true, tagsOffByIn = 1.0))
        assertFalse(outsideShootZones(far, poseKnown = true, tagsOffByIn = 1.0))
    }

    @Test
    fun aKnownPoseCountsWithNoTagsInView() {
        assertTrue(outsideShootZones(midfield, poseKnown = true, tagsOffByIn = Double.NaN))
    }

    @Test
    fun anUnknownPoseNeverRefuses() {
        assertFalse(outsideShootZones(midfield, poseKnown = false, tagsOffByIn = Double.NaN))
    }

    /** Log 20261220-121431: auto's handoff said (29, 60) while the tags put the robot at (44, 116). */
    @Test
    fun aPoseTheTagsDisagreeWithNeverRefuses() {
        assertFalse(outsideShootZones(midfield, poseKnown = true, tagsOffByIn = 52.9))
    }
}
