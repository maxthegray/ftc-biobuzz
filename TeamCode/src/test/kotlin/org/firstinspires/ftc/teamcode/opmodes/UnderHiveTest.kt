package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class UnderHiveTest {
    private val under = Pose(75.0, 72.0)

    @Test
    fun refusesUnderTheHive() {
        assertTrue(underHive(under, poseKnown = true, tagsOffByIn = 1.0))
        assertTrue(underHive(under, poseKnown = true, tagsOffByIn = Double.NaN))
    }

    /** The nearest normal shots of the Dec 20 matches, 4 in further in for a pose that is off. */
    @Test
    fun theClosestRealShotsWork() {
        for (y in listOf(87.2, 83.5)) {
            val shot = Pose(67.6, y)
            assertFalse(underHive(shot, poseKnown = true, tagsOffByIn = 1.0))
            assertFalse(underHive(Alliance.BLUE.mirror(shot), poseKnown = true, tagsOffByIn = 1.0))
        }
    }

    @Test
    fun besideTheHiveWorks() {
        assertFalse(underHive(Pose(42.3, 67.9), poseKnown = true, tagsOffByIn = 1.0))
        assertFalse(underHive(Pose(105.5, 64.5), poseKnown = true, tagsOffByIn = 1.0))
    }

    @Test
    fun aPoseThatCannotBeTrustedNeverRefuses() {
        assertFalse(underHive(under, poseKnown = false, tagsOffByIn = Double.NaN))
        assertFalse(underHive(under, poseKnown = true, tagsOffByIn = 52.9))
    }
}
