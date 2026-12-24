package org.firstinspires.ftc.teamcode.vision

import com.pedropathing.math.Pose
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.core.Alliance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class GoalAimTest {

    private val eps = 1e-9

    @Test
    fun noOwnTagsIsNoGoal() {
        assertNull(GoalAim.goal(Alliance.RED, emptyList()))
        assertNull(GoalAim.goal(Alliance.RED, listOf(TagSighting(40, 1.0, 10.0), TagSighting(7, 0.0, 0.0))))
    }

    @Test
    fun goalIsTheAverageOfOneCellsTags() {
        val goal = GoalAim.goal(Alliance.RED, listOf(TagSighting(31, -2.0, 10.0), TagSighting(32, 4.0, 12.0), TagSighting(40, 30.0, 20.0)))!!
        assertEquals(listOf(31, 32), goal.tagIds)
        assertEquals(1.0, goal.txDeg, eps)
        assertEquals(11.0, goal.tyDeg, eps)
    }

    @Test
    fun higherCellWinsWhenBothShow() {
        val tags = listOf(TagSighting(38, -10.0, -5.0), TagSighting(43, 8.0, 15.0), TagSighting(44, 10.0, 15.0))
        assertEquals(listOf(43, 44), GoalAim.goal(Alliance.BLUE, tags)!!.tagIds)
    }

    @Test
    fun upsideDownTagsAreNotTheGoal() {
        val upright = GoalAimConfig.uprightDiagonalDeg
        val lowered = listOf(TagSighting(30, -5.0, 0.0, diagonalDeg = upright + 175.0), TagSighting(31, 5.0, 0.0, diagonalDeg = upright - 170.0))
        assertNull(GoalAim.goal(Alliance.RED, lowered))
        val raised = TagSighting(34, 0.0, 10.0, diagonalDeg = upright + 20.0)
        assertEquals(listOf(34), GoalAim.goal(Alliance.RED, lowered + raised)!!.tagIds)
        assertEquals(listOf(30), GoalAim.goal(Alliance.RED, listOf(TagSighting(30, 0.0, 0.0)))!!.tagIds)
    }

    @Test
    fun hivePivotsSitEitherSideOfTheFieldCentre() {
        assertEquals(58.0, GoalAim.pivot(Alliance.RED).x(), eps)
        assertEquals(83.5, GoalAim.pivot(Alliance.BLUE).x(), eps)
        assertEquals(70.75, GoalAim.pivot(Alliance.BLUE).y(), eps)
    }

    @Test
    fun odometryAimsAtTheCellOnTheRobotsHalf() {
        assertEquals(70.75 - 13.37, GoalAim.odometryGoal(Pose(58.0, 20.0, 0.0), Alliance.RED).y(), eps)
        assertEquals(70.75 + 13.37, GoalAim.odometryGoal(Pose(58.0, 120.0, 0.0), Alliance.RED).y(), eps)
        assertEquals(83.5, GoalAim.odometryGoal(Pose(83.5, 120.0, 0.0), Alliance.BLUE).x(), eps)
    }

    @Test
    fun theCellOnARotatedPoseIsTheRotatedCell() {
        val redCheck = Alliance.RED.poses().of(48.0, 9.0, 180.0)
        val blueCheck = Alliance.BLUE.poses().of(48.0, 9.0, 180.0)
        assertEquals(Cell.RED_AUDIENCE, GoalAim.cellOnHalf(redCheck, Alliance.RED))
        assertEquals(Cell.BLUE_FAR, GoalAim.cellOnHalf(blueCheck, Alliance.BLUE))
    }

    /** The CELL is at (58, 57.38), and the axis 26 mm ahead of the robot's centre. */
    @Test
    fun odometryAimsFromTheTurretsAxis() {
        val ahead = 26.0 / 25.4
        assertEquals(0.0, GoalAim.odometryBearingRad(Pose(58.0, 20.0, PI / 2), Alliance.RED), eps)
        assertEquals(37.38 - ahead, GoalAim.odometryDistanceIn(Pose(58.0, 20.0, PI / 2), Alliance.RED), eps)
        assertEquals(PI / 2 + atan(ahead / 37.38), GoalAim.odometryBearingRad(Pose(58.0, 20.0, 0.0), Alliance.RED), eps)
        assertEquals(hypot(ahead, 37.38), GoalAim.odometryDistanceIn(Pose(58.0, 20.0, 0.0), Alliance.RED), eps)
        assertEquals(PI, abs(GoalAim.odometryBearingRad(Pose(58.0, 20.0, -PI / 2), Alliance.RED)), eps)
        assertEquals(37.38 + ahead, GoalAim.odometryDistanceIn(Pose(58.0, 20.0, -PI / 2), Alliance.RED), eps)
    }

    @Test
    fun odometryAimsAtBluesCellFromTheFarSide() {
        val ahead = 26.0 / 25.4
        assertEquals(-PI / 2 - atan(ahead / 35.88), GoalAim.odometryBearingRad(Pose(83.5, 120.0, 0.0), Alliance.BLUE), eps)
        assertEquals(hypot(ahead, 35.88), GoalAim.odometryDistanceIn(Pose(83.5, 120.0, 0.0), Alliance.BLUE), eps)
    }
}
