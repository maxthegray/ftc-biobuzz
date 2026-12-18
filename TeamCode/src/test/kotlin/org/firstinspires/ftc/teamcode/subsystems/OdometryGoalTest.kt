package org.firstinspires.ftc.teamcode.subsystems

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.vision.Cell
import org.firstinspires.ftc.teamcode.vision.GoalAim
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Test

/** The remembered goal is aimed at only from its own half; across, our CELL on the robot's half. */
class OdometryGoalTest {

    private val learnedFar = Pose(57.5, 84.3, 0.0)

    @Test
    fun onTheRememberedCellsHalfAimsAtWhatWasLearned() {
        assertSame(learnedFar, OdometryGoalSubsystem.target(Cell.RED_FAR, learnedFar, Pose(40.0, 110.0, 0.0)))
    }

    @Test
    fun onTheOtherHalfAimsAtOurCellOnTheRobotsHalf() {
        val robot = Pose(40.0, 20.0, 0.0)
        val t = OdometryGoalSubsystem.target(Cell.RED_FAR, learnedFar, robot)
        val audience = GoalAim.odometryGoal(robot, Alliance.RED)
        assertEquals(audience.x(), t.x(), 1e-9)
        assertEquals(audience.y(), t.y(), 1e-9)
        assertEquals(GoalAim.pivot(Alliance.RED).y() - 13.37, t.y(), 1e-9)
    }

    @Test
    fun aRememberedAudienceCellSwitchesToTheFarCellPastTheCentreLine() {
        val robot = Pose(40.0, 120.0, 0.0)
        val t = OdometryGoalSubsystem.target(Cell.RED_AUDIENCE, Pose(57.5, 57.4, 0.0), robot)
        assertEquals(GoalAim.pivot(Alliance.RED).y() + 13.37, t.y(), 1e-9)
    }
}
