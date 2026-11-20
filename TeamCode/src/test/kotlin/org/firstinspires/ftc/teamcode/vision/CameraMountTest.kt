package org.firstinspires.ftc.teamcode.vision

import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.junit.Assert.assertEquals
import org.junit.Test

class CameraMountTest {

    private val pitch = Math.toRadians(RobotConfig.Turret.CAMERA_PITCH_UP_DEG)

    /** Where a camera pitched up by the mount sees a point [forwardIn] ahead of the lens, [upIn] above it and [rightIn] to the right. */
    private fun seen(forwardIn: Double, upIn: Double, rightIn: Double) = CameraPoint(
        x = rightIn,
        y = forwardIn * sin(pitch) - upIn * cos(pitch),
        z = forwardIn * cos(pitch) + upIn * sin(pitch),
    )

    @Test
    fun theMountMatchesTheCad() {
        assertEquals(26.0 / 25.4, RobotConfig.Turret.AXIS_FORWARD_IN, 1e-12)
        assertEquals(120.0 / 25.4, RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN, 1e-12)
        assertEquals(338.814 / 25.4, RobotConfig.Turret.LENS_HEIGHT_IN, 1e-12)
        assertEquals(40.0, RobotConfig.Turret.CAMERA_PITCH_UP_DEG, 0.0)
    }

    @Test
    fun aPointAlongTheLineOfSightIsFortyDegreesUp() {
        val p = CameraPoint(0.0, 0.0, 100.0)
        assertEquals(RobotConfig.Turret.LENS_HEIGHT_IN + 100.0 * sin(pitch), p.heightIn, 1e-9)
        assertEquals(100.0 * cos(pitch) + RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN, p.distanceFromTurretIn, 1e-9)
    }

    @Test
    fun heightAndDistanceComeBackFromWhatTheCameraSees() {
        val p = seen(forwardIn = 90.0, upIn = 42.0, rightIn = 12.0)
        assertEquals(RobotConfig.Turret.LENS_HEIGHT_IN + 42.0, p.heightIn, 1e-9)
        assertEquals(hypot(90.0 + RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN, 12.0), p.distanceFromTurretIn, 1e-9)
    }

    @Test
    fun aPointHigherInTheImageIsHigherOnTheField() {
        assertEquals(true, CameraPoint(0.0, -10.0, 60.0).heightIn > CameraPoint(0.0, 0.0, 60.0).heightIn)
    }
}
