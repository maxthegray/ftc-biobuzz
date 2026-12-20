package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.ElapsedTime
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.RobotConfig

/**
 * Puts the hood servo anywhere, for re-seating the hood. Start holds it at
 * [RobotConfig.Shooter.HOOD_MIN]. On either gamepad: **left stick Y** moves it
 * freely over the whole servo range (up to [STICK_PER_S] a second), **dpad
 * up / down** ±0.01, **dpad right / left** ±0.001, **Triangle** to
 * [RobotConfig.Shooter.HOOD_MAX] (the highest the shots use) and **Cross** to
 * [RobotConfig.Shooter.HOOD_MIN] (flat). Nothing else runs. Past the shot
 * range the hood can hit its ends: go there only with it disengaged.
 */
@TeleOp(name = "Hood Control", group = "Diagnostics")
class HoodControlTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val hood = hardwareMap.get(Servo::class.java, RobotConfig.Shooter.HOOD_SERVO)
        var position = RobotConfig.Shooter.HOOD_MIN
        waitForStart()
        val timer = ElapsedTime()
        while (opModeIsActive()) {
            val dt = timer.seconds()
            timer.reset()
            for (gamepad in listOf(gamepad1, gamepad2)) {
                if (gamepad.dpadUpWasPressed()) position += 0.01
                if (gamepad.dpadDownWasPressed()) position -= 0.01
                if (gamepad.dpadRightWasPressed()) position += 0.001
                if (gamepad.dpadLeftWasPressed()) position -= 0.001
                if (gamepad.triangleWasPressed()) position = RobotConfig.Shooter.HOOD_MAX
                if (gamepad.crossWasPressed()) position = RobotConfig.Shooter.HOOD_MIN
                val y = -gamepad.left_stick_y
                if (abs(y) >= DEADBAND) position += y * STICK_PER_S * dt
            }
            position = position.coerceIn(0.0, 1.0)
            hood.position = position
            val inRange = position in RobotConfig.Shooter.HOOD_MIN..RobotConfig.Shooter.HOOD_MAX
            telemetry.addData("hood position", "%.3f", position)
            telemetry.addData(
                "shot range",
                "%.3f–%.3f (%s)",
                RobotConfig.Shooter.HOOD_MIN,
                RobotConfig.Shooter.HOOD_MAX,
                if (inRange) "inside" else "OUTSIDE",
            )
            telemetry.addLine("left stick Y: free; dpad up/down 0.01, right/left 0.001; Triangle: highest, Cross: flat")
            telemetry.update()
        }
    }

    private companion object {
        const val STICK_PER_S = 0.2
        const val DEADBAND = 0.05
    }
}
