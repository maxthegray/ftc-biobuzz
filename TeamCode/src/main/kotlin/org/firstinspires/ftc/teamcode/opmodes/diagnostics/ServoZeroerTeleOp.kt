package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.ElapsedTime
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.RobotConfig

/**
 * Puts the turret servos at any position, for meshing them with the turret.
 * Start sends both to 0.5. On either gamepad, **left stick X** moves the left
 * servo and **right stick X** the right one (up to [STICK_PER_S] of position a
 * second, to see how far they turn); each press of **dpad up / down** moves
 * both ±0.01 (about 7° of turret) and **dpad right / left** ±0.001.
 * Positions stay inside [RobotConfig.Turret.SERVO_POSITIONS], at the
 * turret's pulse range [RobotConfig.Turret.SERVO_PWM]. Nothing else runs: no aiming, no encoder. Disengage the servos first: a
 * meshed turret swings, and meshed servos at different positions fight. Mesh
 * them both at 0.5 with the turret facing the robot's front: that is
 * [org.firstinspires.ftc.teamcode.subsystems.TurretConfig.forwardPosition].
 */
@TeleOp(name = "Servo Zeroer", group = "Diagnostics")
class ServoZeroerTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val left = hardwareMap.get(Servo::class.java, RobotConfig.Turret.SERVOS[0])
        val right = hardwareMap.get(Servo::class.java, RobotConfig.Turret.SERVOS[1])
        var leftPosition = 0.5
        var rightPosition = 0.5
        waitForStart()
        for (servo in listOf(left, right)) (servo as? PwmControl)?.pwmRange = RobotConfig.Turret.SERVO_PWM
        val timer = ElapsedTime()
        while (opModeIsActive()) {
            val dt = timer.seconds()
            timer.reset()
            for (gamepad in listOf(gamepad1, gamepad2)) {
                var both = 0.0
                if (gamepad.dpadUpWasPressed()) both += 0.01
                if (gamepad.dpadDownWasPressed()) both -= 0.01
                if (gamepad.dpadRightWasPressed()) both += 0.001
                if (gamepad.dpadLeftWasPressed()) both -= 0.001
                leftPosition += both + stick(gamepad.left_stick_x) * STICK_PER_S * dt
                rightPosition += both + stick(gamepad.right_stick_x) * STICK_PER_S * dt
            }
            leftPosition = leftPosition.coerceIn(RobotConfig.Turret.SERVO_POSITIONS)
            rightPosition = rightPosition.coerceIn(RobotConfig.Turret.SERVO_POSITIONS)
            left.position = leftPosition
            right.position = rightPosition
            telemetry.addData("left servo position", "%.3f", leftPosition)
            telemetry.addData("right servo position", "%.3f", rightPosition)
            telemetry.addLine("left / right stick X: that servo; dpad up/down: both 0.01, right/left: both 0.001")
            telemetry.update()
        }
    }

    private fun stick(x: Float): Double = if (abs(x) < DEADBAND) 0.0 else x.toDouble()

    private companion object {
        const val STICK_PER_S = 0.2
        const val DEADBAND = 0.05
    }
}
