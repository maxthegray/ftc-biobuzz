package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.subsystems.TransferConfig

/**
 * Opens and closes the aperture at [TransferConfig]'s positions.
 * Gamepad1: **Circle** opens, **Cross** closes. Starts closed.
 */
@TeleOp(name = "Aperture Test", group = "Diagnostics")
class ApertureTestTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val servo = hardwareMap.get(Servo::class.java, RobotConfig.Transfer.APERTURE_SERVO)
        var open = false

        waitForStart()
        while (opModeIsActive()) {
            if (gamepad1.circleWasPressed()) open = true
            if (gamepad1.crossWasPressed()) open = false
            servo.position = if (open) TransferConfig.apertureOpenPosition else TransferConfig.apertureClosedPosition

            telemetry.addData("aperture", if (open) "OPEN (Cross closes)" else "CLOSED (Circle opens)")
            telemetry.addData("position", "%.3f", servo.position)
            telemetry.update()
        }
    }
}
