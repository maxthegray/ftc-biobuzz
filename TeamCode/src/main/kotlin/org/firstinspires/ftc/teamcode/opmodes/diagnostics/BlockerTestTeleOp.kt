package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.Disabled
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.subsystems.TransferConfig

/**
 * Finds the blocker (aperture) servo's closed and open positions. Gamepad1:
 *  - **Left stick Y**: move it. **Dpad up / down**: nudge by 0.005.
 *  - **Cross**: save this as closed. **Circle**: save this as open.
 *  - **Dpad left / right**: go to the saved closed / open.
 *  - **Triangle**: flip between the saved closed and open.
 * Its gear turns counterclockwise to close and clockwise to open. Copy the
 * two saved numbers into [TransferConfig].
 */
@Disabled
@TeleOp(name = "Blocker Test", group = "Diagnostics")
class BlockerTestTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val servo = hardwareMap.get(Servo::class.java, RobotConfig.Transfer.BLOCKER_SERVO)
        var closed = TransferConfig.blockerClosedPosition
        var open = TransferConfig.blockerOpenPosition
        var position = closed

        waitForStart()
        while (opModeIsActive()) {
            position -= gamepad1.left_stick_y * 0.005
            if (gamepad1.dpadUpWasPressed()) position += 0.005
            if (gamepad1.dpadDownWasPressed()) position -= 0.005
            if (gamepad1.crossWasPressed()) closed = position
            if (gamepad1.circleWasPressed()) open = position
            if (gamepad1.dpadLeftWasPressed()) position = closed
            if (gamepad1.dpadRightWasPressed()) position = open
            if (gamepad1.triangleWasPressed()) position = if (position == closed) open else closed
            position = position.coerceIn(0.0, 1.0)
            servo.position = position

            telemetry.addData("position", "%.3f", position)
            telemetry.addData("closed (Cross saves, Dpad left goes)", "%.3f", closed)
            telemetry.addData("open (Circle saves, Dpad right goes)", "%.3f", open)
            telemetry.addLine("Gear: counterclockwise closes, clockwise opens")
            telemetry.update()
        }
    }
}
