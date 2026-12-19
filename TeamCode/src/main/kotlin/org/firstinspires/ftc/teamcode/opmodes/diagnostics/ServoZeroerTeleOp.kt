package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig

/**
 * Puts both turret servos at any position, for meshing them with the turret.
 * Start sends them to 0.5; then, on either gamepad, each press of **dpad up /
 * down** moves them ±0.01 (about 6° of turret) and **dpad right / left** ±0.001.
 * Nothing else runs: no aiming, no encoder. Disengage the servos first: a
 * meshed turret swings. Mesh them at 0.5 with the turret facing the robot's
 * front: that is [org.firstinspires.ftc.teamcode.subsystems.TurretConfig.forwardPosition].
 */
@TeleOp(name = "Servo Zeroer", group = "Diagnostics")
class ServoZeroerTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val servos = RobotConfig.Turret.SERVOS.map { hardwareMap.get(Servo::class.java, it) }
        var position = 0.5
        waitForStart()
        while (opModeIsActive()) {
            for (gamepad in listOf(gamepad1, gamepad2)) {
                if (gamepad.dpadUpWasPressed()) position += 0.01
                if (gamepad.dpadDownWasPressed()) position -= 0.01
                if (gamepad.dpadRightWasPressed()) position += 0.001
                if (gamepad.dpadLeftWasPressed()) position -= 0.001
            }
            position = position.coerceIn(0.0, 1.0)
            servos.forEach { it.position = position }
            telemetry.addData("servo position", "%.3f", position)
            telemetry.addLine("dpad up/down: 0.01, right/left: 0.001")
            telemetry.update()
        }
    }
}
