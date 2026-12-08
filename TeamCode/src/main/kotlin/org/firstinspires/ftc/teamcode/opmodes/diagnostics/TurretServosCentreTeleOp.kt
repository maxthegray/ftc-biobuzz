package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig

/**
 * Start sends both turret servos to position 0.5 and holds them there, for
 * meshing them with the turret facing front. Nothing else runs: no aiming, no
 * encoder, no gamepad. Disengage the servos first: a meshed turret swings.
 */
@TeleOp(name = "Turret Servos to 0.5", group = "Diagnostics")
class TurretServosCentreTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val servos = RobotConfig.Turret.SERVOS.map { hardwareMap.get(Servo::class.java, it) }
        waitForStart()
        if (isStopRequested) return
        servos.forEach { it.position = 0.5 }
        telemetry.addLine("Both turret servos held at 0.5")
        telemetry.update()
        while (opModeIsActive()) idle()
    }
}
