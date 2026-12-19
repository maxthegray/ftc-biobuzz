package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.util.ElapsedTime
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig

/**
 * Whether the two turret servos fight: each hub's servo-port current (all its
 * servo ports together; the SDK can't read one servo) with both servos
 * powered, and with each alone. Held still, both together should draw about
 * left alone + right alone; much more means they pull against each other.
 * Gamepad1:
 *  - **Cross**: both powered. **Square**: left only. **Circle**: right only
 *    (the other goes limp).
 *  - **Left stick X**: turn the turret (both servos, same position).
 *  - **Dpad right / left**: move the right servo ±0.001 against the left, to
 *    find where the both-powered current is lowest (how far off their mesh
 *    is); **dpad up** puts it back to 0. Only for measuring: a lasting
 *    offset means re-meshing.
 * Starts at the front ([TurretConfig.forwardPosition]), both powered.
 * Positions stay inside [RobotConfig.Turret.SERVO_POSITIONS]. Let the
 * current settle a second after each change before reading it.
 */
@TeleOp(name = "Turret Servo Current", group = "Diagnostics")
class TurretServoCurrentTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val left = hardwareMap.get(ServoImplEx::class.java, RobotConfig.Turret.SERVOS[0])
        val right = hardwareMap.get(ServoImplEx::class.java, RobotConfig.Turret.SERVOS[1])
        val hubs = hardwareMap.getAll(LynxModule::class.java)
        val safe = RobotConfig.Turret.SERVO_POSITIONS
        var position = TurretConfig.forwardPosition
        var offset = 0.0
        var powered = "both"
        val smoothedAmps = DoubleArray(hubs.size)

        waitForStart()
        val timer = ElapsedTime()
        while (opModeIsActive()) {
            val dt = timer.seconds()
            timer.reset()
            if (gamepad1.crossWasPressed()) powered = "both"
            if (gamepad1.squareWasPressed()) powered = "left"
            if (gamepad1.circleWasPressed()) powered = "right"
            if (gamepad1.dpadRightWasPressed()) offset += 0.001
            if (gamepad1.dpadLeftWasPressed()) offset -= 0.001
            if (gamepad1.dpadUpWasPressed()) offset = 0.0
            val stick = gamepad1.left_stick_x.toDouble().takeIf { abs(it) > DEADBAND } ?: 0.0
            position = (position + stick * STICK_PER_S * dt).coerceIn(safe)

            drive(left, position.coerceIn(safe), powered != "right")
            drive(right, (position + offset).coerceIn(safe), powered != "left")

            hubs.forEachIndexed { i, hub ->
                val amps = servoAmps(hub)
                val share = (dt / SMOOTHING_S).coerceIn(0.0, 1.0)
                if (amps.isFinite()) smoothedAmps[i] = if (smoothedAmps[i] == 0.0) amps else smoothedAmps[i] + share * (amps - smoothedAmps[i])
                telemetry.addData("servo amps, ${if (hub.isParent) "Control Hub" else "Expansion Hub"} ${hub.moduleAddress}", "%.2f", smoothedAmps[i])
            }
            telemetry.addData("powered (Cross both, Square left, Circle right)", powered)
            telemetry.addData("position", "%.3f", position)
            telemetry.addData("right offset (dpad left/right, up resets)", "%+.3f", offset)
            telemetry.addLine("held still: both ≈ left + right is good; much more is fighting")
            telemetry.update()
        }
    }

    private fun drive(servo: ServoImplEx, position: Double, on: Boolean) {
        if (on) {
            servo.setPwmEnable()
            servo.position = position
        } else {
            servo.setPwmDisable()
        }
    }

    /** The hub's servo-port current, amps; NaN if the read fails. */
    private fun servoAmps(hub: LynxModule): Double = try {
        LynxGetADCCommand(hub, LynxGetADCCommand.Channel.SERVO_CURRENT, LynxGetADCCommand.Mode.ENGINEERING)
            .sendReceive().value / 1000.0
    } catch (e: InterruptedException) {
        Thread.currentThread().interrupt()
        Double.NaN
    } catch (e: Exception) {
        Double.NaN
    }

    private companion object {
        const val STICK_PER_S = 0.1
        const val DEADBAND = 0.05
        const val SMOOTHING_S = 0.5
    }
}
