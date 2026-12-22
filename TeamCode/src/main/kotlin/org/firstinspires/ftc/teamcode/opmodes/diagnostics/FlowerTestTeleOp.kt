package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase
import org.firstinspires.ftc.teamcode.subsystems.FlowerConfig
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import java.util.Locale

/**
 * Finds the FLOWER servos' collecting and up positions, with drive, intake
 * and feeder to try them on the field. Gamepad1, robot-centric to start:
 *  - **Sticks**: drive. **Circle**: field-centric. **Triangle**: reset heading.
 *  - **Dpad left / right**: both servos to collecting / up.
 *  - **Square**: pick the left or right servo.
 *  - **Dpad up / down**: nudge the picked servo's position for the current
 *    state by 0.1 (**L3** held: 0.002).
 *  - **R1 / L1** (held): intake forward / backward.
 *  - **R2 / L2** (held): feeder forward / backward, aperture closed.
 * Nudges edit [FlowerConfig] live; copy the four numbers into it.
 */
@TeleOp(name = "Flower Test", group = "Diagnostics")
class FlowerTestTeleOp : TeleOpBase() {

    private lateinit var flower: FlowerSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var transfer: TransferSubsystem
    private var leftPicked = true

    override val precisionOnR2: Boolean get() = false

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard + Preflight.flower +
            listOf(RobotConfig.Intake.MOTOR, RobotConfig.Transfer.MOTOR).map { Preflight.Requirement(it, DcMotorEx::class.java) } +
            Preflight.Requirement(RobotConfig.Transfer.APERTURE_SERVO, Servo::class.java)

    override fun configureTeleop() {
        if (drive.fieldCentric) drive.toggleFieldCentric()
        flower = robot.register(FlowerSubsystem())
        intake = robot.register(IntakeSubsystem())
        transfer = robot.register(TransferSubsystem(robot.clock))

        driver.button(Button.DPAD_LEFT).onTrue(flower.collect())
        driver.button(Button.DPAD_RIGHT).onTrue(flower.up())
        driver.button(Button.SQUARE).onTrue(instant { leftPicked = !leftPicked })
        driver.button(Button.DPAD_UP).onTrue(instant { nudge(+1.0) })
        driver.button(Button.DPAD_DOWN).onTrue(instant { nudge(-1.0) })

        intake.defaultCommand = intake.manual { direction(driver.held(Button.R1), driver.held(Button.L1)) }
        transfer.defaultCommand = transfer.manual(power = { direction(driver.r2 > 0.5, driver.l2 > 0.5) }, open = { false })
    }

    private fun nudge(sign: Double) {
        val step = sign * if (driver.held(Button.L3)) 0.002 else 0.1
        when {
            leftPicked && flower.collecting -> FlowerConfig.leftCollectingPosition = (FlowerConfig.leftCollectingPosition + step).coerceIn(0.0, 1.0)
            leftPicked -> FlowerConfig.leftUpPosition = (FlowerConfig.leftUpPosition + step).coerceIn(0.0, 1.0)
            flower.collecting -> FlowerConfig.rightCollectingPosition = (FlowerConfig.rightCollectingPosition + step).coerceIn(0.0, 1.0)
            else -> FlowerConfig.rightUpPosition = (FlowerConfig.rightUpPosition + step).coerceIn(0.0, 1.0)
        }
    }

    override fun onLoop() {
        telemetryBag.section("Flower") {
            put("state (Dpad left / right)", if (flower.collecting) "collecting" else "up")
            put("nudging (Square)", if (leftPicked) "left" else "right")
            put("left collecting / up", String.format(Locale.US, "%.3f / %.3f", FlowerConfig.leftCollectingPosition, FlowerConfig.leftUpPosition))
            put("right collecting / up", String.format(Locale.US, "%.3f / %.3f", FlowerConfig.rightCollectingPosition, FlowerConfig.rightUpPosition))
        }
        telemetryBag.section("Intake / feeder") {
            put("intake rpm", intake.velocityTps * 60.0 / RobotConfig.Intake.TICKS_PER_REV, decimals = 0)
            put("feeder rpm", transfer.velocityTps * 60.0 / RobotConfig.Transfer.TICKS_PER_REV, decimals = 0)
        }
    }

    private fun direction(forward: Boolean, backward: Boolean): Double = when {
        forward == backward -> 0.0
        forward -> 1.0
        else -> -1.0
    }
}
