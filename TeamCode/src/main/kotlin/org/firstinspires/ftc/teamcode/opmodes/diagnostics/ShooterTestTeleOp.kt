package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem

/**
 * The flywheel and hood alone; nothing else moves. Gamepad1:
 *  - **Triangle**: flywheel on / off.
 *  - **Dpad up / down**: target RPM ±100.
 *  - **Dpad right / left**: hood ±0.02.
 * Starts at [ShooterConfig.defaultRpm] and [ShooterConfig.defaultHood].
 */
@TeleOp(name = "Shooter Test", group = "Diagnostics")
class ShooterTestTeleOp : OpModeBase() {

    private lateinit var shooter: ShooterSubsystem
    private var rpm = ShooterConfig.defaultRpm
    private var hood = ShooterConfig.defaultHood

    override val requiredDevices: List<Preflight.Requirement>
        get() = listOf(
            Preflight.Requirement(RobotConfig.Shooter.MOTOR, DcMotorEx::class.java),
            Preflight.Requirement(RobotConfig.Shooter.HOOD_SERVO, Servo::class.java),
        )

    override fun configure() {
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        val flywheel = shooter.spin { Shot(rpm, hood) }
        driver.button(Button.TRIANGLE).onTrue(
            instant { if (Scheduler.isScheduled(flywheel)) Scheduler.cancel(flywheel) else Scheduler.schedule(flywheel) },
        )
        driver.button(Button.DPAD_UP).onTrue(instant { rpm += 100.0 })
        driver.button(Button.DPAD_DOWN).onTrue(instant { rpm = (rpm - 100.0).coerceAtLeast(0.0) })
        driver.button(Button.DPAD_RIGHT).onTrue(instant { hood = (hood + 0.02).coerceAtMost(RobotConfig.Shooter.HOOD_MAX) })
        driver.button(Button.DPAD_LEFT).onTrue(instant { hood = (hood - 0.02).coerceAtLeast(RobotConfig.Shooter.HOOD_MIN) })
    }

    override fun onLoop() {
        telemetryBag.section("Shooter") {
            put("set rpm (Dpad up / down)", rpm, decimals = 0)
            put("set hood (Dpad right / left)", hood, decimals = 2)
            put("target rpm", shooter.targetRpm, decimals = 0)
            put("actual rpm", shooter.rpm, decimals = 0)
            put("power", shooter.power, decimals = 2)
            put("at speed", shooter.atSpeed)
        }
    }
}
