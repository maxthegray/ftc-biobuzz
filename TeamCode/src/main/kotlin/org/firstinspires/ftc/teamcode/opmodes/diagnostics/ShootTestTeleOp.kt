package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem

/**
 * Shooter, feeder, intake and blocker by hand; the robot cannot drive. Gamepad1:
 *  - **Triangle**: flywheel on / off at [ShooterConfig.defaultRpm] and [ShooterConfig.defaultHood].
 *  - **R1 / L1** (held): intake forward / backward.
 *  - **R2 / L2** (held): feeder forward / backward.
 *  - **Cross**: blocker open / closed.
 * Speeds are in [ShootTestConfig].
 */
@TeleOp(name = "Shoot Test", group = "Diagnostics")
class ShootTestTeleOp : OpModeBase() {

    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem
    private var blockerOpen = false

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.mechanisms - Preflight.turret.toSet()

    override fun configure() {
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        transfer = robot.register(TransferSubsystem(robot.clock))
        intake = robot.register(IntakeSubsystem())

        val flywheel = shooter.spin { Shot(ShooterConfig.defaultRpm, ShooterConfig.defaultHood) }
        driver.button(Button.TRIANGLE).onTrue(
            instant { if (Scheduler.isScheduled(flywheel)) Scheduler.cancel(flywheel) else Scheduler.schedule(flywheel) },
        )
        driver.button(Button.CROSS).onTrue(instant { blockerOpen = !blockerOpen })

        intake.defaultCommand = intake.spinAt {
            direction(driver.held(Button.R1), driver.held(Button.L1)) * ShootTestConfig.intakeRpm * RobotConfig.Intake.TICKS_PER_REV / 60.0
        }
        transfer.defaultCommand = transfer.manual(
            tps = { direction(driver.r2 > 0.5, driver.l2 > 0.5) * ShootTestConfig.feederRpm * RobotConfig.Transfer.TICKS_PER_REV / 60.0 },
            open = { blockerOpen },
        )
    }

    override fun onLoop() {
        telemetryBag.section("Shooter") {
            put("target rpm", shooter.targetRpm, decimals = 0)
            put("actual rpm", shooter.rpm, decimals = 0)
            put("at speed", shooter.atSpeed)
        }
        telemetryBag.section("Feeder") {
            put("actual rpm", transfer.velocityTps * 60.0 / RobotConfig.Transfer.TICKS_PER_REV, decimals = 0)
            put("blocker", if (transfer.blockerOpen) "open" else "closed")
        }
        telemetryBag.section("Intake") {
            put("actual rpm", intake.velocityTps * 60.0 / RobotConfig.Intake.TICKS_PER_REV, decimals = 0)
        }
    }

    private fun direction(forward: Boolean, backward: Boolean): Double = when {
        forward == backward -> 0.0
        forward -> 1.0
        else -> -1.0
    }
}

/** Shoot Test speeds, live-editable in Panels. */
@Configurable
object ShootTestConfig {
    @JvmField var intakeRpm = 1000.0
    @JvmField var feederRpm = 1500.0
}
