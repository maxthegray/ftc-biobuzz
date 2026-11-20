package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import java.util.Locale
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Bench tuning for the turret's camera loop: just the Limelight and the turret
 * servos, no drivetrain or Pinpoint (so no turn feedforward). Works with a
 * printed tag (36h11, ID 30–45, 3.25 in black square) or a real HIVE; tracks
 * whichever alliance's goal is in view. Edit [TurretConfig] in Panels.
 *  - **Cross**: track. **Square**: stop.
 *  - **Triangle**: zero the turret encoder here (line the turret up forward first).
 *  - **Dpad left / right** (held, while stopped): turn CCW / CW by hand.
 * Every term (`Turret/pTerm`, `iTerm`, `dTerm`, `kSTerm`) and `Turret/goalTxDeg`
 * are in the flight log for MaxScope.
 */
@TeleOp(name = "Turret Tuning", group = "Diagnostics")
class TurretTuningTeleOp : OpModeBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem

    override val publishFieldView: Boolean get() = false

    override val requiredDevices: List<Preflight.Requirement>
        get() = listOf(Preflight.Requirement(RobotConfig.Vision.LIMELIGHT, Limelight3A::class.java)) +
            RobotConfig.Turret.SERVOS.map { Preflight.Requirement(it, CRServo::class.java) } +
            listOfNotNull(RobotConfig.Turret.ENCODER).map { Preflight.Requirement(it, DcMotorEx::class.java) }

    override fun configure() {
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        turret.defaultCommand = turret.manual {
            when {
                driver.held(Button.DPAD_LEFT) -> MANUAL_POWER
                driver.held(Button.DPAD_RIGHT) -> -MANUAL_POWER
                else -> 0.0
            }
        }
        driver.button(Button.CROSS).onTrue(
            turret.track(
                goal = { Alliance.entries.firstNotNullOfOrNull { GoalAim.goal(it, limelight.tags) } },
                frameNanos = { limelight.frameNanos },
                robotTurnRate = { 0.0 },
                captureNanos = { limelight.captureNanos },
            ),
        )
        driver.button(Button.SQUARE).onTrue(instant { }.requiring(turret))
        driver.button(Button.TRIANGLE).onTrue(turret.zeroHere())
    }

    override fun onLoop() {
        telemetryBag.section("Turret") {
            put("status", turret.health())
            put("tx", turret.goalTxDeg)
            put("centred", turret.goalCentred)
            put("distance / height (in)", "%.1f / %.1f".format(Locale.US, turret.goalDistanceIn, turret.goalHeightIn))
            put("onTarget", turret.onTarget)
            put("angle / target deg", "%.1f / %.1f".format(Locale.US, turret.angleDeg, turret.targetDeg))
            put("aim", turret.aimMode.name)
            put("power", turret.power)
            put("P / I / D / kS", "%.3f / %.3f / %.3f / %.3f".format(Locale.US, turret.pTerm, turret.iTerm, turret.dTerm, turret.kSTerm))
            put("gains kP / kI / kD / kS", "${TurretConfig.kP} / ${TurretConfig.kI} / ${TurretConfig.kD} / ${TurretConfig.kS}")
            put("angle gains kP / kD", "${TurretConfig.angleKP} / ${TurretConfig.angleKD}")
            put("limelight", limelight.health())
        }
    }

    private companion object {
        const val MANUAL_POWER = 0.25
    }
}
