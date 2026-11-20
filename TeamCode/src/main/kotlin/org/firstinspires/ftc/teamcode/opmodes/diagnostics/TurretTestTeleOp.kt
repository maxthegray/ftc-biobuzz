package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Turret bring-up and tracking tuning, with normal driving. Tracks the goal of
 * whichever alliance's HIVE is in view.
 *  - **Dpad left / right** (held): turn the turret CCW / CW at a fixed power.
 *    Check the direction first: dpad left must turn it counterclockwise.
 *  - **Cross**: start tracking. **Square**: stop tracking.
 * Tune the gains in Panels ([TurretConfig]). No encoder yet: keep the robot's
 * turning within the turret's travel while it tracks.
 */
@TeleOp(name = "Turret Test", group = "Diagnostics")
class TurretTestTeleOp : TeleOpBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem

    override val startsAtFieldPose: Boolean get() = false

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard +
            Preflight.Requirement(RobotConfig.Vision.LIMELIGHT, Limelight3A::class.java) +
            RobotConfig.Turret.SERVOS.map { Preflight.Requirement(it, CRServo::class.java) } +
            listOfNotNull(RobotConfig.Turret.ENCODER).map { Preflight.Requirement(it, DcMotorEx::class.java) }

    override fun configureTeleop() {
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
                robotTurnRate = { drive.velocity.omega },
            ),
        )
        driver.button(Button.SQUARE).onTrue(instant { }.requiring(turret))
    }

    override fun onLoop() {
        telemetryBag.section("Turret") {
            put("status", turret.health())
            put("power", turret.power)
            put("tx", turret.goalTxDeg)
            put("centred", turret.goalCentred)
            put("onTarget", turret.onTarget)
            put("robot turn", drive.velocity)
            put("limelight", limelight.health())
        }
    }

    private companion object {
        const val MANUAL_POWER = 0.25
    }
}
