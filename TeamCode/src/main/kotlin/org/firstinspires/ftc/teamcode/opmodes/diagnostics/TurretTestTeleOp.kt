package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.AnalogInput
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * Turret calibration and camera tracking, with normal driving on gamepad1.
 * Tracks BLUE's goal only (a real HIVE or a printed tag: 36h11, ID 38–45). Operator (gamepad2):
 *  - **Cross**: track with the camera. **Square**: stop, back to the angle below.
 *  - **Right stick X**: turn the turret, as in Match (while tracking, only
 *    with no goal in view or **R3** held).
 *  - **Dpad left / right** (held): turn CCW / CW. **Dpad up**: face forward (0°).
 *    **Dpad down**: face 90° left.
 *  - **Touchpad**: make where the turret points now 0° (turn it to face the
 *    robot's front first, not while tracking): sets
 *    [TurretConfig.forwardPosition] and [TurretConfig.encoderForwardDeg].
 *    **L1 / R1**: nudge [TurretConfig.forwardPosition] finer.
 *  - **Triangle / Circle**: nudge [TurretConfig.secondServoTrim] to where the Control
 *    Hub's current is lowest while the turret holds still: then the two servos
 *    agree instead of fighting.
 * Then check 90° and fix [TurretConfig.degPerPosition] (negative if dpad left
 * turns it clockwise); at 90° `measured deg` must read about +90, else flip
 * [TurretConfig.encoderReversed]. Copy the values into [TurretConfig].
 */
@TeleOp(name = "Turret Test", group = "Diagnostics")
class TurretTestTeleOp : TeleOpBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private var aimDeg = 0.0

    override val startsAtFieldPose: Boolean get() = false

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard +
            Preflight.Requirement(RobotConfig.Vision.LIMELIGHT, Limelight3A::class.java) +
            RobotConfig.Turret.SERVOS.map { Preflight.Requirement(it, Servo::class.java) } +
            Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    override fun configureTeleop() {
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        val goalLock = GoalLock(Alliance.BLUE, robot.clock)
        turret.defaultCommand = turret.aim { aimDeg }
        operator.button(Button.CROSS).onTrue(
            turret.track(
                goal = { yaw -> goalLock.goal(limelight.tags, yaw) },
                captureNanos = { limelight.captureNanos },
                robotHeading = { drive.pose.heading() },
                manual = { -operator.rightStickX },
                override = { operator.held(Button.R3) },
            ),
        )
        operator.button(Button.SQUARE).onTrue(instant { aimDeg = turret.targetDeg }.requiring(turret))
        operator.button(Button.DPAD_UP).onTrue(instant { aimDeg = 0.0 })
        operator.button(Button.DPAD_DOWN).onTrue(instant { aimDeg = 90.0 })
        operator.button(Button.TOUCHPAD).onTrue(
            instant {
                TurretConfig.forwardPosition += (turret.targetDeg + turret.trimDeg) / TurretConfig.degPerPosition
                TurretConfig.encoderForwardDeg = turret.encoderRawDeg
                turret.clearTrim()
                aimDeg = 0.0
            }.requiring(turret),
        )
        operator.button(Button.L1).onTrue(instant { TurretConfig.forwardPosition -= POSITION_STEP })
        operator.button(Button.R1).onTrue(instant { TurretConfig.forwardPosition += POSITION_STEP })
        operator.button(Button.TRIANGLE).onTrue(instant { TurretConfig.secondServoTrim -= TRIM_STEP })
        operator.button(Button.CIRCLE).onTrue(instant { TurretConfig.secondServoTrim += TRIM_STEP })
    }

    override fun onLoop() {
        val dt = robot.lastLoopNanos / 1e9
        if (operator.held(Button.DPAD_LEFT)) aimDeg += TURN_DEG_PER_S * dt
        if (operator.held(Button.DPAD_RIGHT)) aimDeg -= TURN_DEG_PER_S * dt
        if (abs(operator.rightStickX) > TurretConfig.manualDeadband) {
            aimDeg -= operator.rightStickX * TurretConfig.manualDegPerS * dt
        }
        aimDeg = aimDeg.coerceIn(RobotConfig.Turret.TRAVEL_DEG)

        telemetryBag.section("Turret") {
            put("status", turret.health())
            put("aim", turret.aimMode.name)
            put("target deg", turret.targetDeg, decimals = 1)
            put("angle deg", turret.angleDeg, decimals = 1)
            put("measured deg", turret.measuredDeg, decimals = 2)
            put("trim deg", turret.trimDeg, decimals = 2)
            put("encoder raw deg (Touchpad)", turret.encoderRawDeg, decimals = 1)
            put("encoderReversed", TurretConfig.encoderReversed)
            put("goal deg", turret.goalAngleDeg, decimals = 1)
            put("error deg", turret.aimErrorDeg, decimals = 2)
            put("tx", turret.goalTxDeg, decimals = 2)
            put("onTarget", turret.onTarget)
            put("frame age ms", limelight.frameAgeMs, decimals = 0)
            put("servo position", turret.servoPosition, decimals = 4)
            put("forwardPosition (Touchpad, L1/R1)", TurretConfig.forwardPosition, decimals = 4)
            put("secondServoTrim (Triangle/Circle)", TurretConfig.secondServoTrim, decimals = 4)
            put("degPerPosition", TurretConfig.degPerPosition, decimals = 1)
            robot.hubPower.readings.forEach { put("${it.label} amps", it.amps, decimals = 2) }
        }
    }

    private companion object {
        const val TURN_DEG_PER_S = 60.0
        const val POSITION_STEP = 0.002
        const val TRIM_STEP = 0.001
    }
}
