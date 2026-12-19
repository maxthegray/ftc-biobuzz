package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem

/**
 * The turret servos alone; nothing else moves. Gamepad1 **right stick X**
 * turns it, as in Match: [TurretSubsystem.track] with no camera or odometry,
 * so at the end of its reach it swings a whole turn back to the same direction.
 */
@TeleOp(name = "Turret Servo Test", group = "Diagnostics")
class TurretServoTestTeleOp : OpModeBase() {

    private lateinit var turret: TurretSubsystem

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.turret.filter { it.name in RobotConfig.Turret.SERVOS }

    override fun configure() {
        turret = robot.register(TurretSubsystem(robot.clock))
        turret.defaultCommand = turret.track(
            goal = { null },
            captureNanos = { 0L },
            robotHeading = { 0.0 },
            robotVelocity = { null },
            manual = { -driver.rightStickX },
        )
    }

    override fun onLoop() {
        telemetryBag.section("Turret") {
            put("target deg", turret.targetDeg, decimals = 1)
            put("servo position", turret.servoPosition, decimals = 3)
            put("measured deg", turret.measuredDeg, decimals = 1)
        }
    }
}
