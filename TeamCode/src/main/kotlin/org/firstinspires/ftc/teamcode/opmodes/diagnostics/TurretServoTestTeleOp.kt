package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem

/**
 * The turret servos alone; nothing else moves. Gamepad1:
 *  - **Dpad left / right**: turn 10° CCW / CW. **L1 / R1**: 1°.
 *  - **Dpad up**: face forward (0°). **Dpad down**: 90° left.
 * Aims stay inside [TurretSubsystem.reachDeg].
 */
@TeleOp(name = "Turret Servo Test", group = "Diagnostics")
class TurretServoTestTeleOp : OpModeBase() {

    private lateinit var turret: TurretSubsystem
    private var aimDeg = 0.0

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.turret.filter { it.name in RobotConfig.Turret.SERVOS }

    override fun configure() {
        turret = robot.register(TurretSubsystem(robot.clock))
        turret.defaultCommand = turret.aim { aimDeg }
        driver.button(Button.DPAD_LEFT).onTrue(instant { turn(10.0) })
        driver.button(Button.DPAD_RIGHT).onTrue(instant { turn(-10.0) })
        driver.button(Button.L1).onTrue(instant { turn(1.0) })
        driver.button(Button.R1).onTrue(instant { turn(-1.0) })
        driver.button(Button.DPAD_UP).onTrue(instant { aimDeg = 0.0 })
        driver.button(Button.DPAD_DOWN).onTrue(instant { aimDeg = 90.0 })
    }

    private fun turn(deg: Double) {
        val reach = turret.reachDeg()
        aimDeg = (aimDeg + deg).coerceIn(reach.start, reach.endInclusive)
    }

    override fun onLoop() {
        telemetryBag.section("Turret") {
            put("aim deg (dpad / L1 R1)", aimDeg, decimals = 1)
            put("target deg", turret.targetDeg, decimals = 1)
            put("servo position", turret.servoPosition, decimals = 3)
            put("measured deg", turret.measuredDeg, decimals = 1)
        }
    }
}
