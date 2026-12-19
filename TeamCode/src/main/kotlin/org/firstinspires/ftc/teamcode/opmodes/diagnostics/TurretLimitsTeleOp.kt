package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.ServoImplEx
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig

/**
 * Finds the turret's travel limits by hand. The turret servos are switched
 * off (no holding), so it turns freely; only the encoder is read. Point the
 * turret straight forward and press **Cross** to zero, then turn it by hand to
 * each hard stop. Telemetry shows the turret angle (CCW positive, the same
 * sign as the turret code) and the lowest / highest reached since zeroing.
 * Compare with [RobotConfig.Turret.TRAVEL_DEG].
 */
@TeleOp(name = "Turret Limits", group = "Diagnostics")
class TurretLimitsTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val servos = RobotConfig.Turret.SERVOS.map { hardwareMap.get(ServoImplEx::class.java, it) }
        val encoder = hardwareMap.get(AnalogInput::class.java, RobotConfig.Turret.ENCODER)
        servos.forEach { it.setPwmDisable() }

        var lastRaw = Double.NaN
        var angle = 0.0
        var low = 0.0
        var high = 0.0

        waitForStart()
        while (opModeIsActive()) {
            servos.forEach { it.setPwmDisable() }
            val volts = encoder.voltage
            val raw = (volts / RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS * 360.0).mod(360.0)
            if (lastRaw.isFinite()) {
                val step = ((raw - lastRaw + 180.0).mod(360.0)) - 180.0
                val sign = if (TurretConfig.encoderReversed) -1.0 else 1.0
                angle += sign * step / RobotConfig.Turret.ENCODER_TURNS_PER_TURRET_TURN
            }
            lastRaw = raw
            if (gamepad1.crossWasPressed()) {
                angle = 0.0
                low = 0.0
                high = 0.0
            }
            low = minOf(low, angle)
            high = maxOf(high, angle)

            telemetry.addLine("Servos off: turn the turret by hand. Cross zeroes (point it forward first).")
            telemetry.addData("turret deg", "%.1f", angle)
            telemetry.addData("lowest / highest deg", "%.1f / %.1f", low, high)
            telemetry.addData("current limits deg", "%.0f / %.0f", RobotConfig.Turret.TRAVEL_DEG.start, RobotConfig.Turret.TRAVEL_DEG.endInclusive)
            telemetry.addData("encoder volts", "%.3f", volts)
            telemetry.update()
        }
    }
}
