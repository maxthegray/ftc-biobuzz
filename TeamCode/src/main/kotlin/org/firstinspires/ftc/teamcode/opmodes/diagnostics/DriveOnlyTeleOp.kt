package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.Disabled
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase
import org.firstinspires.ftc.teamcode.subsystems.DriveConfig

/**
 * Drivetrain and odometry only, for checking motor directions, stick signs and
 * the Pinpoint. Starts robot-centric; Circle switches to field-centric.
 */
@Disabled
@TeleOp(name = "Drive Only", group = "Diagnostics")
class DriveOnlyTeleOp : TeleOpBase() {

    override fun configureTeleop() {
        if (drive.fieldCentric) drive.toggleFieldCentric()
    }

    override fun onLoop() {
        val precision = driver.r2 > 0.1
        telemetryBag.section("Drive") {
            put("pose", drive.pose)
            put("poseSource", localizer.poseSource.name)
            put("velocity", drive.velocity)
            put("mode", drive.driveModeName)
            put("fieldCentric", drive.fieldCentric)
            put("inputExponent", DriveConfig.inputExponent)
            put("precision", precision)
        }
    }
}
