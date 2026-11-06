package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.subsystems.DriveConfig

/**
 *  Just driving teleop, copy and paste where needed
 */
@TeleOp(name = "Drive Only RED", group = "Match")
open class DriveOnlyTeleOp : TeleOpBase() {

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

@TeleOp(name = "Drive Only BLUE", group = "Match")
class DriveOnlyTeleOpBlue : DriveOnlyTeleOp() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}
