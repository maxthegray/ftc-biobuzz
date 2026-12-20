package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.logged

/**
 * The FLOWER mechanism: two positional servos, both [up] or both
 * [collecting]. It starts up. Each servo has its own two positions in
 * [FlowerConfig], read every write, so a Panels edit moves it at once.
 */
class FlowerSubsystem : SubsystemBase("Flower") {

    private var left: Servo? = null
    private var right: Servo? = null

    var collecting = false
        private set

    override fun init(hardwareMap: HardwareMap) {
        left = hardwareMap.get(Servo::class.java, RobotConfig.Flower.LEFT_SERVO)
        right = hardwareMap.get(Servo::class.java, RobotConfig.Flower.RIGHT_SERVO)
    }

    override fun writeHardware() {
        left?.position = if (collecting) FlowerConfig.leftCollectingPosition else FlowerConfig.leftUpPosition
        right?.position = if (collecting) FlowerConfig.rightCollectingPosition else FlowerConfig.rightUpPosition
    }

    fun collect(): Command = logged("Flower collect", instant { collecting = true }.requiring(this))

    fun up(): Command = logged("Flower up", instant { collecting = false }.requiring(this))

    fun toggle(): Command = logged("Flower toggle", instant { collecting = !collecting }.requiring(this))
}

/** FLOWER servo positions, live-editable in Panels, measured in Flower Test. The servos face opposite ways. */
@Configurable
object FlowerConfig {
    @JvmField var leftUpPosition = 0.0
    @JvmField var leftCollectingPosition = 0.95
    @JvmField var rightUpPosition = 1.0
    @JvmField var rightCollectingPosition = 0.05
}
