package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.logged

/**
 * The intake motor ([RobotConfig.Intake.MOTOR]); positive power collects. Collecting while the transfer stages balls is
 * `parallel(intake.collect(), transfer.stage())`, which requires both.
 */
class IntakeSubsystem : SubsystemBase("Intake") {

    private var motor: DcMotorEx? = null

    var power: Double = 0.0
        private set

    /** Motor velocity target in encoder ticks/s, held by the hub; 0 means the motor runs at [power]. */
    var targetTps: Double = 0.0
        private set

    /** Measured motor velocity, encoder ticks/s. */
    var velocityTps: Double = 0.0
        private set

    private var writtenTps = 0.0

    override fun init(hardwareMap: HardwareMap) {
        motor = hardwareMap.get(DcMotorEx::class.java, RobotConfig.Intake.MOTOR).apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }
    }

    override fun periodic() {
        velocityTps = motor?.velocity ?: 0.0
    }

    override fun writeHardware() {
        if (targetTps != writtenTps) {
            // setVelocity switches the motor to RUN_USING_ENCODER; power needs it switched back.
            if (targetTps != 0.0) motor?.velocity = targetTps else motor?.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            writtenTps = targetTps
        }
        if (targetTps == 0.0) motor?.power = power
    }

    /** Runs the intake until interrupted. */
    fun collect(): Command = spin("Intake collect") { IntakeConfig.collectPower }

    /** Runs the intake backwards until interrupted, to spit a ball out or clear a jam. */
    fun eject(): Command = spin("Intake eject") { IntakeConfig.ejectPower }

    /** Holds [tps] encoder ticks/s (negative ejects) until interrupted. */
    fun spinAt(tps: () -> Double): Command =
        logged("Intake spin at", infinite { power = 0.0; targetTps = tps() }.requiring(this).setEnd { makeSafe() })

    private fun spin(name: String, target: () -> Double): Command =
        logged(name, infinite { targetTps = 0.0; power = target() }.requiring(this).setEnd { makeSafe() })

    private fun makeSafe() {
        power = 0.0
        targetTps = 0.0
    }

    override fun onCommandFault() = makeSafe()

    override fun stop() {
        makeSafe()
        motor?.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        motor?.power = 0.0
    }
}

/** Intake powers, live-editable in Panels. Not tuned yet. */
@Configurable
object IntakeConfig {
    @JvmField var collectPower = 1.0
    @JvmField var ejectPower = -0.6
}
