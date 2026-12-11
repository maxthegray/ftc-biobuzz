package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.logged

/**
 * The middle motor that lifts balls to the shooter, and the servo tab
 * (blocker) at the top that keeps them out of the turret. One owner, so the
 * motor never feeds into a closed blocker and the blocker never opens without
 * a feed:
 *  - [hold] (the default): blocker closed, motor off.
 *  - [stage]: blocker closed, motor pushing balls up against it.
 *  - [feed]: one mag dump. The blocker opens the first time `ready` is true
 *    and stays open until the command ends; the motor runs while `ready`, once
 *    it has had [TransferConfig.blockerTravelMs] to swing clear.
 *  - [openAndFeed]: Shot Calibration's feed. The blocker opens at once and the motor
 *    runs at a velocity instead of a power.
 *  - [reverse]: blocker closed, motor backwards.
 *  - [manual]: a test op-mode's motor velocity and blocker, set separately.
 * Every command closes the blocker and stops the motor when it ends.
 *
 * Collecting while staging is `parallel(intake.collect(), transfer.stage())`.
 */
class TransferSubsystem(private val clock: Clock = Clock.SYSTEM) : SubsystemBase("Transfer") {

    private var motor: DcMotorEx? = null
    private var blocker: Servo? = null

    var motorPower: Double = 0.0
        private set

    /** Motor velocity target in encoder ticks/s, held by the hub; 0 means the motor runs at [motorPower]. */
    var targetTps: Double = 0.0
        private set

    /** Measured motor velocity, encoder ticks/s. */
    var velocityTps: Double = 0.0
        private set

    private var writtenTps = 0.0

    /** Blocker target; the servo gets it at the next `writeHardware()`. */
    var blockerOpen: Boolean = false
        private set

    val blockerPosition: Double get() = blocker?.position ?: Double.NaN

    private var blockerOpenedAtNs: Long? = null

    /** At least [TransferConfig.blockerTravelMs] since writing the servo's open position. */
    val blockerSettled: Boolean
        get() {
            val openedAtNs = blockerOpenedAtNs ?: return false
            return blockerOpen && (clock.nanos() - openedAtNs) / 1e6 >= TransferConfig.blockerTravelMs
        }

    init {
        defaultCommand = hold()
    }

    override fun init(hardwareMap: HardwareMap) {
        motor = hardwareMap.get(DcMotorEx::class.java, RobotConfig.Transfer.MOTOR).apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }
        blocker = hardwareMap.get(Servo::class.java, RobotConfig.Transfer.BLOCKER_SERVO)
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
        if (targetTps == 0.0) motor?.power = motorPower
        blocker?.position = if (blockerOpen) TransferConfig.blockerOpenPosition else TransferConfig.blockerClosedPosition
        if (blockerOpen && blockerOpenedAtNs == null) {
            blockerOpenedAtNs = clock.nanos()
        }
    }

    fun hold(): Command = transferCommand("Transfer hold") {
        blockerOpen = false
        motorPower = 0.0
    }

    /** Pushes balls up against the closed blocker until interrupted. */
    fun stage(): Command = transferCommand("Transfer stage") {
        blockerOpen = false
        motorPower = TransferConfig.stagePower
    }

    /**
     * Dumps the mag into the turret until interrupted: opens the blocker the
     * first time [ready] is true and keeps it open, then runs the motor
     * whenever [ready] and the blocker is clear (pausing while, say, the
     * flywheel recovers between balls).
     */
    fun feed(ready: () -> Boolean = { true }): Command = transferCommand("Transfer feed") {
        val go = ready()
        if (go) openBlocker()
        motorPower = if (go && blockerSettled) TransferConfig.feedPower else 0.0
    }

    /**
     * Opens the blocker at once and keeps it open until interrupted, running
     * the motor at [tps] encoder ticks/s while [run] and the blocker is clear.
     */
    fun openAndFeed(run: () -> Boolean, tps: () -> Double): Command = transferCommand("Transfer open and feed") {
        openBlocker()
        targetTps = if (run() && blockerSettled) tps().coerceAtLeast(0.0) else 0.0
    }

    /** Runs the middle motor backwards with the blocker closed until interrupted. */
    fun reverse(): Command = transferCommand("Transfer reverse") {
        blockerOpen = false
        motorPower = TransferConfig.reversePower
    }

    /**
     * Runs the motor at [tps] encoder ticks/s (negative is backwards, 0 off)
     * with the blocker open while [open], until interrupted. For testing: it
     * will feed into a closed blocker if asked.
     */
    fun manual(tps: () -> Double, open: () -> Boolean): Command = transferCommand("Transfer manual") {
        if (open()) openBlocker() else blockerOpen = false
        motorPower = 0.0
        targetTps = tps()
    }

    private fun transferCommand(name: String, apply: () -> Unit): Command =
        logged(name, infinite { apply() }.requiring(this).setEnd { makeSafe() })

    private fun openBlocker() {
        if (blockerOpen) return
        blockerOpen = true
        blockerOpenedAtNs = null
    }

    private fun makeSafe() {
        motorPower = 0.0
        targetTps = 0.0
        blockerOpen = false
        blockerOpenedAtNs = null
    }

    override fun onCommandFault() = makeSafe()

    override fun stop() {
        makeSafe()
        motor?.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        motor?.power = 0.0
    }
}

/** Transfer powers and blocker servo settings, live-editable in Panels. Only the blocker positions are measured. */
@Configurable
object TransferConfig {
    @JvmField var stagePower = 0.4
    @JvmField var feedPower = 1.0
    @JvmField var reversePower = -0.6
    /** Blocker servo positions (Axon, positional), measured in Blocker Test 2026-12-04. */
    @JvmField var blockerClosedPosition = 0.25
    @JvmField var blockerOpenPosition = 0.63

    /** How long the blocker takes to swing clear after it is told to open. */
    @JvmField var blockerTravelMs = 150.0
}
