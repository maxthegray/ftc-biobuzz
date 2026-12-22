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
 * (aperture) at the top that keeps them out of the turret. One owner, so the
 * motor never feeds into a closed aperture and the aperture never opens without
 * a feed:
 *  - [hold] (the default): aperture closed, motor off.
 *  - [stage]: aperture closed, motor pushing balls up against it.
 *  - [feed]: one mag dump. The aperture opens the first time `ready` is true
 *    (at once with `openNow`) and stays open until the command ends; the motor
 *    runs while `ready`, once it has had [TransferConfig.apertureTravelMs] to
 *    swing clear.
 *  - [reverse]: aperture closed, motor backwards.
 *  - [manual]: a test op-mode's motor power and aperture, set separately.
 * Every command stops the motor when it ends, and the aperture closes if no
 * other command opens it in the next loops: a burst that replaces a running
 * one mustn't twitch it shut while balls are still moving.
 * While [aimed] is false (the turret is far off its aim, say swinging around)
 * no ball can go up: [feed] closes the aperture and stops the motor, and
 * [manual] opens it only to run backwards.
 *
 * Collecting while staging is `parallel(intake.collect(), transfer.stage())`.
 */
class TransferSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val aimed: () -> Boolean = { true },
) : SubsystemBase("Transfer") {

    private var motor: DcMotorEx? = null
    private var aperture: Servo? = null

    var motorPower: Double = 0.0
        private set

    /** Measured motor velocity, encoder ticks/s. */
    var velocityTps: Double = 0.0
        private set

    /** Aperture target; the servo gets it at the next `writeHardware()`. */
    var apertureOpen: Boolean = false
        private set

    val aperturePosition: Double get() = aperture?.position ?: Double.NaN

    /** The running shot, from `Burst`: `normal`, `kingshot`, `forced` (fed at its time limit), or empty. */
    var shot: String = ""
        private set

    /** What keeps [shot] from feeding; empty when nothing does. */
    var waitingOn: String = ""
        private set

    /** What a normal shot would still wait on when [shot] is a kingshot or forced; empty from when one would have fed. */
    var skipping: String = ""
        private set

    /** For the log: what the running [feed] is doing. It lasts until that feed ends. */
    fun report(shot: String, waitingOn: String, skipping: String) {
        this.shot = shot
        this.waitingOn = waitingOn
        this.skipping = skipping
    }

    /** When the servo was written its latest position, null until it is. */
    private var apertureMovedAtNs: Long? = null
    private var closeInWrites = 0

    /** At least [TransferConfig.apertureTravelMs] since writing the servo's open position. */
    val apertureSettled: Boolean
        get() = apertureOpen && apertureTravelled()

    private fun apertureTravelled(): Boolean =
        apertureMovedAtNs?.let { (clock.nanos() - it) / 1e6 >= TransferConfig.apertureTravelMs } ?: false

    init {
        defaultCommand = hold()
    }

    override fun init(hardwareMap: HardwareMap) {
        motor = hardwareMap.get(DcMotorEx::class.java, RobotConfig.Transfer.MOTOR).apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }
        aperture = hardwareMap.get(Servo::class.java, RobotConfig.Transfer.APERTURE_SERVO)
    }

    override fun periodic() {
        velocityTps = motor?.velocity ?: 0.0
    }

    override fun writeHardware() {
        if (closeInWrites > 0 && --closeInWrites == 0) moveAperture(open = false)
        motor?.power = motorPower
        aperture?.position = if (apertureOpen) TransferConfig.apertureOpenPosition else TransferConfig.apertureClosedPosition
        if (apertureMovedAtNs == null) apertureMovedAtNs = clock.nanos()
    }

    fun hold(): Command = transferCommand("Transfer hold") {
        moveAperture(open = false)
        motorPower = 0.0
    }

    /** Pushes balls up against the closed aperture until interrupted. */
    fun stage(): Command = transferCommand("Transfer stage") {
        moveAperture(open = false)
        motorPower = TransferConfig.stagePower
    }

    /**
     * Dumps the mag into the turret until interrupted: opens the aperture the
     * first time [ready] is true (at once with [openNow]) and keeps it open,
     * then runs the motor whenever [ready] and the aperture is clear (pausing
     * while, say, the flywheel recovers between balls). Once [close] is true
     * the aperture shuts, and stays shut while it is. [byHand] is the driver's
     * own feeder power (0 for none), which wins; forwards it only waits while the
     * aperture swings shut, so no ball is fed as it closes.
     */
    fun feed(
        openNow: Boolean = false,
        close: () -> Boolean = { false },
        byHand: () -> Double = { 0.0 },
        ready: () -> Boolean = { true },
    ): Command = transferCommand("Transfer feed") {
        val aimed = aimed()
        val go = ready() && aimed
        if (close() || !aimed) moveAperture(open = false) else if (go || openNow) moveAperture(open = true)
        val hand = byHand()
        motorPower = when {
            hand < 0.0 || (hand > 0.0 && (apertureOpen || apertureTravelled())) -> hand
            go && apertureSettled -> TransferConfig.feedPower
            else -> 0.0
        }
    }

    /** Runs the middle motor backwards with the aperture closed until interrupted. */
    fun reverse(): Command = transferCommand("Transfer reverse") {
        moveAperture(open = false)
        motorPower = TransferConfig.reversePower
    }

    /**
     * Runs the motor at [power] (negative is backwards, 0 off) with the
     * aperture open while [open], until interrupted. For testing: it will feed
     * into a closed aperture if asked.
     */
    fun manual(power: () -> Double, open: () -> Boolean): Command = transferCommand("Transfer manual") {
        val asked = power()
        moveAperture(open = open() && (asked < 0.0 || aimed()))
        motorPower = asked
    }

    private fun transferCommand(name: String, apply: () -> Unit): Command =
        logged(
            name,
            infinite {
                closeInWrites = 0
                apply()
            }.requiring(this).setEnd {
                motorPower = 0.0
                report(shot = "", waitingOn = "", skipping = "")
                closeInWrites = HANDOVER_WRITES
            },
        )

    private fun moveAperture(open: Boolean) {
        if (apertureOpen == open) return
        apertureOpen = open
        apertureMovedAtNs = null
    }

    private fun makeSafe() {
        motorPower = 0.0
        moveAperture(open = false)
    }

    override fun onCommandFault() = makeSafe()

    override fun stop() {
        makeSafe()
        motor?.power = 0.0
    }

    private companion object {
        /** Loops a command that replaces another has to open the aperture before it shuts. */
        const val HANDOVER_WRITES = 3
    }
}

/** Transfer powers and aperture servo settings, live-editable in Panels. Only the aperture positions are measured. */
@Configurable
object TransferConfig {
    @JvmField var stagePower = 0.4
    @JvmField var feedPower = 1.0
    @JvmField var reversePower = -0.6
    /** Aperture servo positions (Axon, positional), measured in Aperture Test 2026-12-11. */
    @JvmField var apertureClosedPosition = 0.25
    @JvmField var apertureOpenPosition = 1.0

    /** How long the aperture takes to swing either way after it is told to. */
    @JvmField var apertureTravelMs = 150.0
}
