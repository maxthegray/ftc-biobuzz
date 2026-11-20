package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.sign
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.AutomaticStateLog
import org.firstinspires.ftc.teamcode.core.logging.StateLog
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.vision.GoalSighting

/**
 * The turret's continuous-rotation servos ([RobotConfig.Turret.SERVOS]), all
 * at one power; positive turns the turret counterclockwise (seen from above).
 * The Limelight rides on the turret, so a goal's `tx` is the aim error.
 *
 * [track] locks onto the goal while the camera sees it ([TurretTracker]) and
 * stops the turret when it doesn't. [angleRad] comes from the shaft encoder
 * on the motor port [encoderName] (null until it is fitted); it is used only
 * for the teleop tag pose fix, so there is still no odometry aim and no
 * travel limits: don't spin the robot further than the turret can travel
 * while it tracks.
 */
class TurretSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val encoderName: String? = RobotConfig.Turret.ENCODER,
    private val encoderReversed: Boolean = RobotConfig.Turret.ENCODER_REVERSED,
) : SubsystemBase("Turret") {

    private var servos: List<CRServo> = emptyList()
    private val tracker = TurretTracker()
    private var onTargetSinceNs: Long? = null

    private var encoder: DcMotorEx? = null
    private var zeroTicks: Int? = null
    private var stillAtRad = 0.0
    private var stillSinceNs = 0L

    /**
     * Turret angle, radians CCW from the robot's front: zero is where the
     * turret faced at INIT, so it must start every match facing forward.
     * Null without an encoder.
     */
    var angleRad: Double? = null
        private set

    /** How long [angleRad] has stayed within 0.5° of where it last moved to, ms; 0 without an encoder. */
    var stillForMs: Double = 0.0
        private set

    var power: Double = 0.0
        private set

    /** The goal's `tx` while tracking sees it, else NaN. */
    var goalTxDeg: Double = Double.NaN
        private set

    /** Horizontal distance from the turret axis to the CELL's middle while tracking a centred goal, else NaN. */
    var goalDistanceIn: Double = Double.NaN
        private set

    /** Height of the CELL's tag row middle above the tiles, from the camera mount, else NaN. */
    var goalHeightIn: Double = Double.NaN
        private set

    /** The goal's tx points at the CELL's middle, not just the average of its visible tags (see `GoalAim`). */
    var goalCentred: Boolean = false
        private set

    /** What each part of [TurretTracker] contributed to [power] this loop (before the [TurretConfig.maxPower] cap). */
    var pTerm: Double = 0.0
        private set
    var iTerm: Double = 0.0
        private set
    var dTerm: Double = 0.0
        private set
    var turnTerm: Double = 0.0
        private set
    var kSTerm: Double = 0.0
        private set

    /** Tracking with `tx` inside [TurretConfig.onTargetDeg] for at least [TurretConfig.onTargetMs]. */
    var onTarget: Boolean = false
        private set

    override fun init(hardwareMap: HardwareMap) {
        servos = RobotConfig.Turret.SERVOS.map { name ->
            hardwareMap.get(CRServo::class.java, name).apply {
                direction = if (name in REVERSED) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            }
        }
        encoder = encoderName?.let { hardwareMap.get(DcMotorEx::class.java, it) }
        zeroTicks = null
        angleRad = null
        stillForMs = 0.0
    }

    override fun periodic() {
        val ticks = encoder?.currentPosition ?: return
        val zero = zeroTicks ?: ticks.also { zeroTicks = it }
        val sign = if (encoderReversed) -1.0 else 1.0
        val angle = sign * (ticks - zero) * 2 * PI / RobotConfig.Turret.ENCODER_TICKS_PER_TURRET_REV
        val now = clock.nanos()
        if (angleRad == null || abs(angle - stillAtRad) >= STILL_RAD) {
            stillAtRad = angle
            stillSinceNs = now
        }
        angleRad = angle
        stillForMs = (now - stillSinceNs) / 1e6
    }

    override fun writeHardware() {
        servos.forEach { it.power = power }
    }

    /**
     * Keeps the camera on [goal] until interrupted. [frameNanos] identifies the
     * Limelight frame (`LimelightSubsystem.frameNanos`); [robotTurnRate] is the
     * robot's turn rate, rad/s CCW (`drive.velocity.omega`).
     */
    fun track(goal: () -> GoalSighting?, frameNanos: () -> Long, robotTurnRate: () -> Double): Command =
        logged(
            "Turret track",
            infinite {
                val sighting = goal()
                val now = clock.nanos()
                goalTxDeg = sighting?.txDeg ?: Double.NaN
                goalCentred = sighting?.centred ?: false
                goalDistanceIn = sighting?.distanceIn ?: Double.NaN
                goalHeightIn = sighting?.heightIn ?: Double.NaN
                power = tracker.update(sighting, frameNanos(), robotTurnRate())
                pTerm = tracker.pTerm
                iTerm = tracker.iTerm
                dTerm = tracker.dTerm
                turnTerm = tracker.turnTerm
                kSTerm = tracker.kSTerm
                val inside = sighting != null && abs(sighting.txDeg) <= TurretConfig.onTargetDeg
                onTargetSinceNs = if (inside) onTargetSinceNs ?: now else null
                onTarget = onTargetSinceNs?.let { (now - it) / 1e6 >= TurretConfig.onTargetMs } ?: false
            }.requiring(this).setEnd { makeSafe() },
        )

    /** Drives the turret at [power] (CCW positive) until interrupted, for bring-up. */
    fun manual(power: () -> Double): Command =
        logged("Turret manual", infinite { this.power = power().coerceIn(-1.0, 1.0) }.requiring(this).setEnd { makeSafe() })

    private fun makeSafe() {
        power = 0.0
        goalTxDeg = Double.NaN
        goalCentred = false
        goalDistanceIn = Double.NaN
        goalHeightIn = Double.NaN
        onTarget = false
        onTargetSinceNs = null
        pTerm = 0.0
        iTerm = 0.0
        dTerm = 0.0
        turnTerm = 0.0
        kSTerm = 0.0
        tracker.reset()
    }

    override fun health(): String = when {
        onTarget -> "on target"
        goalTxDeg.isFinite() -> String.format(Locale.US, "tracking, tx %.1f°", goalTxDeg)
        else -> "no goal"
    }

    /** The automatic channels, plus the [TurretConfig] gains in use, so a log shows what each run was tuned to. */
    override fun logState(log: StateLog) {
        AutomaticStateLog.record(this, log)
        log.put("config/kP", TurretConfig.kP)
        log.put("config/kI", TurretConfig.kI)
        log.put("config/kD", TurretConfig.kD)
        log.put("config/kS", TurretConfig.kS)
        log.put("config/maxTurretDegPerS", TurretConfig.maxTurretDegPerS)
        log.put("config/maxPower", TurretConfig.maxPower)
    }

    override fun onCommandFault() = makeSafe()

    override fun stop() {
        makeSafe()
        servos.forEach { it.power = 0.0 }
    }

    companion object {
        /** Servo names whose positive power turns the turret clockwise. */
        private val REVERSED = emptySet<String>()

        private val STILL_RAD = Math.toRadians(0.5)

        /**
         * The angle to command for [target] (radians, CCW from the robot's
         * front): of every `target + 2πk` inside [min]..[max], the one nearest
         * [current]. Null when none is inside (the driver has to turn the robot).
         */
        fun wrapToTravel(target: Double, current: Double, min: Double, max: Double): Double? {
            val first = ceil((min - target) / (2 * PI)).toInt()
            val last = floor((max - target) / (2 * PI)).toInt()
            return (first..last).map { target + it * 2 * PI }.minByOrNull { abs(it - current) }
        }
    }
}

/**
 * Turret power from the camera alone. `tx` positive means the goal is right
 * of the crosshair, so the turret turns clockwise (negative power):
 *  - turn feedforward: counter-rotate against the robot's turn so the camera
 *    stays on the goal without waiting for `tx` to grow;
 *  - P, I and D on `tx`. I and D are updated once per Limelight frame (a
 *    frame repeated across loops adds nothing). D is only measured while the
 *    same tags are in view, since a tag entering or leaving can shift `tx`
 *    with no real motion. I is capped so it alone never exceeds
 *    [TurretConfig.maxPower];
 *  - [TurretConfig.kS] outside [TurretConfig.onTargetDeg] to get past the
 *    servos' deadband.
 * No goal means zero power and a fresh start on the next sighting.
 */
class TurretTracker {
    private var lastFrameNanos: Long? = null
    private var lastTxDeg = 0.0
    private var lastSource: Pair<Set<Int>, Boolean>? = null
    private var txRateDegPerS = 0.0
    private var txIntegralDegS = 0.0

    var pTerm = 0.0
        private set
    var iTerm = 0.0
        private set
    var dTerm = 0.0
        private set
    var turnTerm = 0.0
        private set
    var kSTerm = 0.0
        private set

    fun update(goal: GoalSighting?, frameNanos: Long, robotTurnRateRadPerS: Double): Double {
        if (goal == null || !goal.txDeg.isFinite()) {
            reset()
            return 0.0
        }
        val txDeg = goal.txDeg
        val source = goal.tagIds.toSet() to goal.centred
        val last = lastFrameNanos
        if (last == null || frameNanos != last) {
            val dt = if (last == null) 0.0 else (frameNanos - last) / 1e9
            txRateDegPerS = if (source == lastSource && dt > 0) (txDeg - lastTxDeg) / dt else 0.0
            if (dt > 0) txIntegralDegS += txDeg * dt
            lastFrameNanos = frameNanos
            lastTxDeg = txDeg
            lastSource = source
        }
        val integralLimit = if (TurretConfig.kI > 0) TurretConfig.maxPower / TurretConfig.kI else 0.0
        txIntegralDegS = txIntegralDegS.coerceIn(-integralLimit, integralLimit)

        val turnRateDegPerS = Math.toDegrees(robotTurnRateRadPerS).takeIf { it.isFinite() } ?: 0.0
        turnTerm = -turnRateDegPerS / TurretConfig.maxTurretDegPerS
        pTerm = -TurretConfig.kP * txDeg
        iTerm = -TurretConfig.kI * txIntegralDegS
        dTerm = -TurretConfig.kD * txRateDegPerS
        kSTerm = if (abs(txDeg) > TurretConfig.onTargetDeg) -TurretConfig.kS * sign(txDeg) else 0.0
        return (turnTerm + pTerm + iTerm + dTerm + kSTerm).coerceIn(-TurretConfig.maxPower, TurretConfig.maxPower)
    }

    fun reset() {
        lastFrameNanos = null
        lastTxDeg = 0.0
        lastSource = null
        txRateDegPerS = 0.0
        txIntegralDegS = 0.0
        pTerm = 0.0
        iTerm = 0.0
        dTerm = 0.0
        turnTerm = 0.0
        kSTerm = 0.0
    }
}

/** Turret tracking gains, live-editable in Panels. Placeholders until the turret is built and tuned. */
@Configurable
object TurretConfig {
    /** Power per degree of `tx`. */
    @JvmField var kP = 0.02

    /** Power per degree·second of accumulated `tx`; removes a steady offset P alone leaves (friction, cable drag). */
    @JvmField var kI = 0.0

    /** Power per degree/second of `tx` change; damps overshoot. */
    @JvmField var kD = 0.0

    /** Smallest power that moves the turret, added outside [onTargetDeg]. */
    @JvmField var kS = 0.03

    /** Turret speed at full power, degrees/second: the robot-turn feedforward is `turn rate / this`. */
    @JvmField var maxTurretDegPerS = 300.0

    /** Power cap; low for bring-up, since nothing stops the turret at its travel limits yet. */
    @JvmField var maxPower = 0.5

    @JvmField var onTargetDeg = 1.5
    @JvmField var onTargetMs = 100.0
}
