package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.pedropathing.ivy.commands.Commands.instant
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

/** What [TurretSubsystem.track] is doing this loop. */
enum class AimMode {
    /** The operator's stick is turning the turret (no goal in view, or overriding the camera). */
    MANUAL,

    /** The camera sees the goal and tracks it. */
    CAMERA,

    /**
     * No stick, no goal: keep the turret's field direction. With an encoder
     * angle a P on the angle holds it through robot turns; without one only
     * the turn feedforward runs, so it roughly does.
     */
    HOLD,

    /**
     * Swinging a full turn the other way round, by the encoder angle: the
     * camera or hold needed an angle past a [TurretSubsystem] travel limit, or
     * an idle hold near a limit re-centres (see [TurretConfig.recentreDeg]).
     */
    UNWIND,

    /** Not tracking. */
    NONE,
}

/**
 * The turret's continuous-rotation servos ([RobotConfig.Turret.SERVOS]), all
 * at one power; positive turns the turret counterclockwise (seen from above).
 * The Limelight rides on the turret, so a goal's `tx` is the aim error.
 *
 * [angleRad] comes from the REV Through Bore encoder on the motor port
 * [encoderName], zeroed by [TurretZero] so it carries from auto into teleop.
 * With an angle, every command's power stops at the [travel] limits, and
 * [track] goes the long way round ([AimMode.UNWIND]) instead of pushing into
 * one. The travel must span more than a full turn, so every direction has an
 * angle inside it. Without an angle (no encoder yet, or [TurretZero.lost])
 * there are no limits: don't spin the turret further than its cables allow.
 */
class TurretSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val encoderName: String? = RobotConfig.Turret.ENCODER,
    private val encoderReversed: Boolean = RobotConfig.Turret.ENCODER_REVERSED,
    private val travel: ClosedFloatingPointRange<Double>? = RobotConfig.Turret.TRAVEL_DEG?.let {
        Math.toRadians(it.start)..Math.toRadians(it.endInclusive)
    },
) : SubsystemBase("Turret") {

    private var servos: List<CRServo> = emptyList()
    private val tracker = TurretTracker()
    private var onTargetSinceNs: Long? = null

    private var encoder: DcMotorEx? = null
    private var ticks: Int? = null

    private var lastTrackNs: Long? = null
    private var unwindTargetRad: Double? = null
    private var holdTargetRad: Double? = null
    private var holdSinceNs: Long? = null

    /**
     * Turret angle, radians CCW from the robot's front, from [TurretZero].
     * Null without an encoder or while [TurretZero.lost].
     */
    var angleRad: Double? = null
        private set

    /** [angleRad] in degrees for the log; NaN without an angle. */
    val angleDeg: Double get() = angleRad?.let { Math.toDegrees(it) } ?: Double.NaN

    var aimMode: AimMode = AimMode.NONE
        private set

    /** The encoder angle [track] is driving to in [AimMode.UNWIND] or an encoder [AimMode.HOLD], degrees; else NaN. */
    var targetDeg: Double = Double.NaN
        private set

    /** The encoder count jumped or was never zeroed after a jump: the turret needs [zeroHere]. */
    val angleLost: Boolean get() = encoder != null && TurretZero.lost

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
        ticks = null
        angleRad = null
    }

    override fun periodic() {
        val encoder = encoder ?: return
        val count = encoder.currentPosition
        val previous = ticks
        ticks = count
        if (previous != null && abs(count - previous) * RAD_PER_TICK > MAX_JUMP_RAD) TurretZero.lost = true
        if (TurretZero.lost) {
            angleRad = null
            return
        }
        val sign = if (encoderReversed) -1.0 else 1.0
        angleRad = sign * (count - TurretZero.zeroTicks) * RAD_PER_TICK
    }

    override fun writeHardware() {
        servos.forEach { it.power = power }
    }

    /**
     * Aims the turret until interrupted ([aimMode]). The camera wins: while
     * [goal] is in view, [TurretTracker] keeps the camera on it and the stick
     * is ignored unless [override] is held. With no goal (or [override]), a
     * [manual] stick (-1..1, CCW positive) past [TurretConfig.manualDeadband]
     * turns the turret at up to [TurretConfig.manualPower] and cancels any
     * swing; with no goal and no stick it holds.
     * With an encoder angle, a camera or hold angle past a travel limit swings
     * the long way round to the same direction. [frameNanos] identifies the
     * Limelight frame (`LimelightSubsystem.frameNanos`); [robotTurnRate] is the
     * robot's turn rate, rad/s CCW (`drive.velocity.omega`). The turn
     * feedforward runs in every mode, and the encoder targets follow robot
     * turns by integrating it.
     */
    fun track(
        goal: () -> GoalSighting?,
        frameNanos: () -> Long,
        robotTurnRate: () -> Double,
        manual: () -> Double = { 0.0 },
        override: () -> Boolean = { false },
    ): Command =
        logged(
            "Turret track",
            infinite {
                val sighting = goal()?.takeIf { it.txDeg.isFinite() }
                val now = clock.nanos()
                goalTxDeg = sighting?.txDeg ?: Double.NaN
                goalCentred = sighting?.centred ?: false
                goalDistanceIn = sighting?.distanceIn ?: Double.NaN
                goalHeightIn = sighting?.heightIn ?: Double.NaN
                val turnRate = robotTurnRate().takeIf { it.isFinite() } ?: 0.0
                val stick = manual().takeIf { it.isFinite() } ?: 0.0
                val steering = abs(stick) > TurretConfig.manualDeadband && (sighting == null || override())
                planAngles(now, turnRate, sighting, steering)

                aimMode = when {
                    steering -> AimMode.MANUAL
                    unwindTargetRad != null -> AimMode.UNWIND
                    sighting != null -> AimMode.CAMERA
                    else -> AimMode.HOLD
                }
                val angleTarget = if (aimMode == AimMode.UNWIND) unwindTargetRad else holdTargetRad.takeIf { aimMode == AimMode.HOLD }
                targetDeg = angleTarget?.let { Math.toDegrees(it) } ?: Double.NaN
                if (aimMode == AimMode.CAMERA) {
                    power = limited(tracker.update(sighting, frameNanos(), turnRate))
                    pTerm = tracker.pTerm
                    iTerm = tracker.iTerm
                    dTerm = tracker.dTerm
                    turnTerm = tracker.turnTerm
                    kSTerm = tracker.kSTerm
                } else {
                    tracker.reset()
                    pTerm = 0.0
                    iTerm = 0.0
                    dTerm = 0.0
                    kSTerm = 0.0
                    turnTerm = TurretTracker.turnFeedforward(turnRate)
                    val angle = angleRad
                    if (angleTarget != null && angle != null) {
                        val errorDeg = Math.toDegrees(angleTarget - angle)
                        pTerm = TurretConfig.angleKP * errorDeg
                        kSTerm = if (abs(errorDeg) > TurretConfig.onTargetDeg) TurretConfig.kS * sign(errorDeg) else 0.0
                    }
                    val exp = TurretConfig.manualExponent.takeIf { it.isFinite() && it > 0.0 } ?: 1.0
                    val manualPower = if (aimMode == AimMode.MANUAL) stick.coerceIn(-1.0, 1.0).curve(exp) * TurretConfig.manualPower else 0.0
                    val cap = if (aimMode == AimMode.MANUAL) 1.0 else TurretConfig.maxPower
                    power = limited((manualPower + pTerm + kSTerm + turnTerm).coerceIn(-cap, cap))
                }
                val inside = aimMode == AimMode.CAMERA && abs(sighting!!.txDeg) <= TurretConfig.onTargetDeg
                onTargetSinceNs = if (inside) onTargetSinceNs ?: now else null
                onTarget = onTargetSinceNs?.let { (now - it) / 1e6 >= TurretConfig.onTargetMs } ?: false
            }.requiring(this).setEnd { makeSafe() },
        )

    /**
     * Moves the encoder targets with the robot's turn since last loop, ends a
     * finished swing, and starts one when the camera or hold needs an angle
     * past a limit, or when a hold idle for [TurretConfig.recentreAfterMs]
     * within [TurretConfig.recentreDeg] of a limit can gain at least
     * [TurretConfig.recentreGainDeg] of room by going a full turn round.
     */
    private fun planAngles(now: Long, turnRate: Double, sighting: GoalSighting?, steering: Boolean) {
        val dt = lastTrackNs?.let { (now - it) / 1e9 } ?: 0.0
        lastTrackNs = now
        val angle = angleRad
        val limits = travel
        if (angle == null || limits == null || steering) {
            unwindTargetRad = null
            holdTargetRad = null
            holdSinceNs = null
            return
        }
        unwindTargetRad = unwindTargetRad?.minus(turnRate * dt)
        holdTargetRad = holdTargetRad?.minus(turnRate * dt)
        unwindTargetRad?.let { if (abs(it - angle) <= Math.toRadians(TurretConfig.unwindDoneDeg)) unwindTargetRad = null }
        if (unwindTargetRad != null) return

        val wanted = if (sighting != null) {
            holdTargetRad = null
            holdSinceNs = null
            angle - Math.toRadians(sighting.txDeg)
        } else {
            if (holdSinceNs == null) holdSinceNs = now
            holdTargetRad ?: angle.also { holdTargetRad = it }
        }
        val idleMs = holdSinceNs?.let { (now - it) / 1e6 } ?: 0.0
        unwindTargetRad = when {
            wanted < limits.start || wanted > limits.endInclusive -> nearestInside(wanted, angle, limits)
            sighting == null && idleMs >= TurretConfig.recentreAfterMs &&
                room(wanted, limits) < Math.toRadians(TurretConfig.recentreDeg) ->
                mostCentred(wanted, limits).takeIf {
                    room(it, limits) - room(wanted, limits) >= Math.toRadians(TurretConfig.recentreGainDeg)
                }
            else -> null
        }
        if (unwindTargetRad != null) {
            holdTargetRad = null
            holdSinceNs = null
        }
    }

    /** Drives the turret at [power] (CCW positive) until interrupted, for bring-up. */
    fun manual(power: () -> Double): Command =
        logged("Turret manual", infinite { this.power = limited(power().coerceIn(-1.0, 1.0)) }.requiring(this).setEnd { makeSafe() })

    /**
     * Makes where the turret faces now its zero (the robot's front), for every
     * op-mode until the app restarts, and clears [TurretZero.lost]. Line the
     * turret up with its forward mark first. Doesn't interrupt the turret.
     */
    fun zeroHere(): Command = logged(
        "Turret zero",
        instant {
            val count = ticks ?: return@instant
            TurretZero.zeroTicks = count
            TurretZero.lost = false
        },
    )

    /**
     * [requested] with any push past a [travel] limit removed, and eased over
     * the last [TurretConfig.slowZoneDeg] before it. Unchanged without an angle.
     */
    private fun limited(requested: Double): Double {
        val angle = angleRad ?: return requested
        val limits = travel ?: return requested
        val zone = Math.toRadians(TurretConfig.slowZoneDeg).coerceAtLeast(1e-6)
        val room = if (requested > 0) limits.endInclusive - angle else angle - limits.start
        val scale = (room / zone).coerceIn(0.0, 1.0)
        return requested * scale
    }

    private fun makeSafe() {
        power = 0.0
        aimMode = AimMode.NONE
        targetDeg = Double.NaN
        lastTrackNs = null
        unwindTargetRad = null
        holdTargetRad = null
        holdSinceNs = null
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
        angleLost -> "turret angle lost: line it up forward and zero it"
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
        log.put("config/manualPower", TurretConfig.manualPower)
        log.put("config/manualExponent", TurretConfig.manualExponent)
        log.put("config/angleKP", TurretConfig.angleKP)
    }

    override fun onCommandFault() = makeSafe()

    override fun stop() {
        makeSafe()
        servos.forEach { it.power = 0.0 }
    }

    companion object {
        /** Servo names whose positive power turns the turret clockwise. */
        private val REVERSED = emptySet<String>()

        private const val RAD_PER_TICK = 2 * PI / RobotConfig.Turret.ENCODER_TICKS_PER_TURRET_REV

        /** More than the turret can turn in one loop: the count was reset (a hub reset or brownout). */
        private val MAX_JUMP_RAD = Math.toRadians(30.0)

        private fun equivalentsInside(target: Double, limits: ClosedFloatingPointRange<Double>): List<Double> {
            val first = ceil((limits.start - target) / (2 * PI)).toInt()
            val last = floor((limits.endInclusive - target) / (2 * PI)).toInt()
            return (first..last).map { target + it * 2 * PI }
        }

        /** How far [angle] is from the nearer travel limit, rad. */
        private fun room(angle: Double, limits: ClosedFloatingPointRange<Double>) =
            minOf(angle - limits.start, limits.endInclusive - angle)

        /** Of every `target + 2πk` inside [limits], the one nearest [current]; the nearest limit if none fits (travel under a full turn). */
        fun nearestInside(target: Double, current: Double, limits: ClosedFloatingPointRange<Double>): Double =
            equivalentsInside(target, limits).minByOrNull { abs(it - current) } ?: target.coerceIn(limits)

        /** Of every `target + 2πk` inside [limits], the one furthest from both limits. */
        fun mostCentred(target: Double, limits: ClosedFloatingPointRange<Double>): Double =
            equivalentsInside(target, limits).maxByOrNull { room(it, limits) } ?: target.coerceIn(limits)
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

        turnTerm = turnFeedforward(robotTurnRateRadPerS)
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

    companion object {
        /** Power that counter-rotates the turret against a robot turn of [robotTurnRateRadPerS] (CCW positive). */
        fun turnFeedforward(robotTurnRateRadPerS: Double): Double {
            val degPerS = Math.toDegrees(robotTurnRateRadPerS).takeIf { it.isFinite() } ?: return 0.0
            return -degPerS / TurretConfig.maxTurretDegPerS
        }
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

    /** Power cap; low for bring-up. Travel limits only hold once the encoder gives an angle. */
    @JvmField var maxPower = 0.5

    @JvmField var onTargetDeg = 1.5
    @JvmField var onTargetMs = 100.0

    /** Turret power at full operator stick. */
    @JvmField var manualPower = 1.0

    /** Operator stick curve: 1 linear, 2 squared (fine control near centre), 3 cubic. */
    @JvmField var manualExponent = 2.0

    /** Operator stick below this leaves the turret to the camera. */
    @JvmField var manualDeadband = 0.1

    /** Power per degree between the encoder angle and its target, in an unwind swing and an encoder hold. */
    @JvmField var angleKP = 0.02

    /** An unwind swing ends this close to its target, degrees; the camera or hold takes over. */
    @JvmField var unwindDoneDeg = 5.0

    /** An idle hold this close to a travel limit, degrees, may re-centre a full turn round; 0 turns re-centring off. */
    @JvmField var recentreDeg = 45.0

    /** Re-centre only when the swing gains at least this much room from the nearer limit, degrees. */
    @JvmField var recentreGainDeg = 30.0

    /** How long the hold must have had no goal and no stick before it may re-centre, ms. */
    @JvmField var recentreAfterMs = 500.0

    /** Power toward a travel limit fades to zero over this many degrees before it. */
    @JvmField var slowZoneDeg = 20.0
}

/**
 * The turret encoder's zero, kept for as long as the Robot Controller app
 * runs. The hub keeps counting the encoder between op-modes, so auto's
 * turret angle is still right in teleop with no handoff. The zero is count 0,
 * where the turret faced when the hub powered on (power the robot up with
 * the turret facing forward), until [TurretSubsystem.zeroHere] moves it; a
 * deploy or app restart goes back to count 0. [lost] is set when the count
 * jumps (a hub reset or brownout) and stays until the turret is zeroed again.
 */
object TurretZero {
    var zeroTicks = 0
        internal set

    var lost = false
        internal set

    internal fun clear() {
        zeroTicks = 0
        lost = false
    }
}
