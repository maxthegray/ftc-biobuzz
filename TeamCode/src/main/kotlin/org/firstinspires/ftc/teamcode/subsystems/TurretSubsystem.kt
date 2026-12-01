package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.exp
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

    /** The camera sees the goal and the turret points at it. */
    CAMERA,

    /** No stick, no goal: the turret keeps its field direction while the robot turns. */
    HOLD,

    /** Not tracking. */
    NONE,
}

/**
 * The turret: positional servos ([RobotConfig.Turret.SERVOS]) geared to the
 * turret, all commanded to one angle. The servos hold the angle themselves;
 * this subsystem only decides it. Angles are degrees counterclockwise (seen
 * from above) from the robot's front, inside [RobotConfig.Turret.TRAVEL_DEG].
 *
 * The code can't read where the turret really is, so [angleDeg] models it:
 * the servos start moving [TurretConfig.servoLagMs] after a new command, then
 * turn at [TurretConfig.maxTurretDegPerS]. Every camera frame is compared
 * with where the model says the turret pointed when the image was taken.
 */
class TurretSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val travel: ClosedFloatingPointRange<Double> = RobotConfig.Turret.TRAVEL_DEG,
) : SubsystemBase("Turret") {

    private var servos: List<Servo> = emptyList()
    private val history = AimHistory()

    private var lastLoopNs: Long? = null
    private var headingDeg = 0.0
    private var lastRawHeadingRad = Double.NaN
    private var frameCaptureNs = 0L
    private var frameGoalDeg = Double.NaN
    private var frameHeadingDeg = 0.0
    private var lastFieldGoalDeg = Double.NaN
    private var onTargetSinceNs: Long? = null

    /** The angle the servos are told to hold, degrees CCW from the robot's front. */
    var targetDeg: Double = 0.0
        private set

    /** Where the turret is now, by the servo model: [targetDeg] from [TurretConfig.servoLagMs] ago, reached at [TurretConfig.maxTurretDegPerS]. */
    var angleDeg: Double = 0.0
        private set

    /** The first servo's commanded position (0..1), for calibration. */
    var servoPosition: Double = Double.NaN
        private set

    var aimMode: AimMode = AimMode.NONE
        private set

    /** The goal's `tx` while tracking sees it, else NaN. */
    var goalTxDeg: Double = Double.NaN
        private set

    /**
     * Where the goal is now, degrees CCW from the robot's front: the camera's
     * last frame, corrected for how far the turret and robot turned since its
     * image was taken. NaN without a goal.
     */
    var goalAngleDeg: Double = Double.NaN
        private set

    /**
     * How fast the goal moves across the field as the camera sees it, degrees/s
     * CCW (robot heading taken out, so turning in place reads 0; driving past it
     * doesn't). Smoothed over [RATE_SMOOTHING_S]; 0 without a goal.
     */
    var goalRateDegPerS: Double = 0.0
        private set

    /** [goalAngleDeg] minus [angleDeg]: how far the turret is off the goal. NaN without a goal. */
    var aimErrorDeg: Double = Double.NaN
        private set

    /** Horizontal distance from the turret axis to the CELL opening's centre while tracking a centred goal, else NaN. */
    var goalDistanceIn: Double = Double.NaN
        private set

    /** Height of the CELL opening's centre above the tiles, from the camera mount (about 59.5 in. raised), else NaN. */
    var goalHeightIn: Double = Double.NaN
        private set

    /** The goal's tx points at the CELL opening's centre, not just the average of its visible tags (see `GoalAim`). */
    var goalCentred: Boolean = false
        private set

    /** Tracking with [aimErrorDeg] inside [TurretConfig.onTargetDeg] for at least [TurretConfig.onTargetMs]. */
    var onTarget: Boolean = false
        private set

    override fun init(hardwareMap: HardwareMap) {
        servos = RobotConfig.Turret.SERVOS.map { hardwareMap.get(Servo::class.java, it) }
    }

    override fun writeHardware() {
        servos.forEachIndexed { i, servo ->
            val trim = if (i == 0) 0.0 else TurretConfig.secondServoTrim
            val position = (TurretConfig.forwardPosition + trim + targetDeg / TurretConfig.degPerPosition).coerceIn(0.0, 1.0)
            if (i == 0) servoPosition = position
            servo.position = position
        }
    }

    /**
     * Aims the turret until interrupted ([aimMode]). The camera wins: while
     * [goal] is in view the turret points at it and the stick is ignored
     * unless [override] is held. With no goal (or [override]), a [manual]
     * stick (-1..1, CCW positive) past [TurretConfig.manualDeadband] turns it
     * at up to [TurretConfig.manualDegPerS]; with neither it holds its field
     * direction.
     *
     * [goal] gets the camera's yaw when the image was taken (modelled turret
     * angle + robot heading, degrees CCW), for `GoalLock`. [captureNanos] is when the camera took the current frame's image
     * (`LimelightSubsystem.captureNanos`, `System.nanoTime`); [robotHeading]
     * is the robot's heading, radians CCW (`drive.pose.heading`). The image is
     * about 50 ms old when it arrives, so its `tx` is applied to where the
     * turret and robot were then, not now (by [angleDeg]'s model, so the
     * servos' delay can't make it overshoot). The target glides to the goal
     * over about [TurretConfig.cameraSmoothingMs] and ignores errors under
     * [TurretConfig.cameraDeadbandDeg].
     */
    fun track(
        goal: (cameraYawDeg: Double) -> GoalSighting?,
        captureNanos: () -> Long,
        robotHeading: () -> Double,
        manual: () -> Double = { 0.0 },
        override: () -> Boolean = { false },
    ): Command = logged(
        "Turret track",
        infinite {
            val now = clock.nanos()
            val dt = lastLoopNs?.let { (now - it) / 1e9 } ?: 0.0
            if (lastLoopNs == null) angleDeg = targetDeg
            lastLoopNs = now
            val turnedDeg = updateHeading(robotHeading())
            modelServos(now, dt)
            history.add(now, headingDeg, targetDeg, angleDeg)

            val captureNs = captureNanos()
            val cameraYawDeg = history.at(captureNs)?.let { it.angleDeg + it.headingDeg } ?: Double.NaN
            val sighting = goal(cameraYawDeg)?.takeIf { it.txDeg.isFinite() }
            goalTxDeg = sighting?.txDeg ?: Double.NaN
            goalCentred = sighting?.centred ?: false
            goalDistanceIn = sighting?.distanceIn ?: Double.NaN
            goalHeightIn = sighting?.heightIn ?: Double.NaN
            val stick = manual().takeIf { it.isFinite() } ?: 0.0
            val steering = abs(stick) > TurretConfig.manualDeadband && (sighting == null || override())

            aimMode = when {
                steering -> AimMode.MANUAL
                sighting != null -> AimMode.CAMERA
                else -> AimMode.HOLD
            }
            when (aimMode) {
                AimMode.MANUAL -> {
                    val exp = TurretConfig.manualExponent.takeIf { it.isFinite() && it > 0.0 } ?: 1.0
                    aimAt(targetDeg + stick.coerceIn(-1.0, 1.0).curve(exp) * TurretConfig.manualDegPerS * dt)
                }
                AimMode.CAMERA -> {
                    aimAt(targetDeg - turnedDeg)
                    correctFromCamera(sighting!!, captureNs)
                }
                else -> aimAt(targetDeg - turnedDeg)
            }
            if (aimMode != AimMode.CAMERA) {
                frameGoalDeg = Double.NaN
                lastFieldGoalDeg = Double.NaN
                goalRateDegPerS = 0.0
            }
            goalAngleDeg = frameGoalDeg - (headingDeg - frameHeadingDeg)
            aimErrorDeg = goalAngleDeg - angleDeg

            val inside = abs(aimErrorDeg) <= TurretConfig.onTargetDeg
            onTargetSinceNs = if (inside) onTargetSinceNs ?: now else null
            onTarget = onTargetSinceNs?.let { (now - it) / 1e6 >= TurretConfig.onTargetMs } ?: false
        }.requiring(this).setEnd { makeSafe() },
    )

    /** Points the turret at [deg] (CCW from the front) until interrupted, for bring-up. */
    fun aim(deg: () -> Double): Command =
        logged("Turret aim", infinite { aimAt(deg()) }.requiring(this).setEnd { makeSafe() })

    /** Moves [angleDeg] toward the target the servos were given [TurretConfig.servoLagMs] ago. */
    private fun modelServos(now: Long, dt: Double) {
        val lagNs = (TurretConfig.servoLagMs * 1e6).toLong()
        val commanded = history.at(now - lagNs)?.targetDeg ?: targetDeg
        val step = TurretConfig.maxTurretDegPerS * dt
        angleDeg += (commanded - angleDeg).coerceIn(-step, step)
    }

    /**
     * A new frame ([captureNs]) places the goal where the modelled turret and
     * the robot pointed when its image was taken, less the robot's turn since.
     * The target then moves part of the way there: the share a
     * [TurretConfig.cameraSmoothingMs] glide covers in the time since the last frame.
     */
    private fun correctFromCamera(sighting: GoalSighting, captureNs: Long) {
        if (captureNs == frameCaptureNs) return
        val sinceLastS = if (frameCaptureNs == 0L) FIRST_FRAME_S else ((captureNs - frameCaptureNs) / 1e9).coerceIn(0.0, 0.1)
        frameCaptureNs = captureNs
        val then = history.at(captureNs)
        frameGoalDeg = (then?.angleDeg ?: angleDeg) - sighting.txDeg
        frameHeadingDeg = then?.headingDeg ?: headingDeg
        updateGoalRate(frameGoalDeg + frameHeadingDeg, sinceLastS)
        val errorDeg = frameGoalDeg - (headingDeg - frameHeadingDeg) - targetDeg
        val goalStill = abs(goalRateDegPerS) < TurretConfig.goalStillDegPerS
        if (goalStill && abs(errorDeg) < TurretConfig.cameraDeadbandDeg) return
        val smoothingS = TurretConfig.cameraSmoothingMs / 1e3
        val share = if (smoothingS > 0.0) 1.0 - exp(-sinceLastS / smoothingS) else 1.0
        aimAt(targetDeg + share * errorDeg)
    }

    /** Smooths the goal's field-direction change per frame into [goalRateDegPerS]. */
    private fun updateGoalRate(fieldGoalDeg: Double, sinceLastS: Double) {
        val last = lastFieldGoalDeg
        lastFieldGoalDeg = fieldGoalDeg
        if (last.isNaN() || sinceLastS <= 0.0) {
            goalRateDegPerS = 0.0
            return
        }
        val share = 1.0 - exp(-sinceLastS / RATE_SMOOTHING_S)
        goalRateDegPerS += share * ((fieldGoalDeg - last) / sinceLastS - goalRateDegPerS)
    }

    private fun aimAt(deg: Double) {
        if (deg.isFinite()) targetDeg = deg.coerceIn(travel)
    }

    /** Follows the robot heading through its 0/360° wrap; returns how far it turned since last loop, degrees CCW. */
    private fun updateHeading(rawRad: Double): Double {
        if (!rawRad.isFinite()) return 0.0
        val last = lastRawHeadingRad
        lastRawHeadingRad = rawRad
        if (last.isNaN()) {
            headingDeg = Math.toDegrees(rawRad)
            return 0.0
        }
        var delta = rawRad - last
        while (delta > PI) delta -= 2 * PI
        while (delta < -PI) delta += 2 * PI
        val deg = Math.toDegrees(delta)
        headingDeg += deg
        return deg
    }

    /** Stops aiming; the servos keep holding [targetDeg]. */
    private fun makeSafe() {
        aimMode = AimMode.NONE
        lastLoopNs = null
        lastRawHeadingRad = Double.NaN
        history.clear()
        frameCaptureNs = 0L
        frameGoalDeg = Double.NaN
        lastFieldGoalDeg = Double.NaN
        goalRateDegPerS = 0.0
        goalTxDeg = Double.NaN
        goalAngleDeg = Double.NaN
        aimErrorDeg = Double.NaN
        goalCentred = false
        goalDistanceIn = Double.NaN
        goalHeightIn = Double.NaN
        onTarget = false
        onTargetSinceNs = null
    }

    override fun health(): String = when {
        onTarget -> "on target"
        goalTxDeg.isFinite() -> String.format(Locale.US, "tracking, tx %.1f°", goalTxDeg)
        else -> "no goal"
    }

    /** The automatic channels, plus the [TurretConfig] calibration in use. */
    override fun logState(log: StateLog) {
        AutomaticStateLog.record(this, log)
        log.put("config/forwardPosition", TurretConfig.forwardPosition)
        log.put("config/degPerPosition", TurretConfig.degPerPosition)
        log.put("config/secondServoTrim", TurretConfig.secondServoTrim)
        log.put("config/maxTurretDegPerS", TurretConfig.maxTurretDegPerS)
        log.put("config/servoLagMs", TurretConfig.servoLagMs)
        log.put("config/cameraSmoothingMs", TurretConfig.cameraSmoothingMs)
        log.put("config/cameraDeadbandDeg", TurretConfig.cameraDeadbandDeg)
        log.put("config/goalStillDegPerS", TurretConfig.goalStillDegPerS)
    }

    override fun onCommandFault() = makeSafe()

    override fun stop() = makeSafe()

    private companion object {
        /** Glide time credited to the first frame of a lock-on, seconds (about two Limelight frames). */
        const val FIRST_FRAME_S = 0.02

        /** Time constant smoothing [goalRateDegPerS]: frames are ~11 ms apart and the goal angle jitters ~0.2°. */
        const val RATE_SMOOTHING_S = 0.15
    }
}

/**
 * The robot heading, turret target and modelled turret angle of the last
 * [SPAN_NANOS], so a camera frame can be read against where things pointed
 * when its image was taken, and the servo model can look up old targets.
 */
private class AimHistory {
    data class Sample(val nanos: Long, val headingDeg: Double, val targetDeg: Double, val angleDeg: Double)

    private val samples = ArrayDeque<Sample>()

    fun add(nanos: Long, headingDeg: Double, targetDeg: Double, angleDeg: Double) {
        samples.addLast(Sample(nanos, headingDeg, targetDeg, angleDeg))
        while (samples.size > 2 && nanos - samples[1].nanos > SPAN_NANOS) samples.removeFirst()
    }

    /** The sample at [nanos], interpolated; the oldest or newest outside the history; null when empty. */
    fun at(nanos: Long): Sample? {
        val after = samples.indexOfFirst { it.nanos >= nanos }
        if (after == -1) return samples.lastOrNull()
        if (after == 0) return samples.first()
        val a = samples[after - 1]
        val b = samples[after]
        val t = (nanos - a.nanos).toDouble() / (b.nanos - a.nanos)
        fun lerp(x: Double, y: Double) = x + t * (y - x)
        return Sample(nanos, lerp(a.headingDeg, b.headingDeg), lerp(a.targetDeg, b.targetDeg), lerp(a.angleDeg, b.angleDeg))
    }

    fun clear() = samples.clear()

    private companion object {
        const val SPAN_NANOS = 1_000_000_000L
    }
}

/**
 * Turret calibration and aiming settings, live-editable in Panels. Calibrate
 * in Turret Test, then copy the values here.
 */
@Configurable
object TurretConfig {
    /** Servo position (0..1) that points the turret at the robot's front (Turret Test, 2026-12-01). */
    @JvmField var forwardPosition = 0.3882

    /**
     * Turret degrees per 1.0 of servo position; negative if a higher position
     * turns the turret clockwise. goBILDA 5-turn servo: 0.9°/µs over the hub's
     * 600–2400 µs range is 1620° of servo, ÷ 2.75 gearing ≈ 589° of turret
     * (checked: 90° commanded is 90°).
     */
    @JvmField var degPerPosition = 589.0

    /** Added to every servo but the first, so they agree on an angle instead of fighting. */
    @JvmField var secondServoTrim = 0.0

    /** How fast the turret really turns, degrees/second, for [TurretSubsystem.angleDeg]'s model. */
    @JvmField var maxTurretDegPerS = 450.0

    /**
     * How long the servos take to start moving after a new position, ms (40–120
     * in the logs). Too low and it overshoots and swings; too high and it's slow.
     */
    @JvmField var servoLagMs = 100.0

    /** How long the target takes to glide most of the way (63%) to a new goal, ms: lower snappier, higher smoother. */
    @JvmField var cameraSmoothingMs = 60.0

    /** While the goal is still, camera errors smaller than this aren't corrected, degrees: stops jitter. */
    @JvmField var cameraDeadbandDeg = 1.0

    /** The goal counts as still below this speed, degrees/s: only then are errors under [cameraDeadbandDeg] left alone. */
    @JvmField var goalStillDegPerS = 4.0

    @JvmField var onTargetDeg = 1.5
    @JvmField var onTargetMs = 100.0

    /** Turret speed at full operator stick, degrees/second. */
    @JvmField var manualDegPerS = 300.0

    /** Operator stick curve: 1 linear, 2 squared (fine control near centre), 3 cubic. */
    @JvmField var manualExponent = 2.0

    /** Operator stick below this leaves the turret to the camera. */
    @JvmField var manualDeadband = 0.1
}
