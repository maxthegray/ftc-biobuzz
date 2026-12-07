package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.pedropathing.math.Velocity
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.roundToInt
import kotlin.math.sin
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
 * The ELC Encoder V2 ([RobotConfig.Turret.ENCODER], analog output) measures
 * the real angle ([measuredDeg]); [trimDeg] corrects the servo command until
 * the turret sits on its target. Every camera frame is compared with where
 * the turret pointed when the image was taken. Without a working encoder
 * (not configured, or [encoderFault]) [angleDeg] falls back to a model: the
 * servos start moving [TurretConfig.servoLagMs] after a new command, then
 * turn at [TurretConfig.maxTurretDegPerS].
 */
class TurretSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val travel: ClosedFloatingPointRange<Double> = RobotConfig.Turret.TRAVEL_DEG,
) : SubsystemBase("Turret") {

    private var servos: List<Servo> = emptyList()
    private var encoder: AnalogInput? = null
    private val history = AimHistory()
    private var modelDeg = 0.0
    private var stillRawDeg = Double.NaN
    private var stillSinceNs = 0L
    private var steadyTargetDeg = Double.NaN
    private var steadySinceNs = 0L
    private var divergedSinceNs: Long? = null
    private var faultRawDeg = 0.0
    private var started = false
    private var steadyCommandDeg = Double.NaN
    private var steadyCommandSinceNs = 0L
    private var centring = false
    private var writtenSoloServo = Int.MIN_VALUE // the first write enables every servo, even one a test left limp

    /** Where the aim is, without the lead: the camera and the robot's turn move this, never [targetDeg]. */
    private var aimDeg = 0.0
    private var lastLoopNs: Long? = null
    /** Adds up the robot's real turns, so a [headingReset] doesn't change it; [lastRawHeadingRad] is the odometry's own. */
    private var headingDeg = 0.0
    private var lastRawHeadingRad = Double.NaN
    private var frameCaptureNs = 0L
    private var frameGoalDeg = Double.NaN
    private var frameHeadingDeg = 0.0
    private var lastFieldGoalDeg = Double.NaN
    private var onTargetSinceNs: Long? = null

    /** The angle the servos are told to hold, degrees CCW from the robot's front: the aim plus [leadDeg], inside the travel. */
    var targetDeg: Double = 0.0
        private set

    /**
     * How far ahead of the aim the servos are sent, degrees CCW, because the
     * turret trails a moving goal by [TurretConfig.leadMs]. 0 unless tracking.
     */
    var leadDeg: Double = 0.0
        private set

    /**
     * Where the turret is now: [measuredDeg], or without a working encoder the
     * servo model ([targetDeg] from [TurretConfig.servoLagMs] ago, reached at
     * [TurretConfig.maxTurretDegPerS]). Updated by the turret's commands.
     */
    var angleDeg: Double = 0.0
        private set

    /** The encoder's own angle, 0..360 degrees as it reads (for calibration); NaN without an encoder. */
    var encoderRawDeg: Double = Double.NaN
        private set

    /** The turret angle the encoder measures, degrees CCW from the front; NaN without an encoder. Not used during an [encoderFault]. */
    var measuredDeg: Double = Double.NaN
        private set

    /** Added to the servo command so [measuredDeg] reaches [targetDeg], degrees (at most [TurretConfig.maxTrimDeg]). */
    var trimDeg: Double = 0.0
        private set

    /**
     * For Turret Test's fighting sweep: only this servo (index into
     * [RobotConfig.Turret.SERVOS]) is powered, the others go limp. -1 powers all.
     */
    var soloServo: Int = -1

    /** The turret isn't getting to its target and the encoder is still (jammed, unplugged, or the encoder zero is wrong): aiming by the servo model until the encoder moves. */
    var encoderFault: Boolean = false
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
        encoder = hardwareMap.tryGet(AnalogInput::class.java, RobotConfig.Turret.ENCODER)
    }

    /**
     * Reads the encoder. It turns [RobotConfig.Turret.ENCODER_TURNS_PER_TURRET_TURN]
     * times per turret turn, so one reading fits every 122.7° of turret: the
     * measured angle follows on from the last one, through a jam too. Once the
     * turret has held still for [STILL_NS] with a fit within [ARRIVED_DEG] of
     * [targetDeg] (the servos hold within about 12° of it), it has arrived and
     * takes that fit, so it comes right after power-up too. The target must not
     * have jumped in the last [FAULT_NS]: the servos start up to about 0.2 s
     * late, and a turret that doesn't start at all is an [encoderFault].
     */
    override fun periodic() {
        val encoder = encoder ?: return
        val now = clock.nanos()
        val ratio = RobotConfig.Turret.ENCODER_TURNS_PER_TURRET_TURN
        val raw = (encoder.voltage / RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS * 360.0).mod(360.0)
        encoderRawDeg = raw
        if (stillRawDeg.isNaN() || abs(wrap180(raw - stillRawDeg)) / ratio > STILL_DEG) {
            stillRawDeg = raw
            stillSinceNs = now
        }
        val stillNs = now - stillSinceNs
        if (steadyTargetDeg.isNaN() || abs(targetDeg - steadyTargetDeg) > TARGET_JUMP_DEG) {
            steadyTargetDeg = targetDeg
            steadySinceNs = now
        }

        val sign = if (TurretConfig.encoderReversed) -1.0 else 1.0
        val inWindow = wrap180(sign * (raw - TurretConfig.encoderForwardDeg)) / ratio
        val window = 360.0 / ratio
        fun fitNearest(deg: Double) = inWindow + ((deg - inWindow) / window).roundToInt() * window
        val atTarget = fitNearest(targetDeg)
        measuredDeg = if (measuredDeg.isNaN()) atTarget else fitNearest(measuredDeg)

        val diverged = started && !centring && abs(targetDeg - measuredDeg) > FAULT_DEG
        divergedSinceNs = if (diverged) divergedSinceNs ?: now else null
        if (encoderFault) {
            encoderFault = abs(wrap180(raw - faultRawDeg)) / ratio <= FAULT_CLEAR_DEG
        } else if (stillNs >= FAULT_NS && divergedSinceNs?.let { now - it >= FAULT_NS } == true) {
            encoderFault = true
            faultRawDeg = raw
            trimDeg = 0.0
        }
        val settled = stillNs >= STILL_NS && now - steadySinceNs >= FAULT_NS
        if (settled && !encoderFault && abs(atTarget - targetDeg) <= ARRIVED_DEG) measuredDeg = atTarget
    }

    private fun realAngleDeg(): Double = if (encoderFault || measuredDeg.isNaN()) modelDeg else measuredDeg

    override fun writeHardware() {
        updateTrim()
        val commandDeg = targetDeg + trimDeg
        if (soloServo != writtenSoloServo) {
            writtenSoloServo = soloServo
            servos.forEachIndexed { i, servo ->
                val powered = soloServo == -1 || soloServo == i
                (servo as? ServoImplEx)?.let { if (powered) it.setPwmEnable() else it.setPwmDisable() }
            }
        }
        servos.forEachIndexed { i, servo ->
            val trim = if (i == 0) 0.0 else TurretConfig.secondServoTrim
            val position = if (centring) 0.5 else (TurretConfig.forwardPosition + trim + commandDeg / TurretConfig.degPerPosition).coerceIn(0.0, 1.0)
            if (i == 0) servoPosition = position
            servo.position = position
        }
    }

    /**
     * Once the turret has stopped near its target, moves [trimDeg] by the whole
     * measured error in one jump, so the servos snap it there whatever their
     * calibration, backlash and load. Errors under [TurretConfig.trimDeadbandDeg]
     * are left alone. The command must have held for [COMMAND_HOLD_NS] first:
     * until then the turret may not have started on it. Runs only after start.
     */
    private fun updateTrim() {
        val now = clock.nanos()
        started = true
        val commandDeg = targetDeg + trimDeg
        if (centring || steadyCommandDeg.isNaN() || abs(commandDeg - steadyCommandDeg) > STILL_DEG) {
            steadyCommandDeg = commandDeg
            steadyCommandSinceNs = now
        }
        if (encoderFault || centring || abs(leadDeg) > STILL_DEG) return
        val errorDeg = targetDeg - measuredDeg
        if (!errorDeg.isFinite() || abs(errorDeg) > TRIM_WINDOW_DEG || abs(errorDeg) < TurretConfig.trimDeadbandDeg) return
        if (now - stillSinceNs < TRIM_STILL_NS || now - steadyCommandSinceNs < COMMAND_HOLD_NS) return
        if (servoPosition <= 0.0 || servoPosition >= 1.0) return // at the end of the servos, more can't help
        val max = TurretConfig.maxTrimDeg
        trimDeg = (trimDeg + errorDeg).coerceIn(-max, max)
    }

    /**
     * Aims the turret until interrupted ([aimMode]). The camera wins: while
     * [goal] is in view the turret points at it and the stick is ignored
     * unless [override] is held. With no goal (or [override]), a [manual]
     * stick (-1..1, CCW positive) past [TurretConfig.manualDeadband] turns it
     * at up to [TurretConfig.manualDegPerS]; with neither it holds its field
     * direction. At the end of its reach it swings 360° back and carries on.
     *
     * [goal] gets the camera's yaw when the image was taken (modelled turret
     * angle + robot heading, degrees CCW), for `GoalLock`. [captureNanos] is when the camera took the current frame's image
     * (`LimelightSubsystem.captureNanos`, `System.nanoTime`); [robotHeading]
     * is the robot's heading, radians CCW (`drive.pose.heading`). The image is
     * about 50 ms old when it arrives, so its `tx` is applied to where the
     * turret ([angleDeg]) and robot were then, not now, so the servos' delay
     * can't make it overshoot. The target glides to the goal
     * over about [TurretConfig.cameraSmoothingMs] and ignores errors under
     * [TurretConfig.cameraDeadbandDeg].
     *
     * [robotVelocity] is the robot's field velocity, inches/s and radians/s
     * (`drive.liveVelocity`; null means no lead), for [leadDeg]: the whole goal
     * motion in `CAMERA`, the robot's turn only in `HOLD`, none in `MANUAL`.
     */
    fun track(
        goal: (cameraYawDeg: Double) -> GoalSighting?,
        captureNanos: () -> Long,
        robotHeading: () -> Double,
        robotVelocity: () -> Velocity?,
        manual: () -> Double = { 0.0 },
        override: () -> Boolean = { false },
    ): Command = logged(
        "Turret track",
        infinite {
            val now = clock.nanos()
            val dt = lastLoopNs?.let { (now - it) / 1e9 } ?: 0.0
            if (lastLoopNs == null) modelDeg = targetDeg
            lastLoopNs = now
            val turnedDeg = updateHeading(robotHeading())
            modelServos(now, dt)
            angleDeg = realAngleDeg()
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
                    aimAround(aimDeg + stick.coerceIn(-1.0, 1.0).curve(TurretConfig.manualExponent) * TurretConfig.manualDegPerS * dt)
                }
                AimMode.CAMERA -> {
                    aimAround(aimDeg - turnedDeg)
                    correctFromCamera(sighting!!, captureNs)
                }
                else -> aimAround(aimDeg - turnedDeg)
            }
            if (aimMode != AimMode.CAMERA) {
                frameGoalDeg = Double.NaN
                lastFieldGoalDeg = Double.NaN
                goalRateDegPerS = 0.0
            }
            goalAngleDeg = frameGoalDeg - (headingDeg - frameHeadingDeg)
            aimErrorDeg = goalAngleDeg - angleDeg
            leadDeg = leadFor(robotVelocity())
            targetDeg = withinTravel(aimDeg + leadDeg)

            val inside = abs(aimErrorDeg) <= TurretConfig.onTargetDeg
            onTargetSinceNs = if (inside) onTargetSinceNs ?: now else null
            onTarget = onTargetSinceNs?.let { (now - it) / 1e6 >= TurretConfig.onTargetMs } ?: false
        }.requiring(this).setEnd { makeSafe() },
    )

    /** Points the turret at [deg] (CCW from the front) until interrupted, for bring-up. */
    fun aim(deg: () -> Double): Command =
        logged(
            "Turret aim",
            infinite {
                aimAt(deg())
                targetDeg = aimDeg
                modelDeg = targetDeg
                angleDeg = realAngleDeg()
            }.requiring(this).setEnd { makeSafe() },
        )

    /** Holds every servo at position 0.5, ignoring the calibration and the encoder, until interrupted: for meshing them with the turret. */
    fun centreServos(): Command =
        logged(
            "Turret servos to 0.5",
            infinite {
                centring = true
                soloServo = -1
            }.requiring(this).setEnd { makeSafe() },
        )

    /**
     * The odometry heading was just set [jumpRad] higher (CCW) without the
     * robot turning. Call it along with the reset, so [track] doesn't take the
     * jump for a turn.
     */
    fun headingReset(jumpRad: Double) {
        if (jumpRad.isFinite()) lastRawHeadingRad += jumpRad
    }

    /** Call after changing the calibration (Turret Test), which takes [trimDeg] in: the encoder is read afresh. */
    fun recalibrated() {
        trimDeg = 0.0
        measuredDeg = Double.NaN
        encoderFault = false
        divergedSinceNs = null
    }

    /** Moves the servo model toward the target the servos were given [TurretConfig.servoLagMs] ago. */
    private fun modelServos(now: Long, dt: Double) {
        val lagNs = (TurretConfig.servoLagMs * 1e6).toLong()
        val commanded = history.at(now - lagNs)?.targetDeg ?: targetDeg
        val step = TurretConfig.maxTurretDegPerS * dt
        modelDeg += (commanded - modelDeg).coerceIn(-step, step)
    }

    /**
     * A new frame ([captureNs]) places the goal where the modelled turret and
     * the robot pointed when its image was taken, less the robot's turn since.
     * The aim then moves part of the way there: the share a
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
        // Early in a swing the turret still sees the goal a whole turn from the aim.
        val errorDeg = wrap180(frameGoalDeg - (headingDeg - frameHeadingDeg) - aimDeg)
        frameGoalDeg = aimDeg + errorDeg + (headingDeg - frameHeadingDeg)
        val goalStill = abs(goalRateDegPerS) < TurretConfig.goalStillDegPerS
        if (goalStill && abs(errorDeg) < TurretConfig.cameraDeadbandDeg) return
        val smoothingS = TurretConfig.cameraSmoothingMs / 1e3
        val share = if (smoothingS > 0.0) 1.0 - exp(-sinceLastS / smoothingS) else 1.0
        aimAround(aimDeg + share * errorDeg)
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
        goalRateDegPerS += share * (wrap180(fieldGoalDeg - last) / sinceLastS - goalRateDegPerS)
    }

    /**
     * How far the goal's angle will move in [TurretConfig.leadMs]. Turning
     * CCW moves it CW; driving past it moves it by the turret axis's speed
     * across the line to the goal over the distance.
     */
    private fun leadFor(field: Velocity?): Double {
        if (field == null || !TurretConfig.leadEnabled || aimMode == AimMode.MANUAL) return 0.0
        if (!field.vx.isFinite() || !field.vy.isFinite() || !field.omega.isFinite()) return 0.0
        var radPerS = -field.omega
        if (aimMode == AimMode.CAMERA && lastRawHeadingRad.isFinite() && goalAngleDeg.isFinite() && goalDistanceIn.isFinite() && goalDistanceIn >= MIN_LEAD_DISTANCE_IN) {
            val robot = field.toTwist(lastRawHeadingRad)
            val axisLeft = robot.vy + field.omega * RobotConfig.Turret.AXIS_FORWARD_IN
            val goalRad = Math.toRadians(goalAngleDeg)
            radPerS += (robot.vx * sin(goalRad) - axisLeft * cos(goalRad)) / goalDistanceIn
        }
        val max = TurretConfig.maxLeadDeg
        return (Math.toDegrees(radPerS) * TurretConfig.leadMs / 1e3).coerceIn(-max, max)
    }

    private fun aimAt(deg: Double) {
        if (deg.isFinite()) aimDeg = withinTravel(deg)
    }

    /**
     * [aimAt] for tracking: past the end of the reach the turret swings a whole
     * turn back to the same direction, if it can reach it there. The goal moves
     * with it, so [onTarget] is false until the turret lands. A jammed turret
     * stays at the end instead.
     */
    private fun aimAround(deg: Double) {
        val reach = reachDeg()
        val turn = if (deg > reach.endInclusive) -360.0 else if (deg < reach.start) 360.0 else 0.0
        val swing = turn != 0.0 && !encoderFault && deg + turn in reach
        if (swing) frameGoalDeg += turn
        aimAt(if (swing) deg + turn else deg)
    }

    private fun withinTravel(deg: Double): Double = deg.coerceIn(reachDeg())

    /** The angles the turret can really reach, degrees CCW: the travel limit, or less where the servos run out of range. */
    fun reachDeg(): ClosedFloatingPointRange<Double> {
        val atZero = -TurretConfig.forwardPosition * TurretConfig.degPerPosition
        val atOne = atZero + TurretConfig.degPerPosition
        return maxOf(travel.start, minOf(atZero, atOne))..minOf(travel.endInclusive, maxOf(atZero, atOne))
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

    /** Stops aiming; the servos keep holding the aim, without the lead. */
    private fun makeSafe() {
        centring = false
        aimMode = AimMode.NONE
        leadDeg = 0.0
        targetDeg = aimDeg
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
        encoderFault -> "FAULT: turret not following, possible jam (or encoder unplugged or not zeroed), aiming by the servo model"
        encoder == null -> "no encoder, aiming by the servo model"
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
        log.put("config/leadEnabled", TurretConfig.leadEnabled)
        log.put("config/leadMs", TurretConfig.leadMs)
        log.put("config/maxLeadDeg", TurretConfig.maxLeadDeg)
        log.put("config/encoderForwardDeg", TurretConfig.encoderForwardDeg)
        log.put("config/encoderReversed", TurretConfig.encoderReversed)
        log.put("config/trimDeadbandDeg", TurretConfig.trimDeadbandDeg)
    }

    override fun onCommandFault() {
        soloServo = -1
        makeSafe()
    }

    override fun stop() {
        soloServo = -1
        makeSafe()
    }

    private companion object {
        /** Glide time credited to the first frame of a lock-on, seconds (about two Limelight frames). */
        const val FIRST_FRAME_S = 0.02

        /** Time constant smoothing [goalRateDegPerS]: frames are ~11 ms apart and the goal angle jitters ~0.2°. */
        const val RATE_SMOOTHING_S = 0.15

        /** Closer than this the goal distance is a misread: only the robot's turn is led. */
        const val MIN_LEAD_DISTANCE_IN = 12.0

        /** The turret counts as still once it has stayed within [STILL_DEG] for [STILL_NS]. */
        const val STILL_DEG = 0.5
        const val STILL_NS = 250_000_000L

        /** A target that moved more than this, degrees, has jumped. Well under half of one encoder turn (61° of turret). */
        const val TARGET_JUMP_DEG = 15.0

        /** The trim waits only this long once the turret is still: every bit delays the last few degrees. */
        const val TRIM_STILL_NS = 100_000_000L

        /** The servos start up to about 0.23 s after a new command: the trim waits this long after the last one. */
        const val COMMAND_HOLD_NS = 300_000_000L

        /** The trim ignores errors bigger than this, degrees: the turret is still on its way. */
        const val TRIM_WINDOW_DEG = 15.0

        /** A still turret within this of its target, degrees, has arrived. */
        const val ARRIVED_DEG = 15.0

        /** Further than this from the target, degrees, for [FAULT_NS] with the encoder still: [encoderFault], until the encoder moves [FAULT_CLEAR_DEG] of turret. */
        const val FAULT_DEG = 30.0
        const val FAULT_NS = 500_000_000L
        const val FAULT_CLEAR_DEG = 5.0

        fun wrap180(deg: Double): Double = (deg + 180.0).mod(360.0) - 180.0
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
    /** Servo position (0..1) that points the turret at the robot's front (agrees with [encoderForwardDeg]: the median of 78 stops in the logs, 2026-12-07). */
    @JvmField var forwardPosition = 0.3892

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

    /** Send the servos ahead of a moving goal ([leadMs]); off, the turret trails it. */
    @JvmField var leadEnabled = true

    /** How far behind a moving goal the turret runs, ms: raise it if it still trails in a steady turn, lower it if it runs ahead. */
    @JvmField var leadMs = 140.0

    /** The lead's limit each way, degrees: 10° at 140 ms is a goal moving 71°/s; it trails one that moves faster. */
    @JvmField var maxLeadDeg = 10.0

    @JvmField var onTargetDeg = 1.5
    @JvmField var onTargetMs = 100.0

    /** Turret speed at full operator stick, degrees/second. */
    @JvmField var manualDegPerS = 300.0

    /** Operator stick curve: 1 linear, 2 squared (fine control near centre), 3 cubic. */
    @JvmField var manualExponent = 2.0

    /** Operator stick below this leaves the turret to the camera. */
    @JvmField var manualDeadband = 0.1

    /** The encoder's reading (`encoder raw deg` in Turret Test) with the turret facing the robot's front (2026-12-07, 60-tooth gear). */
    @JvmField var encoderForwardDeg = 124.3

    /** Set if turning the turret CCW (dpad down, 90° left) makes the measured angle go negative. */
    @JvmField var encoderReversed = false

    /** Once stopped, measured errors smaller than this aren't corrected, degrees. The servos' own deadband is about 1.3° of turret. */
    @JvmField var trimDeadbandDeg = 1.0

    /** The trim's limit each way, degrees: bigger errors mean recalibrate `forwardPosition` / `degPerPosition`. 0 turns the trim off. */
    @JvmField var maxTrimDeg = 8.0
}
