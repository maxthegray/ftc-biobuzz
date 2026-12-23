package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.pedropathing.math.Velocity
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.hypot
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

    /** No stick, no goal in view: the turret points at the last goal the camera saw, moved along with the robot's driving and turning since. */
    REMEMBERED,

    /** No stick, no goal in view: the turret points where odometry puts the goal. */
    ODOMETRY,

    /** No stick, no goal: the turret keeps its field direction while the robot turns. */
    HOLD,

    /** Just after Start: the turret holds the robot's front until the encoder takes its first stop there as its zero. */
    ZEROING,

    /** Not tracking. */
    NONE,
}

/**
 * The turret: positional servos ([RobotConfig.Turret.SERVOS]) geared to the
 * turret, all commanded to one angle. The servos hold the angle themselves;
 * this subsystem only decides it. Angles are degrees counterclockwise (seen
 * from above) from the robot's front, inside [TurretConfig.minDeg]..[TurretConfig.maxDeg].
 *
 * The ELC Encoder V2 ([RobotConfig.Turret.ENCODER], analog output) is
 * zeroed at the front after Start and then measures every move
 * ([measuredDeg]), jams included; every stop records how far it is from the
 * command ([stopErrorDeg]). Every camera frame is compared with where
 * the turret pointed when the image was taken. Without a measured angle
 * (no encoder, not zeroed yet, or lost count) [angleDeg] falls back to a model: the
 * servos start moving [TurretConfig.servoLagMs] after a new command, then
 * turn at [TurretConfig.maxTurretDegPerS].
 */
class TurretSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val travel: () -> ClosedFloatingPointRange<Double> = { TurretConfig.minDeg..TurretConfig.maxDeg },
    private val servoPositions: ClosedFloatingPointRange<Double> = RobotConfig.Turret.SERVO_POSITIONS,
) : SubsystemBase("Turret") {

    private var servos: List<Servo> = emptyList()
    private var encoder: AnalogInput? = null
    private val history = AimHistory()
    private var modelDeg = 0.0
    private var stillRawDeg = Double.NaN
    private var stillSinceNs = 0L
    private var steadyTargetDeg = Double.NaN
    private var steadySinceNs = 0L
    private var bandLowDeg = Double.NaN
    private var bandHighDeg = Double.NaN
    private var bandSinceNs = 0L
    private var divergedSinceNs: Long? = null
    private var faultRawDeg = 0.0
    private var started = false
    private var startedNs = 0L
    private var stopChecked = false
    private var zeroed = false
    private var lastReadNs = 0L
    private var skippedReads = 0
    private var trimJumpedNs: Long? = null
    private var trimAtDeg = 0.0
    /** When each [targetDeg] of the last [COMMAND_HOLD_NS] was read, oldest first. */
    private val recentTargets = ArrayDeque<Pair<Long, Double>>()

    /** Where the aim is, without the lead: the camera and the robot's turn move this, never [targetDeg]. */
    private var aimDeg = 0.0
    private var lastLoopNs: Long? = null
    /** Adds up the robot's real turns, so a [headingReset] doesn't change it; [lastRawHeadingRad] is the odometry's own. */
    private var headingDeg = 0.0
    private var lastRawHeadingRad = Double.NaN
    private var frameCaptureNs = 0L
    private var frameGoalDeg = Double.NaN
    private var frameHeadingDeg = 0.0
    private var frameDistanceIn = Double.NaN
    private var frameAxisX = 0.0
    private var frameAxisY = 0.0

    /** How far the turret's axis has driven, inches, in the frame [headingDeg] is measured in: from the velocity, so a pose correction doesn't move it. */
    private var axisX = 0.0
    private var axisY = 0.0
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

    /** The encoder's output voltage, to check its span against [RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS]; NaN without an encoder. */
    var encoderVolts: Double = Double.NaN
        private set

    /** The encoder's own angle, 0..360 degrees as it reads (for calibration); NaN without an encoder. */
    var encoderRawDeg: Double = Double.NaN
        private set

    /**
     * The turret angle, degrees CCW from the front: [targetDeg] at the first
     * stop plus how far the encoder has turned since. NaN without an encoder,
     * until the first stop, and after it loses count (until the next stop).
     */
    var measuredDeg: Double = Double.NaN
        private set

    /**
     * How far the encoder put the turret from [targetDeg] at its last stop,
     * degrees: over [CONFIRM_DEG] the servos didn't land where they were told,
     * or the encoder slipped. NaN before the second stop.
     */
    var stopErrorDeg: Double = Double.NaN
        private set

    /** The turret isn't getting to its target and the encoder is still (jammed or unplugged), until the encoder moves; still aiming by [measuredDeg]. */
    var encoderFault: Boolean = false
        private set

    /**
     * Diagnostics: which servos get the command, "both", "left" or "right"
     * (the other gets no pulses and goes limp), to see if they fight.
     */
    var servoPower: String = "both"

    private var appliedServoPower = "both"

    /**
     * Added to [targetDeg] in the servo command, degrees, so the turret lands
     * on the target despite drag and backlash: grows from the encoder's
     * shortfall while the turret sits still off a steady target ([updateTrim]).
     */
    var trimDeg: Double = 0.0
        private set

    /** The servos' commanded position (0..1), for calibration. */
    var servoPosition: Double = Double.NaN
        private set

    var aimMode: AimMode = AimMode.NONE
        private set

    /** The goal's `tx` while tracking sees it, else NaN. The turret aims by `GoalSighting.yawDeg`, not this. */
    var goalTxDeg: Double = Double.NaN
        private set

    /**
     * Where the goal is now, degrees CCW from the robot's front: the camera's
     * last frame, corrected for how far the turret and robot turned and drove since its
     * image was taken, or in `ODOMETRY` where odometry puts it. NaN without a goal.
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

    /**
     * How far the turret is off where it should point, degrees: [aimErrorDeg],
     * or with no goal known its aim (stick or held direction) minus [angleDeg].
     * Near ±360 as a swing starts, before the turret moves. NaN while zeroing
     * or not aiming.
     */
    var offAimDeg: Double = Double.NaN
        private set

    /** [offAimDeg] is within [TurretConfig.maxShotOffDeg]: past it nothing may shoot, not even an override. */
    val nearAim: Boolean get() = abs(offAimDeg) <= TurretConfig.maxShotOffDeg

    /**
     * Horizontal distance from the turret axis to the CELL opening's centre: the camera's
     * last frame less the driving since, in `CAMERA` and `REMEMBERED`. NaN without one.
     */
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
     * times per turret turn, far less than half a turn per loop, so each loop
     * adds its change to [measuredDeg]: no zero, through a jam too. After a
     * gap over [MAX_READ_GAP_NS] it could be a whole encoder turn off, so it
     * starts over like at power-up. A read further from the last than twice
     * [TurretConfig.maxTurretDegPerS] allows is skipped: the analog output
     * passing through its wrap can be caught halfway, a whole encoder turn
     * off. A [measuredDeg] outside the reach is impossible, so it starts over
     * then too. Once the
     * turret has held still [STILL_NS] with the command steady for
     * [COMMAND_HOLD_NS] (the servos start up to about 0.23 s late), it has
     * stopped: [stopErrorDeg] records the difference; the measured angle
     * stays as it is (taking the command hid jams). The first stop after power-up
     * can't be checked and is taken as it is; it waits [FIRST_STOP_NS] after
     * Start, as the servos only move the turret into place about 0.35 s after
     * it (this also runs during init, while they are off). Without a measured
     * angle yet, a looser stop anchors it: the command within [ANCHOR_BAND_DEG]
     * rather than [STILL_DEG], at the band's middle. Camera tracking jitters
     * the command a few degrees while the turret stays put, so a strict stop
     * may never come, and the servo model would stand in all along.
     */
    override fun periodic() {
        val encoder = encoder ?: return
        val now = clock.nanos()
        val ratio = RobotConfig.Turret.ENCODER_TURNS_PER_TURRET_TURN
        encoderVolts = encoder.voltage
        val raw = (encoderVolts / RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS * 360.0).mod(360.0)
        val sign = if (TurretConfig.encoderReversed) -1.0 else 1.0
        if (now - lastReadNs > MAX_READ_GAP_NS) measuredDeg = Double.NaN
        if (encoderRawDeg.isFinite()) {
            val stepDeg = sign * wrap180(raw - encoderRawDeg) / ratio
            val maxStepDeg = 2 * TurretConfig.maxTurretDegPerS * (now - lastReadNs) / 1e9 + GLITCH_SLACK_DEG
            if (abs(stepDeg) > maxStepDeg && skippedReads < MAX_SKIPPED_READS) {
                skippedReads++
                return
            }
            measuredDeg += stepDeg
        }
        skippedReads = 0
        val reach = reachDeg()
        if (measuredDeg < reach.start - OUT_OF_REACH_DEG || measuredDeg > reach.endInclusive + OUT_OF_REACH_DEG) measuredDeg = Double.NaN
        encoderRawDeg = raw
        lastReadNs = now
        if (stillRawDeg.isNaN() || abs(wrap180(raw - stillRawDeg)) / ratio > STILL_DEG) {
            stillRawDeg = raw
            stillSinceNs = now
        }
        val stillNs = now - stillSinceNs
        if (steadyTargetDeg.isNaN() || abs(targetDeg - steadyTargetDeg) > STILL_DEG) {
            steadyTargetDeg = targetDeg
            steadySinceNs = now
        }
        if (bandLowDeg.isNaN() || maxOf(bandHighDeg, targetDeg) - minOf(bandLowDeg, targetDeg) > ANCHOR_BAND_DEG) {
            bandLowDeg = targetDeg
            bandHighDeg = targetDeg
            bandSinceNs = now
        } else {
            bandLowDeg = minOf(bandLowDeg, targetDeg)
            bandHighDeg = maxOf(bandHighDeg, targetDeg)
        }

        val diverged = started && abs(targetDeg - measuredDeg) > FAULT_DEG
        divergedSinceNs = if (diverged) divergedSinceNs ?: now else null
        if (encoderFault) {
            encoderFault = abs(wrap180(raw - faultRawDeg)) / ratio <= FAULT_CLEAR_DEG
        } else if (stillNs >= FAULT_NS && divergedSinceNs?.let { now - it >= FAULT_NS } == true) {
            encoderFault = true
            faultRawDeg = raw
        }
        val stopped = started && now - startedNs >= FIRST_STOP_NS && !encoderFault &&
            stillNs >= STILL_NS && now - steadySinceNs >= COMMAND_HOLD_NS
        if (stopped && !stopChecked) {
            val errorDeg = measuredDeg - targetDeg
            if (errorDeg.isFinite()) stopErrorDeg = errorDeg
            if (!errorDeg.isFinite()) measuredDeg = targetDeg
        }
        stopChecked = stopped
        if (measuredDeg.isNaN() && started && now - startedNs >= FIRST_STOP_NS && !encoderFault &&
            stillNs >= STILL_NS && now - bandSinceNs >= COMMAND_HOLD_NS
        ) {
            measuredDeg = (bandLowDeg + bandHighDeg) / 2
        }
        if (measuredDeg.isFinite()) zeroed = true
        updateTrim(now, stillNs)
    }

    /**
     * Closes the loop on the encoder: with the turret still for [TRIM_STILL_NS]
     * and the targets of the last [COMMAND_HOLD_NS] within [TRIM_STEADY_DEG], a shortfall
     * over [TRIM_DEADBAND_DEG] and under [TRIM_WINDOW_DEG] is added to [trimDeg]
     * whole, up to [TurretConfig.maxTrimDeg]. The shortfall is measured from the
     * nearest of those targets: the servos may still be on an older one. The next jump waits
     * [COMMAND_HOLD_NS] for the servos to start; a turret still short then gets
     * the rest added too, so a stuck one is pushed harder each time.
     * Drag differs along the travel, so a target [TRIM_RESET_DEG] from where
     * the trim was learned starts it over. Frozen through an encoder fault or
     * without a measured angle; 0 with [TurretConfig.trimEnabled] off.
     */
    private fun updateTrim(now: Long, stillNs: Long) {
        if (!TurretConfig.trimEnabled) {
            trimDeg = 0.0
            return
        }
        recentTargets.addLast(now to targetDeg)
        while (recentTargets.size > 1 && now - recentTargets[1].first >= COMMAND_HOLD_NS) recentTargets.removeFirst()
        if (encoderFault || measuredDeg.isNaN() || stillNs < TRIM_STILL_NS || now - recentTargets.first().first < COMMAND_HOLD_NS) return
        if (trimJumpedNs?.let { now - it < COMMAND_HOLD_NS } == true) return
        val low = recentTargets.minOf { it.second }
        val high = recentTargets.maxOf { it.second }
        if (high - low > TRIM_STEADY_DEG) return
        val errorDeg = measuredDeg.coerceIn(low, high) - measuredDeg
        if (abs(errorDeg) <= TRIM_DEADBAND_DEG || abs(errorDeg) >= TRIM_WINDOW_DEG) return
        trimDeg = (trimDeg + errorDeg).coerceIn(-TurretConfig.maxTrimDeg, TurretConfig.maxTrimDeg)
        trimJumpedNs = now
    }

    /** [AimMode.ZEROING]: an encoder that hasn't had its first stop yet, for at most [ZERO_TIMEOUT_NS] after Start. */
    private fun zeroing(now: Long): Boolean = encoder != null && !zeroed && (!started || now - startedNs < ZERO_TIMEOUT_NS)

    private fun realAngleDeg(): Double = if (measuredDeg.isNaN()) modelDeg else measuredDeg

    override fun writeHardware() {
        if (!started) {
            startedNs = clock.nanos()
            servos.forEach { (it as? PwmControl)?.pwmRange = RobotConfig.Turret.SERVO_PWM }
        }
        started = true
        if (abs(targetDeg - trimAtDeg) > TRIM_RESET_DEG) {
            trimDeg = 0.0
            trimAtDeg = targetDeg
        }
        servoPosition = (TurretConfig.forwardPosition + (targetDeg + trimDeg) / TurretConfig.degPerPosition).coerceIn(servoPositions)
        if (servoPower != appliedServoPower) {
            servos.forEachIndexed { i, servo ->
                val pwm = servo as? PwmControl
                if (powers(i)) pwm?.setPwmEnable() else pwm?.setPwmDisable()
            }
            appliedServoPower = servoPower
        }
        servos.forEachIndexed { i, servo -> if (powers(i)) servo.position = servoPosition }
    }

    private fun powers(index: Int): Boolean = when (servoPower) {
        "left" -> index == 0
        "right" -> index == 1
        else -> true
    }

    /**
     * Aims the turret until interrupted ([aimMode]). The camera wins: while
     * [goal] is in view the turret points at it and the stick is ignored
     * unless [override] is held. With no goal (or [override]), a [manual]
     * stick (-1..1, CCW positive) past [TurretConfig.manualDeadband] turns it
     * at up to [TurretConfig.manualDegPerS]; with neither it holds its field
     * direction, unless [odometryGoal] (degrees CCW from the robot's front;
     * NaN for none) says where the goal is: then it points there. While
     * [remember] holds, a goal that leaves the view comes first for
     * [TurretConfig.rememberMs]: its last frame, moved along with the robot's
     * driving and turning (`REMEMBERED`), until the stick turns the turret or
     * [robotVelocity] is lost. At the end
     * of its reach (with [leadDeg]) it swings 360° back and carries on.
     * Given [preferredDeg] (an auto's next shot angle; NaN for none), of the
     * angles that point the same way it takes the one nearest it, so the
     * turret never winds a turn away from where it will shoot.
     *
     * [goal] gets the camera's yaw when the image was taken ([angleDeg]
     * + robot heading, degrees CCW), for `GoalLock`. [captureNanos] is when the camera took the current frame's image
     * (`LimelightSubsystem.captureNanos`, `System.nanoTime`); [robotHeading]
     * is the robot's heading, radians CCW (`drive.pose.heading`). The image is
     * about 125 ms old when it is used, so its turn (`GoalSighting.yawDeg`,
     * not `tx`) is applied to where the
     * turret ([angleDeg]) and robot were then, not now, so the servos' delay
     * can't make it overshoot, and the robot's turn and driving since are taken
     * off. The target jumps straight to
     * the goal and ignores errors under [TurretConfig.cameraDeadbandDeg].
     *
     * [robotVelocity] is the robot's field velocity, inches/s and radians/s
     * (`drive.liveVelocity`; null means no lead and no driving), for the driving
     * since the image and [leadDeg]: the whole goal
     * motion in `CAMERA` and `REMEMBERED`, the robot's turn only in `HOLD`, none in `MANUAL`.
     */
    fun track(
        goal: (cameraYawDeg: Double) -> GoalSighting?,
        captureNanos: () -> Long,
        robotHeading: () -> Double,
        robotVelocity: () -> Velocity?,
        manual: () -> Double = { 0.0 },
        override: () -> Boolean = { false },
        odometryGoal: () -> Double = { Double.NaN },
        preferredDeg: () -> Double = { Double.NaN },
        remember: () -> Boolean = { false },
    ): Command = logged(
        "Turret track",
        infinite {
            val now = clock.nanos()
            preferDeg = preferredDeg()
            val dt = lastLoopNs?.let { (now - it) / 1e9 } ?: 0.0
            if (lastLoopNs == null) modelDeg = targetDeg
            lastLoopNs = now
            val sweptBeforeDeg = sweptDeg()
            val turnedDeg = updateHeading(robotHeading())
            val velocity = robotVelocity()
            addDriving(velocity, dt)
            modelServos(now, dt)
            angleDeg = realAngleDeg()
            history.add(AimHistory.Sample(now, headingDeg, targetDeg, angleDeg, axisX, axisY))
            if (zeroing(now)) {
                aimMode = AimMode.ZEROING
                aimDeg = 0.0
                leadDeg = 0.0
                targetDeg = withinTravel(0.0)
                goalTxDeg = Double.NaN
                goalCentred = false
                goalDistanceIn = Double.NaN
                goalHeightIn = Double.NaN
                goalAngleDeg = Double.NaN
                aimErrorDeg = Double.NaN
                offAimDeg = Double.NaN
                onTargetSinceNs = null
                onTarget = false
                return@infinite
            }

            val captureNs = captureNanos()
            val cameraYawDeg = history.at(captureNs)?.let { it.angleDeg + it.headingDeg } ?: Double.NaN
            val sighting = goal(cameraYawDeg)?.takeIf { it.yawDeg.isFinite() }
            goalTxDeg = sighting?.txDeg ?: Double.NaN
            goalCentred = sighting?.centred ?: false
            goalHeightIn = sighting?.heightIn ?: Double.NaN
            val stick = manual().takeIf { it.isFinite() } ?: 0.0
            val steering = abs(stick) > TurretConfig.manualDeadband && (sighting == null || override())
            val odometryDeg = odometryGoal()

            aimMode = when {
                steering -> AimMode.MANUAL
                sighting != null -> AimMode.CAMERA
                remember() && velocity != null && remembered(now) -> AimMode.REMEMBERED
                odometryDeg.isFinite() -> AimMode.ODOMETRY
                else -> AimMode.HOLD
            }
            when (aimMode) {
                AimMode.MANUAL -> {
                    aimAround(aimDeg + stick.coerceIn(-1.0, 1.0).curve(TurretConfig.manualExponent) * TurretConfig.manualDegPerS * dt)
                }
                AimMode.CAMERA -> {
                    aimAround(aimDeg - turnedDeg + sweptDeg() - sweptBeforeDeg)
                    correctFromCamera(sighting!!, captureNs)
                }
                AimMode.REMEMBERED -> aimAround(goalNowDeg())
                AimMode.ODOMETRY -> aimAround(odometryDeg + 360.0 * Math.round((aimDeg - odometryDeg) / 360.0))
                else -> aimAround(aimDeg - turnedDeg)
            }
            if (aimMode != AimMode.CAMERA) {
                if (aimMode != AimMode.REMEMBERED) frameGoalDeg = Double.NaN
                lastFieldGoalDeg = Double.NaN
                goalRateDegPerS = 0.0
            }
            goalAngleDeg = goalNowDeg()
            goalDistanceIn = distanceNowIn().takeIf { it.isFinite() } ?: sighting?.distanceIn ?: Double.NaN
            leadDeg = leadFor(velocity)
            if (swingAround(aimDeg + leadDeg)) goalAngleDeg = goalNowDeg()
            if (aimMode == AimMode.ODOMETRY) goalAngleDeg = aimDeg
            aimErrorDeg = goalAngleDeg - angleDeg
            offAimDeg = if (aimErrorDeg.isNaN()) aimDeg - angleDeg else aimErrorDeg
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

    /**
     * The odometry heading was just set [jumpRad] higher (CCW) without the
     * robot turning. Call it along with the reset, so [track] doesn't take the
     * jump for a turn.
     */
    fun headingReset(jumpRad: Double) {
        if (jumpRad.isFinite()) lastRawHeadingRad += jumpRad
    }

    /** Call after changing the calibration (Turret Test): the encoder is read afresh. */
    fun recalibrated() {
        stopErrorDeg = Double.NaN
        measuredDeg = Double.NaN
        stopChecked = false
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
     * A new frame ([captureNs]) places the goal where the turret ([angleDeg]) and
     * the robot pointed when its image was taken, less the robot's turn and
     * driving since. The aim jumps there.
     */
    private fun correctFromCamera(sighting: GoalSighting, captureNs: Long) {
        if (captureNs == frameCaptureNs) return
        val sinceLastS = ((captureNs - frameCaptureNs) / 1e9).coerceIn(0.0, 0.1)
        frameCaptureNs = captureNs
        val then = history.at(captureNs)
        frameGoalDeg = (then?.angleDeg ?: angleDeg) - sighting.yawDeg
        frameHeadingDeg = then?.headingDeg ?: headingDeg
        frameDistanceIn = sighting.distanceIn ?: Double.NaN
        frameAxisX = then?.axisX ?: axisX
        frameAxisY = then?.axisY ?: axisY
        updateGoalRate(frameGoalDeg + frameHeadingDeg, sinceLastS)
        // Early in a swing the turret still sees the goal a whole turn from the aim.
        val errorDeg = wrap180(goalNowDeg() - aimDeg)
        frameGoalDeg += aimDeg + errorDeg - goalNowDeg()
        val goalStill = abs(goalRateDegPerS) < TurretConfig.goalStillDegPerS
        if (goalStill && abs(errorDeg) < TurretConfig.cameraDeadbandDeg) return
        aimAround(aimDeg + errorDeg)
    }

    /** The last frame's goal, degrees CCW from the robot's front as it is now. */
    private fun goalNowDeg(): Double = frameGoalDeg - (headingDeg - frameHeadingDeg) + sweptDeg()

    /** The last frame's goal is recent enough, with a distance to move it by, to aim at without seeing it. */
    private fun remembered(now: Long): Boolean =
        frameGoalDeg.isFinite() && frameDistanceIn >= MIN_LEAD_DISTANCE_IN && now - frameCaptureNs <= TurretConfig.rememberMs * 1e6

    /** How far the driving since the last frame's image has swept the goal, degrees CCW; 0 without a distance. */
    private fun sweptDeg(): Double {
        if (!frameGoalDeg.isFinite() || !(frameDistanceIn >= MIN_LEAD_DISTANCE_IN)) return 0.0
        val (x, y) = goalFromAxis()
        return wrap180(Math.toDegrees(atan2(y, x)) - frameGoalDeg - frameHeadingDeg)
    }

    /** How far the last frame's goal is from the turret axis now, inches; NaN without one. */
    private fun distanceNowIn(): Double {
        val (x, y) = goalFromAxis()
        return hypot(x, y)
    }

    /** The last frame's goal from the turret axis as it is now, inches, in the [headingDeg] frame. */
    private fun goalFromAxis(): Pair<Double, Double> {
        val thenRad = Math.toRadians(frameGoalDeg + frameHeadingDeg)
        return frameDistanceIn * cos(thenRad) - (axisX - frameAxisX) to frameDistanceIn * sin(thenRad) - (axisY - frameAxisY)
    }

    /** Adds [dt] seconds of driving at [field] to [axisX] and [axisY]. */
    private fun addDriving(field: Velocity?, dt: Double) {
        if (field == null || !field.vx.isFinite() || !field.vy.isFinite() || !field.omega.isFinite() || !lastRawHeadingRad.isFinite()) return
        val robot = field.toTwist(lastRawHeadingRad)
        val axisLeft = robot.vy + field.omega * RobotConfig.Turret.AXIS_FORWARD_IN
        val headingRad = Math.toRadians(headingDeg)
        axisX += (robot.vx * cos(headingRad) - axisLeft * sin(headingRad)) * dt
        axisY += (robot.vx * sin(headingRad) + axisLeft * cos(headingRad)) * dt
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
        if ((aimMode == AimMode.CAMERA || aimMode == AimMode.REMEMBERED) && lastRawHeadingRad.isFinite() && goalAngleDeg.isFinite() && goalDistanceIn.isFinite() && goalDistanceIn >= MIN_LEAD_DISTANCE_IN) {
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
        val turn = swingFor(deg)
        frameGoalDeg += turn
        aimAt(deg + turn)
    }

    /** Swings the aim a whole turn if the led target [deg] is past the reach, so the turret doesn't wait at the end for the goal; true if it did. */
    private fun swingAround(deg: Double): Boolean {
        val turn = swingFor(deg)
        if (turn == 0.0) return false
        frameGoalDeg += turn
        aimAt(aimDeg + turn)
        return true
    }

    /**
     * The whole turn that brings [deg] back inside the reach (or, with
     * [preferDeg], nearest it by over [PREFER_HYSTERESIS_DEG]), or 0 if none
     * is needed, none is in reach, or the turret is jammed.
     */
    private fun swingFor(deg: Double): Double {
        val reach = reachDeg()
        if (preferDeg.isFinite() && !encoderFault && deg in reach) {
            val best = listOf(-720.0, -360.0, 360.0, 720.0).filter { deg + it in reach }
                .minByOrNull { abs(deg + it - preferDeg) } ?: return 0.0
            return if (abs(deg - preferDeg) - abs(deg + best - preferDeg) > PREFER_HYSTERESIS_DEG) best else 0.0
        }
        val turn = if (deg > reach.endInclusive) -360.0 else if (deg < reach.start) 360.0 else 0.0
        return if (turn != 0.0 && !encoderFault && deg + turn in reach) turn else 0.0
    }

    private var preferDeg = Double.NaN

    private fun withinTravel(deg: Double): Double = deg.coerceIn(reachDeg())

    /** The angles the turret can really reach, degrees CCW: the travel limit, or less where the servos reach [RobotConfig.Turret.SERVO_POSITIONS]. */
    fun reachDeg(): ClosedFloatingPointRange<Double> {
        val positions = servoPositions
        val atZero = (positions.start - TurretConfig.forwardPosition) * TurretConfig.degPerPosition
        val atOne = (positions.endInclusive - TurretConfig.forwardPosition) * TurretConfig.degPerPosition
        val travel = travel()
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
        offAimDeg = Double.NaN
        goalCentred = false
        goalDistanceIn = Double.NaN
        goalHeightIn = Double.NaN
        onTarget = false
        onTargetSinceNs = null
    }

    override fun health(): String = when {
        encoderFault -> "FAULT: turret not following, possible jam (or encoder unplugged)"
        encoder == null -> "no encoder, aiming by the servo model"
        abs(stopErrorDeg) > CONFIRM_DEG -> String.format(Locale.US, "turret stopped %.1f° off its command (servo or encoder slipped?)", stopErrorDeg)
        onTarget -> "on target"
        goalTxDeg.isFinite() -> String.format(Locale.US, "tracking, tx %.1f°", goalTxDeg)
        else -> "no goal"
    }

    /** The automatic channels, plus the [TurretConfig] calibration in use. */
    override fun logState(log: StateLog) {
        AutomaticStateLog.record(this, log)
        log.put("config/forwardPosition", TurretConfig.forwardPosition)
        log.put("config/degPerPosition", TurretConfig.degPerPosition)
        log.put("config/maxTurretDegPerS", TurretConfig.maxTurretDegPerS)
        log.put("config/servoLagMs", TurretConfig.servoLagMs)
        log.put("config/cameraDeadbandDeg", TurretConfig.cameraDeadbandDeg)
        log.put("config/goalStillDegPerS", TurretConfig.goalStillDegPerS)
        log.put("config/leadEnabled", TurretConfig.leadEnabled)
        log.put("config/leadMs", TurretConfig.leadMs)
        log.put("config/maxLeadDeg", TurretConfig.maxLeadDeg)
        log.put("config/encoderReversed", TurretConfig.encoderReversed)
        log.put("config/trimEnabled", TurretConfig.trimEnabled)
        log.put("config/maxTrimDeg", TurretConfig.maxTrimDeg)
        log.put("config/encoderFullScaleVolts", RobotConfig.Turret.ENCODER_FULL_SCALE_VOLTS)
    }

    override fun onCommandFault() {
        makeSafe()
    }

    override fun stop() {
        makeSafe()
    }

    private companion object {
        /** A turn toward the preferred angle must bring the aim this much nearer, so a goal near the halfway point doesn't flip it back and forth. */
        const val PREFER_HYSTERESIS_DEG = 40.0

        /** Time constant smoothing [goalRateDegPerS]: frames are ~11 ms apart and the goal angle jitters ~0.2°. */
        const val RATE_SMOOTHING_S = 0.15

        /** Closer than this the goal distance is a misread: only the robot's turn is led. */
        const val MIN_LEAD_DISTANCE_IN = 12.0

        /** The turret counts as still once it has stayed within [STILL_DEG] for [STILL_NS]. */
        const val STILL_DEG = 0.5
        const val STILL_NS = 250_000_000L

        /** The servos start up to about 0.23 s after a new command: a stop counts once the command has held this long. */
        const val COMMAND_HOLD_NS = 300_000_000L

        /** How far the command may wander, degrees, for a still turret to anchor a missing [measuredDeg]. */
        const val ANCHOR_BAND_DEG = 5.0

        /** No stop counts this soon after Start: the servos get their first command then. */
        const val FIRST_STOP_NS = 1_000_000_000L

        /** [AimMode.ZEROING] gives up this long after Start (a turret that never holds still) and tracks on the servo model. From the far end the front is about 1.9 s away. */
        const val ZERO_TIMEOUT_NS = 3_000_000_000L

        /** A stop further than this from the command, degrees, is reported in Health. The servos' deadband is about 1.3°. */
        const val CONFIRM_DEG = 3.0

        /** Half an encoder turn is 61° of turret: at about 400°/s, reads further apart than this may have missed one. */
        const val MAX_READ_GAP_NS = 100_000_000L

        /** Further than this from the target, degrees, for [FAULT_NS] with the encoder still: [encoderFault], until the encoder moves [FAULT_CLEAR_DEG] of turret. */
        const val FAULT_DEG = 30.0

        /**
         * [updateTrim]: how long the turret must hold still before a jump. After
         * 100 ms it turned under 0.5° more on its own in 90% of the Dec 19–20 stops.
         */
        const val TRIM_STILL_NS = 100_000_000L

        /** [updateTrim]: errors this small are left alone (the encoder reads to about 0.1°, the servos land within about 0.5°). */
        const val TRIM_DEADBAND_DEG = 0.5

        /** [updateTrim]: errors this big are a move still to come or a jam, not a shortfall. */
        const val TRIM_WINDOW_DEG = 20.0

        /** [updateTrim]: targets this close together count as steady, wider than camera jitter (about ±0.3°). */
        const val TRIM_STEADY_DEG = 2.0

        /** [updateTrim]: a target this far from where the trim was learned starts it over. */
        const val TRIM_RESET_DEG = 20.0
        const val FAULT_NS = 500_000_000L
        const val FAULT_CLEAR_DEG = 5.0

        /** Slack on top of the fastest a read can move, degrees, and how many reads in a row may be skipped before one is believed. */
        const val GLITCH_SLACK_DEG = 5.0
        const val MAX_SKIPPED_READS = 2

        /** A [measuredDeg] this far past the reach, degrees, is impossible: the encoder lost count. */
        const val OUT_OF_REACH_DEG = 15.0

        fun wrap180(deg: Double): Double = (deg + 180.0).mod(360.0) - 180.0
    }
}

/**
 * The robot heading, turret target, turret angle and turret axis position of the last
 * [SPAN_NANOS], so a camera frame can be read against where things were
 * when its image was taken, and the servo model can look up old targets.
 */
private class AimHistory {
    data class Sample(val nanos: Long, val headingDeg: Double, val targetDeg: Double, val angleDeg: Double, val axisX: Double, val axisY: Double)

    private val samples = ArrayDeque<Sample>()

    fun add(sample: Sample) {
        samples.addLast(sample)
        while (samples.size > 2 && sample.nanos - samples[1].nanos > SPAN_NANOS) samples.removeFirst()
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
        return Sample(
            nanos,
            lerp(a.headingDeg, b.headingDeg),
            lerp(a.targetDeg, b.targetDeg),
            lerp(a.angleDeg, b.angleDeg),
            lerp(a.axisX, b.axisX),
            lerp(a.axisY, b.axisY),
        )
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
    /**
     * Servo position (0..1) that points the turret at the robot's front: the
     * higher-torque servos are meshed at 0.5 facing front (Servo Zeroer,
     * 2026-12-19); confirm with Touchpad in Turret Test.
     */
    @JvmField var forwardPosition = 0.5

    /**
     * How far the turret may turn each way from the robot's front, degrees
     * CCW; aiming stops at these, or sooner where the servos run out of
     * range ([TurretSubsystem.reachDeg]). The hard stops, measured by hand in
     * Turret Limits (2026-12-19), are −247° and +381°; these are 5° inside
     * them. The servos' safe positions ([RobotConfig.Turret.SERVO_POSITIONS])
     * may stop it sooner.
     */
    @JvmField var minDeg = -242.0
    @JvmField var maxDeg = 376.0

    /**
     * Turret degrees per 1.0 of servo position; negative if a higher position
     * turns the turret clockwise. goBILDA 5-turn servos at
     * [RobotConfig.Turret.SERVO_PWM]: 694, from where the turret settled across
     * the Dec 19–20 logs. Measured with the encoder, so it changes with
     * [RobotConfig.Turret.ENCODER_TURNS_PER_TURRET_TURN] (661 at 60 teeth).
     */
    @JvmField var degPerPosition = 694.0

    /** How fast the turret really turns, degrees/second, for [TurretSubsystem.angleDeg]'s model: 257–271 peak, 241 fits 10–180° steps (log 185750). */
    @JvmField var maxTurretDegPerS = 241.0

    /**
     * How far the turret runs behind a new position, ms, for the same model: the
     * servos start about 85–105 ms late and then speed up and slow down gradually.
     * Too low and it overshoots and swings; too high and it's slow.
     */
    @JvmField var servoLagMs = 150.0

    /** While the goal is still, camera errors smaller than this aren't corrected, degrees: stops jitter. */
    @JvmField var cameraDeadbandDeg = 1.0

    /** The goal counts as still below this speed, degrees/s: only then are errors under [cameraDeadbandDeg] left alone. */
    @JvmField var goalStillDegPerS = 4.0

    /** Send the servos ahead of a moving goal ([leadMs]); off, the turret trails it. */
    @JvmField var leadEnabled = true

    /** How far behind a moving goal the turret runs, ms: raise it if it still trails in a steady turn, lower it if it runs ahead. Tuned 2026-12-16: no trail up to 200°/s. */
    @JvmField var leadMs = 210.0

    /** The lead's limit each way, degrees: 60° at 210 ms is a goal moving 286°/s, about the turret's top speed; it trails one that moves faster. */
    @JvmField var maxLeadDeg = 60.0

    /** Aim error that counts as on target, degrees: tight, so a burst waits for the turret on the CELL's centre (5° fed the first auto shot at its edge). */
    @JvmField var onTargetDeg = 2.0

    /** How long the error must stay inside [onTargetDeg], ms: longer than a swing through it (206 ms, Blue Auto 2026-12-20). */
    @JvmField var onTargetMs = 300.0

    /** Further than this off its aim, degrees, the aperture stays shut, even for an override ([TurretSubsystem.nearAim]). */
    @JvmField var maxShotOffDeg = 15.0

    /** How long a goal out of view is remembered, ms: the longest the tags were out of view on Dec 20 was 6.6 s. */
    @JvmField var rememberMs = 8000.0

    /** Turret speed at full operator stick, degrees/second. */
    @JvmField var manualDegPerS = 230.0

    /** Operator stick curve: 1 linear, 2 squared (fine control near centre), 3 cubic. */
    @JvmField var manualExponent = 2.0

    /** Operator stick below this leaves the turret to the camera. */
    @JvmField var manualDeadband = 0.1

    /** Set if turning the turret CCW (dpad down, 90° left) makes the measured angle go negative. */
    @JvmField var encoderReversed = false

    /** Correct the servo command until the encoder reads the target ([TurretSubsystem.trimDeg]); off, the servos are trusted to land. */
    @JvmField var trimEnabled = true

    /** The trim's limit each way, degrees: the 2026-12-19 drag left it up to 11° short. */
    @JvmField var maxTrimDeg = 15.0

}
