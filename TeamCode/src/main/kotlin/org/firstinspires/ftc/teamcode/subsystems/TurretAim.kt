package org.firstinspires.ftc.teamcode.subsystems

import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.sign
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.vision.GoalSighting

/** Where [TurretAim] is pointing the turret this loop. */
enum class AimMode {
    /** The camera sees the goal. */
    CAMERA,

    /** The goal just dropped out: keep its last field direction for [TurretConfig.holdMs]. */
    HOLD,

    /** No goal: point at the HIVE pivot from odometry. */
    PIVOT,

    /** No goal and no pose: turret stopped. */
    NONE,
}

/**
 * Turret power once the encoder knows the turret's angle. Everything is a
 * field direction (robot heading + turret angle), so a robot turn between
 * Limelight frames doesn't move the aim:
 *  - a new frame sets the goal's direction from where the camera pointed when
 *    that image was taken (heading + turret angle at its capture time, from
 *    the last second of loops), minus the goal's bearing from the turret axis;
 *  - when the goal drops out, that direction is held for [TurretConfig.holdMs],
 *    then the turret points at the HIVE pivot from odometry, if there is a pose;
 *  - the direction minus the robot's heading is the turret target, wrapped
 *    into the travel limits; a PD on the encoder angle drives it every loop,
 *    plus the robot-turn feedforward and [TurretConfig.kS].
 */
class TurretAim {

    class Input(
        val nowNanos: Long,
        val angleRad: Double,
        val angleRateRadPerS: Double,
        /** Robot heading, rad CCW; 0 when there is no pose (a still robot on the bench). */
        val headingRad: Double,
        val goal: GoalSighting?,
        val frameNanos: Long,
        /** When the frame's image was taken (`LimelightSubsystem.captureNanos`). */
        val captureNanos: Long,
        /** Field direction from the turret axis to the HIVE pivot, or null without a usable pose. */
        val pivotDirectionRad: Double?,
        val robotTurnRateRadPerS: Double,
        /** Turret travel, rad CCW from the robot's front; null when it can spin forever. */
        val travel: ClosedFloatingPointRange<Double>?,
    )

    private val history = ArrayDeque<Pair<Long, Double>>()
    private var lastFrameNanos: Long? = null
    private var goalDirectionRad: Double? = null
    private var lastSeenNanos: Long? = null

    var mode = AimMode.NONE
        private set

    /** Turret angle being driven to, rad; NaN in [AimMode.NONE]. */
    var targetRad = Double.NaN
        private set

    var pTerm = 0.0
        private set
    var dTerm = 0.0
        private set
    var turnTerm = 0.0
        private set
    var kSTerm = 0.0
        private set

    fun update(input: Input): Double {
        val cameraDirection = continuous(input.headingRad + input.angleRad)
        history.addLast(input.nowNanos to cameraDirection)
        while (history.size > 1 && input.nowNanos - history.first().first > HISTORY_NS) history.removeFirst()

        val goal = input.goal?.takeIf { it.txDeg.isFinite() }
        if (goal != null) {
            if (input.frameNanos != lastFrameNanos) {
                goalDirectionRad = directionAt(input.captureNanos) + axisBearingRad(goal)
                lastFrameNanos = input.frameNanos
            }
            lastSeenNanos = input.nowNanos
        } else {
            lastFrameNanos = null
        }
        val held = lastSeenNanos?.let { (input.nowNanos - it) / 1e6 <= TurretConfig.holdMs } ?: false
        val direction = when {
            goal != null -> goalDirectionRad.also { mode = AimMode.CAMERA }
            held -> goalDirectionRad.also { mode = AimMode.HOLD }
            input.pivotDirectionRad != null -> input.pivotDirectionRad.also { mode = AimMode.PIVOT }
            else -> null.also { mode = AimMode.NONE }
        }
        if (direction == null) {
            clearTerms()
            return 0.0
        }

        val desired = direction - input.headingRad
        val target = input.travel?.let { travel ->
            TurretSubsystem.wrapToTravel(desired, input.angleRad, travel.start, travel.endInclusive)
                ?: nearestLimit(desired, travel)
        } ?: (input.angleRad + shortestAngleDelta(input.angleRad, desired))
        targetRad = target

        val errorDeg = Math.toDegrees(target - input.angleRad)
        val turnRateDegPerS = Math.toDegrees(input.robotTurnRateRadPerS).takeIf { it.isFinite() } ?: 0.0
        pTerm = TurretConfig.angleKP * errorDeg
        dTerm = -TurretConfig.angleKD * Math.toDegrees(input.angleRateRadPerS)
        turnTerm = -turnRateDegPerS / TurretConfig.maxTurretDegPerS
        kSTerm = if (abs(errorDeg) > TurretConfig.onTargetDeg) TurretConfig.kS * sign(errorDeg) else 0.0
        return (pTerm + dTerm + turnTerm + kSTerm).coerceIn(-TurretConfig.maxPower, TurretConfig.maxPower)
    }

    fun reset() {
        history.clear()
        lastFrameNanos = null
        goalDirectionRad = null
        lastSeenNanos = null
        mode = AimMode.NONE
        clearTerms()
    }

    private fun clearTerms() {
        targetRad = Double.NaN
        pTerm = 0.0
        dTerm = 0.0
        turnTerm = 0.0
        kSTerm = 0.0
    }

    /** [raw] unwrapped against the previous entry, so interpolation never crosses a ±π seam. */
    private fun continuous(raw: Double): Double {
        val previous = history.lastOrNull()?.second ?: return raw
        return previous + shortestAngleDelta(previous, raw)
    }

    /** Camera field direction at [nanos], interpolated between loops; the nearest end outside the history. */
    private fun directionAt(nanos: Long): Double {
        if (nanos <= history.first().first) return history.first().second
        if (nanos >= history.last().first) return history.last().second
        val after = history.indexOfFirst { it.first >= nanos }
        val (t0, d0) = history[after - 1]
        val (t1, d1) = history[after]
        return d0 + (d1 - d0) * (nanos - t0).toDouble() / (t1 - t0)
    }

    companion object {
        private const val HISTORY_NS = 1_000_000_000L

        /**
         * The goal's bearing from the turret axis, rad CCW. The lens is
         * [RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN] in front of the axis, so
         * the axis sees the goal at a smaller angle than `tx` (positive `tx`
         * is to the right, clockwise). Without a distance this is just `-tx`
         * and the next frames close the rest.
         */
        fun axisBearingRad(goal: GoalSighting): Double {
            val tx = -Math.toRadians(goal.txDeg)
            val r = goal.distanceIn ?: return tx
            val lever = RobotConfig.Turret.LENS_FORWARD_OF_AXIS_IN
            if (!r.isFinite() || r <= lever) return tx
            return tx - asin(lever * sin(tx) / r)
        }

        private fun nearestLimit(desired: Double, travel: ClosedFloatingPointRange<Double>): Double =
            if (abs(shortestAngleDelta(travel.start, desired)) <= abs(shortestAngleDelta(travel.endInclusive, desired))) {
                travel.start
            } else {
                travel.endInclusive
            }
    }
}
