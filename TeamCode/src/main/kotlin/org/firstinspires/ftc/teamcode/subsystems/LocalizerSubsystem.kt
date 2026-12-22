package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus
import com.qualcomm.robotcore.hardware.HardwareMap
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.hypot
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.core.logging.StateLog

/**
 * The robot's pose, read from the Pinpoint through Pedro's [Follower], plus
 * the checks that make it trustworthy in a match.
 *
 * **Start pose written every run.** [init] writes [startingPose] to the
 * Pinpoint: an auto passes its field start pose, teleop passes auto's final
 * pose from [PoseHandoff] or else the park pose. The device can still report a
 * sample from before the write, so [ready] stays false until a read confirms
 * the pose (it is written again during init, and gives up after 5 s). The IMU
 * is never recalibrated.
 *
 * **Handoff.** With [handoffAlliance] set (autos), [stop] saves the final pose
 * to [PoseHandoff] for the next teleop, if the localizer stayed healthy and
 * the robot had all but stopped: nothing reads the odometry between the two
 * op-modes, so whatever the robot coasts after [stop] is lost.
 *
 * **Watchdog**, two kinds of trip, each latched and reported once:
 *  - [fault]: the pose can't be driven on (non-finite, frozen while a path is
 *    followed, unreadable). Calls [onFault] and ends the checks. Teleop falls
 *    back to robot-centric sticks; an auto cancels its routine and parks.
 *  - [statusFault]: the Pinpoint reported a problem (bad status, start pose
 *    never confirmed) but the pose is still live, so the pose checks go on.
 *    Calls [onStatusFault]. Teleop treats it like [onFault]; autos pass `{}`
 *    and keep driving.
 */
class LocalizerSubsystem(
    private val follower: Follower,
    private val clock: Clock = Clock.SYSTEM,
    private val isFollowing: () -> Boolean = { false },
    /** The pose can't be driven on. */
    private val onFault: () -> Unit,
    /** The Pinpoint reported a problem but the pose is still live. */
    private val onStatusFault: () -> Unit,
    /** Pose written at every init. Autonomous passes its field start pose. */
    val startingPose: Pose = Pose.zero(),
    /** Where [startingPose] came from; teleop sets it, an auto keeps [PoseSource.START]. */
    val poseSource: PoseSource = PoseSource.START,
    /** Autos pass their alliance: [stop] then hands a healthy final pose to the next teleop. */
    private val handoffAlliance: Alliance? = null,
) : SubsystemBase("Localizer") {

    enum class PoseSource {
        /** The op-mode's own start pose (an auto, or a diagnostic). */
        START,

        /** Auto's final pose, through [PoseHandoff]. */
        AUTO,

        /** No usable handoff: the alliance park pose, a guess. */
        ASSUMED_PARK,
    }

    /** Latched pose fault, or null while healthy. Cleared only by re-init. */
    var fault: String? = null
        private set

    /** Latched Pinpoint problem with the pose still live, or null. Cleared only by re-init. */
    var statusFault: String? = null
        private set

    private var rawPinpoint: GoBildaPinpointDriver? = null
    private var pinpointReady = false
    private var initStartedNs = 0L
    private var lastStatus: DeviceStatus? = null
    private var startPoseConfirmed = false

    private var badReadsInARow = 0
    private var frozenTicks = 0
    private var lastPose = Pose.zero()
    private var hasLastPose = false

    /** The start pose is confirmed by a read and a real status sample reports READY. */
    val ready: Boolean get() =
        fault == null && statusFault == null && startPoseConfirmed && (rawPinpoint == null || pinpointReady)

    override fun init(hardwareMap: HardwareMap) {
        initStartedNs = clock.nanos()
        // The follower owns the localizer; the raw Pinpoint is resolved
        // separately for the watchdog's device-status check. It may be absent
        // in host tests.
        rawPinpoint = try {
            hardwareMap.tryGet(GoBildaPinpointDriver::class.java, RobotConfig.Localization.PINPOINT)
        } catch (_: Throwable) {
            null
        }
        rawPinpoint?.let(::checkReads)
        startPoseConfirmed = false
        badReadsInARow = 0
        follower.setPose(startingPose)
    }

    /**
     * Has the driver check each read's CRC8. A failed I2C read comes back as
     * all zeros, which it otherwise takes for pose (0, 0, 0) and `NOT_READY`
     * (logs 20261220-134955, 20261220-120903); checked, it keeps the last pose
     * and reports `FAULT_BAD_READ`. Firmware 1 and 2 have no CRC, and the driver throws.
     */
    private fun checkReads(pinpoint: GoBildaPinpointDriver) {
        val firmware = try {
            pinpoint.deviceVersion
        } catch (_: Exception) {
            return
        }
        if (firmware != 1 && firmware != 2) pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC)
    }

    override fun initPeriodic() {
        if (fault != null) return
        try {
            // Reads odometry only; Follower.update would also drive motors.
            follower.localizer.update()
        } catch (t: Exception) {
            trip("odometry init read failed: ${t.message}")
            return
        }
        if (statusFault == null) checkPinpointStatus(initializing = true)
        if (statusFault == null) confirmStartPose()
        if (fault == null && startPoseConfirmed) checkPose()
    }

    override fun periodic() {
        if (fault != null) return
        // Started before a read confirmed the start pose (START pressed right after INIT).
        if (!startPoseConfirmed && statusFault == null) confirmStartPose()
        if (fault != null) return
        if (statusFault == null) checkPinpointStatus(initializing = false)
        checkPose()
    }

    private fun confirmStartPose() {
        val p = pose
        if (!p.isFinite()) {
            // A broken sensor, not a stale sample: never paper over it with a write.
            trip("non-finite pose $p")
            return
        }
        val offBy = p.distance(startingPose)
        if (offBy <= START_POSE_TOLERANCE_INCHES &&
            abs(shortestAngleDelta(p.heading(), startingPose.heading())) <= START_POSE_TOLERANCE_RADIANS
        ) {
            startPoseConfirmed = true
            return
        }
        // Once confirmed, a miss is the robot being moved during init, not a stale sample.
        if (!startPoseConfirmed && clock.nanos() - initStartedNs >= STARTUP_TIMEOUT_NS) {
            tripStatus("start pose not confirmed: Pinpoint still reports $p")
            return
        }
        // A sample from before the reset, or the robot nudged into place: write the start pose again.
        follower.setPose(startingPose)
    }

    private fun checkPose() {
        val p = pose
        if (!p.isFinite()) {
            trip("non-finite pose $p")
            return
        }
        // A live Pinpoint jitters at the float level every read; a pose that
        // stays bit-identical while the follower is commanding motion means
        // the sensor stopped talking. Gated on following so a parked robot
        // can't false-positive.
        if (isFollowing() && hasLastPose &&
            p.x() == lastPose.x() && p.y() == lastPose.y() && p.heading() == lastPose.heading()
        ) {
            frozenTicks++
            if (frozenTicks >= LocalizerConfig.frozenPoseTicks) {
                trip("pose frozen for $frozenTicks ticks while following")
                return
            }
        } else {
            frozenTicks = 0
        }
        lastPose = p
        hasLastPose = true
    }

    /** The driver caches the status from the last bulk read, so this costs no I2C and runs every tick. */
    private fun checkPinpointStatus(initializing: Boolean) {
        val pinpoint = rawPinpoint ?: return
        val now = clock.nanos()
        val status = try {
            pinpoint.deviceStatus
        } catch (t: Exception) {
            tripStatus("Pinpoint status read failed: ${t.message}")
            return
        }
        lastStatus = status
        // The SDK driver flags one corrupt sample this way and keeps the previous
        // value; the next read clears it. Only a run of them is a dead sensor.
        if (status == DeviceStatus.FAULT_BAD_READ) {
            badReadsInARow++
            if (badReadsInARow >= BAD_READS_TO_FAULT) tripStatus("Pinpoint status $status for $badReadsInARow reads in a row")
            return
        }
        badReadsInARow = 0
        when {
            status == DeviceStatus.READY -> pinpointReady = true
            initializing && !pinpointReady &&
                (status == DeviceStatus.NOT_READY || status == DeviceStatus.CALIBRATING) -> {
                if (now - initStartedNs >= STARTUP_TIMEOUT_NS) {
                    tripStatus("Pinpoint startup timed out: $status")
                }
            }
            else -> tripStatus("Pinpoint status $status")
        }
    }

    private fun trip(reason: String) {
        fault = reason
        Events.record("LOCALIZER FAULT: $reason")
        onFault()
    }

    private fun tripStatus(reason: String) {
        statusFault = reason
        Events.record("LOCALIZER FAULT (pose still live): $reason")
        onStatusFault()
    }

    override fun health(): String = fault?.let { "FAULT: $it" } ?: statusFault?.let { "FAULT (pose still live): $it" } ?: when {
        ready && poseSource == PoseSource.ASSUMED_PARK -> "ok, POSE ASSUMED AT PARK (no auto handoff)"
        ready -> "ok"
        !startPoseConfirmed -> "waiting for start pose ${startingPose} (status ${lastStatus ?: "unread"})"
        else -> "waiting for Pinpoint READY (status ${lastStatus ?: "unread"})"
    }

    override fun logState(log: StateLog) {
        log.put("faulted", fault != null || statusFault != null)
        log.put("startPoseConfirmed", startPoseConfirmed)
        log.put("poseSource", poseSource.name)
        (fault ?: statusFault)?.let { log.put("fault", it) }
    }

    /** Hands the final pose to the next teleop when this is an auto and the pose can still be trusted. */
    override fun stop() {
        val alliance = handoffAlliance ?: return
        if (fault != null || statusFault != null || !startPoseConfirmed) return
        val (p, v) = try { pose to follower.velocity() } catch (_: Throwable) { return }
        if (!p.isFinite()) return
        val speed = hypot(v.vx, v.vy)
        val turn = Math.toDegrees(v.omega)
        if (!(speed <= MAX_HANDOFF_IN_PER_S && abs(turn) <= MAX_HANDOFF_DEG_PER_S)) {
            Events.record("NO POSE HANDOFF: auto stopped at %.0f in/s, turning %.0f deg/s".format(speed, turn))
            return
        }
        PoseHandoff.save(p, alliance, clock.nanos())
    }

    /** Field pose: inches, radians. */
    val pose: Pose get() = follower.pose()

    /** Hard-set the field pose (relocalization, e.g. a wall snap). */
    fun setPose(p: Pose) {
        follower.setPose(p)
    }

    /**
     * Move the field x/y, keeping the heading: [setPose] would also write back
     * the heading read this loop and lose any turn since. Read back next loop.
     */
    fun setXY(x: Double, y: Double) {
        val pinpoint = rawPinpoint ?: return follower.setPose(pose.withX(x).withY(y))
        pinpoint.setPosX(x, DistanceUnit.INCH)
        pinpoint.setPosY(y, DistanceUnit.INCH)
    }

    private companion object {
        const val STARTUP_TIMEOUT_NS = 5_000_000_000L

        /** Consecutive FAULT_BAD_READ samples (one per tick) before the Pinpoint is called dead. */
        const val BAD_READS_TO_FAULT = 5

        /** How far (inches) a read may be from the start pose and still confirm it. */
        const val START_POSE_TOLERANCE_INCHES = 0.5

        /** How far (radians, 1°) a read's heading may be from the start pose's and still confirm it. */
        val START_POSE_TOLERANCE_RADIANS = Math.toRadians(1.0)

        /**
         * Faster than either at its end, an auto hands over no pose. In the
         * Dec 19-20 logs parked autos ended at up to 10 in/s and 27°/s, ones
         * stopped mid-drive at 25 in/s or more.
         */
        const val MAX_HANDOFF_IN_PER_S = 15.0
        const val MAX_HANDOFF_DEG_PER_S = 45.0
    }
}

/**
 * Auto's final pose, kept in memory for the next teleop. Only a healthy
 * localizer on a stopped robot saves one ([LocalizerSubsystem.stop]); teleop takes it once, for
 * the same alliance, within [MAX_AGE_NS]. Lost if the Robot Controller app
 * restarts, which is why teleop always has a fallback.
 */
object PoseHandoff {

    /** Auto end to teleop INIT, with room for a slow transition. */
    const val MAX_AGE_NS = 60_000_000_000L

    /** Auto's pose for this teleop, or null with [note] saying why not. */
    class Taken(val pose: Pose?, val note: String)

    private class Saved(val pose: Pose, val alliance: Alliance, val savedNanos: Long)

    private var saved: Saved? = null

    fun save(pose: Pose, alliance: Alliance, nowNanos: Long) {
        saved = Saved(pose, alliance, nowNanos)
    }

    /** Clears the record whatever it holds, so a second teleop never reuses it. */
    fun take(alliance: Alliance, nowNanos: Long): Taken {
        val s = saved
        saved = null
        if (s == null) return Taken(null, "no healthy auto pose saved")
        val ageS = (nowNanos - s.savedNanos) / 1e9
        return when {
            s.alliance != alliance -> Taken(null, "auto was ${s.alliance}")
            nowNanos - s.savedNanos > MAX_AGE_NS -> Taken(null, "auto pose is %.0f s old".format(ageS))
            else -> Taken(s.pose, "from auto, %.0f s old".format(ageS))
        }
    }

    internal fun clear() {
        saved = null
    }
}

/** Localizer tuning, live-editable in Panels; copy values you want to keep into this file. */
@Configurable
object LocalizerConfig {
    /**
     * Ticks of a bit-identical pose while following before the watchdog calls
     * the localizer dead. A live Pinpoint jitters every read. 25 ≈ 0.5 s at 50 Hz.
     */
    @JvmField var frozenPoseTicks = 25
}

/**
 * Shortest signed rotation taking [from] to [to], in (-π, π]. An exact
 * half-turn resolves to +π so a correction never flips direction on noise.
 */
internal fun shortestAngleDelta(from: Double, to: Double): Double {
    val delta = Angle.normalizeSigned(to - from)
    return if (abs(delta + PI) < 1e-12) PI else delta
}

internal fun Pose.isFinite(): Boolean = x().isFinite() && y().isFinite() && heading().isFinite()
