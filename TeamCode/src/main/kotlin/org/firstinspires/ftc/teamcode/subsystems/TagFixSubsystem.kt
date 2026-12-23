package org.firstinspires.ftc.teamcode.subsystems

import kotlin.math.abs
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.Events
import org.firstinspires.ftc.teamcode.vision.TagFix
import org.firstinspires.ftc.teamcode.vision.TagFixConfig

/**
 * Corrects the odometry's x/y from the HIVE tags ([TagFix]), so the turret can
 * aim by odometry when the camera can't see the goal. The first fix places the
 * robot; after that the odometry is trusted, and a fix is only taken where it is
 * [TagFixConfig.offByIn] or more off (a hit, wheel slip, a bad first fix).
 * Taking every frame's fix kept the pose hopping: each spot on the field gives
 * a slightly different answer.
 *
 * A fix is taken only while the localizer is ready, the heading is known
 * ([headingKnown]: not the park guess), the turret encoder is healthy and zeroed
 * and the robot and turret have been still for [PARKED_NS], longer than the
 * image is old. It takes [SNAP_FRAMES] new frames in a row that agree (a
 * rejected, blocked or stale frame starts the count again) and writes x/y
 * only, in one jump. Frames are skipped until the odometry reads the write back
 * (or [READBACK_MS] passes), so a stale read isn't corrected twice. Logs
 * the raised and lowered fixes and how far each is from
 * the odometry whether or not it corrects.
 */
class TagFixSubsystem(
    private val limelight: LimelightSubsystem,
    private val turret: TurretSubsystem,
    private val drive: MecanumDriveSubsystem,
    private val localizer: LocalizerSubsystem,
    private val clock: Clock,
    private val headingKnown: () -> Boolean,
) : SubsystemBase("TagFix") {

    /** What the latest frame did, or why it didn't correct. */
    var status = "no frame"
        private set

    /** The latest fix, from raised CELLs (or lowered, with [TagFixConfig.useLowered]); NaN without one. */
    var x = Double.NaN
        private set
    var y = Double.NaN
        private set
    var tags = 0
        private set
    var spreadIn = Double.NaN
        private set

    /** The latest fix's distance from the odometry pose, inches. */
    var residualIn = Double.NaN
        private set

    /** The same for the lowered CELLs' fix, used or not. */
    var loweredResidualIn = Double.NaN
        private set

    /** How far CCW of the truth heading + turret angle read, from the rows in view (not corrected). */
    var headingErrorDeg = Double.NaN
        private set

    var snapped = false
        private set

    /** A write hasn't read back yet: the pose may be about to move. */
    val settling: Boolean get() = written != null

    /** x/y writes this run. */
    var writes = 0
        private set

    private var lastFrameNanos = 0L
    private var parkedTurretDeg = Double.NaN
    private var parkedSinceNs = 0L
    private var candidate: TagFix.FieldPoint? = null
    private var agreeing = 0
    private var lastWriteNs = 0L
    private var toWrite: TagFix.FieldPoint? = null
    private var written: TagFix.FieldPoint? = null

    override fun periodic() {
        val now = clock.nanos()
        val turretDeg = turret.angleDeg
        if (moving() || !(abs(turretDeg - parkedTurretDeg) <= TURRET_STILL_DEG)) {
            parkedTurretDeg = turretDeg
            parkedSinceNs = now
        }

        val frame = limelight.frameNanos
        if (frame == 0L) {
            restartAgreement()
            return
        }
        if (frame == lastFrameNanos) return
        lastFrameNanos = frame
        val pose = drive.pose
        written?.let {
            if (hypot(pose.x() - it.x, pose.y() - it.y) > READBACK_IN && now - lastWriteNs < READBACK_MS * 1e6) {
                status = "waiting for the write"
                return
            }
            written = null
        }
        val raised = TagFix.estimate(limelight.tags, pose.heading(), turretDeg, raised = true)
        val lowered = TagFix.estimate(limelight.tags, pose.heading(), turretDeg, raised = false)
        loweredResidualIn = (lowered as? TagFix.Result.Fix)?.let { hypot(it.x - pose.x(), it.y - pose.y()) } ?: Double.NaN
        val fix = raised as? TagFix.Result.Fix ?: (lowered as? TagFix.Result.Fix)?.takeIf { TagFixConfig.useLowered }
        x = fix?.x ?: Double.NaN
        y = fix?.y ?: Double.NaN
        tags = fix?.tags ?: 0
        spreadIn = fix?.spreadIn ?: Double.NaN
        headingErrorDeg = fix?.headingErrorDeg ?: Double.NaN
        residualIn = fix?.let { hypot(it.x - pose.x(), it.y - pose.y()) } ?: Double.NaN
        val stopped = if (fix == null) (raised as TagFix.Result.Rejected).reason else blocked(fix, now)
        if (stopped != null) restartAgreement()
        status = stopped ?: correct(fix!!, pose.x(), pose.y())
    }

    private fun restartAgreement() {
        candidate = null
        agreeing = 0
    }

    /** Driving or turning, or without a velocity to tell. */
    private fun moving(): Boolean {
        val v = drive.liveVelocity ?: return true
        return !(hypot(v.vx, v.vy) <= MAX_SPEED_IN_PER_S && abs(Math.toDegrees(v.omega)) <= MAX_TURN_DEG_PER_S)
    }

    private fun blocked(fix: TagFix.Result.Fix, now: Long): String? {
        val field = 0.0..RobotConfig.Field.LENGTH_INCHES
        return when {
            !TagFixConfig.enabled -> "off"
            !localizer.ready -> "localizer not ready"
            !headingKnown() -> "press Triangle first"
            turret.encoderFault -> "turret encoder fault"
            turret.aimMode == AimMode.ZEROING -> "turret zeroing"
            now - parkedSinceNs < PARKED_NS -> "not parked"
            fix.x !in field || fix.y !in field -> "off the field"
            else -> null
        }
    }

    private fun correct(fix: TagFix.Result.Fix, poseX: Double, poseY: Double): String {
        val c = candidate
        if (c == null || hypot(fix.x - c.x, fix.y - c.y) > SNAP_AGREE_IN) {
            candidate = TagFix.FieldPoint(fix.x, fix.y)
            agreeing = 0
        }
        agreeing++
        if (snapped && residualIn < TagFixConfig.offByIn) return "trusting odometry"
        if (agreeing < SNAP_FRAMES) return "agreeing $agreeing/$SNAP_FRAMES"
        snapped = true
        toWrite = TagFix.FieldPoint(fix.x, fix.y)
        restartAgreement()
        Events.record("TAG FIX: snapped (%.1f, %.1f) to (%.1f, %.1f)".format(poseX, poseY, fix.x, fix.y))
        return "snapped"
    }

    override fun writeHardware() {
        val target = toWrite ?: return
        toWrite = null
        localizer.setXY(target.x, target.y)
        written = target
        lastWriteNs = clock.nanos()
        writes++
    }

    override fun health(): String = status

    private companion object {
        const val MAX_SPEED_IN_PER_S = 2.0
        const val MAX_TURN_DEG_PER_S = 10.0
        const val TURRET_STILL_DEG = 1.5
        const val PARKED_NS = 300_000_000L
        const val SNAP_FRAMES = 5
        const val SNAP_AGREE_IN = 3.0
        const val READBACK_IN = 1.0
        const val READBACK_MS = 200.0
    }
}
