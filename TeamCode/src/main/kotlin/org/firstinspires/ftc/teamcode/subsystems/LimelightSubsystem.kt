package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.hardware.limelightvision.LLResultTypes
import com.qualcomm.hardware.limelightvision.Limelight3A
import kotlin.math.atan2
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.StateLog
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Position
import org.firstinspires.ftc.teamcode.vision.CameraPoint
import org.firstinspires.ftc.teamcode.vision.TagSighting

/**
 * The Limelight 3A on pipeline [PIPELINE]: whether its latest result is fresh,
 * and every AprilTag in it, with its 3D centre when the pipeline has Full 3D on
 * (tag size 82.55 mm). Read-only; which tags are the goal is
 * [org.firstinspires.ftc.teamcode.vision.GoalAim]'s job.
 */
class LimelightSubsystem : SubsystemBase("Limelight") {

    private lateinit var limelight: Limelight3A

    var connected = false
        private set

    /** The latest result is valid and less than [MAX_AGE_MS] old. */
    var fresh = false
        private set

    /** Every AprilTag in the latest fresh result; empty when not [fresh]. */
    var tags: List<TagSighting> = emptyList()
        internal set

    /** When the Control Hub received the latest fresh result (wall clock, ms resolution, in ns); 0 when not [fresh]. A new value means a new frame. */
    var frameNanos = 0L
        internal set

    /** When the camera took the latest fresh frame's image (`System.nanoTime`); 0 when not [fresh]. */
    var captureNanos = 0L
        private set

    /** How old the latest fresh frame's image is: capture and processing latency plus time since it arrived, ms; NaN when not [fresh]. */
    var frameAgeMs = Double.NaN
        private set

    /** Time between the last two new frames, ms; NaN until there are two. */
    var frameIntervalMs = Double.NaN
        private set

    private var lastFrameNanos = 0L

    override fun init(hardwareMap: HardwareMap) {
        limelight = hardwareMap.get(Limelight3A::class.java, RobotConfig.Vision.LIMELIGHT)
        limelight.setPollRateHz(100)
        limelight.pipelineSwitch(PIPELINE)
        limelight.start()
    }

    override fun periodic() {
        connected = limelight.isConnected
        val result = limelight.latestResult?.takeIf { connected && it.isValid && it.staleness < MAX_AGE_MS }
        fresh = result != null
        frameNanos = result?.controlHubTimeStampNanos ?: 0L
        val newFrame = frameNanos != 0L && frameNanos != lastFrameNanos
        if (newFrame) {
            if (lastFrameNanos != 0L) frameIntervalMs = (frameNanos - lastFrameNanos) / 1e6
            lastFrameNanos = frameNanos
        }
        frameAgeMs = result?.let { it.staleness + it.captureLatency + it.targetingLatency } ?: Double.NaN
        captureNanos = when {
            result == null -> 0L
            captureNanos == 0L || newFrame -> System.nanoTime() - (frameAgeMs * 1e6).toLong()
            else -> captureNanos
        }
        tags = result?.fiducialResults?.map {
            TagSighting(it.fiducialId, it.targetXDegrees, it.targetYDegrees, tagCentre(it.targetPoseCameraSpace?.position), diagonalDeg(it))
        } ?: emptyList()
    }

    override fun health(): String = when {
        !connected -> "disconnected"
        !fresh -> "no fresh result"
        else -> "${tags.size} tag(s)"
    }

    override fun logState(log: StateLog) {
        log.put("connected", connected)
        log.put("frameAgeMs", frameAgeMs)
        log.put("frameIntervalMs", frameIntervalMs)
        log.put("tags/id", DoubleArray(tags.size) { tags[it].id.toDouble() })
        log.put("tags/txDegrees", DoubleArray(tags.size) { tags[it].txDeg })
        log.put("tags/tyDegrees", DoubleArray(tags.size) { tags[it].tyDeg })
        log.put("tags/xInches", DoubleArray(tags.size) { tags[it].centre?.x ?: Double.NaN })
        log.put("tags/yInches", DoubleArray(tags.size) { tags[it].centre?.y ?: Double.NaN })
        log.put("tags/zInches", DoubleArray(tags.size) { tags[it].centre?.z ?: Double.NaN })
        log.put("tags/diagonalDeg", DoubleArray(tags.size) { tags[it].diagonalDeg })
    }

    override fun stop() {
        if (::limelight.isInitialized) limelight.stop()
    }

    private companion object {
        const val PIPELINE = 0
        const val MAX_AGE_MS = 100L

        /**
         * A tag centre from the Full 3D solve, in inches. The SDK fills in a
         * zero pose when the pipeline has no 3D data, so zero means none.
         */
        fun tagCentre(position: Position?): CameraPoint? {
            val p = position?.toUnit(DistanceUnit.INCH) ?: return null
            return CameraPoint(p.x, p.y, p.z).takeIf { p.x.isFinite() && p.y.isFinite() && p.z > 0.0 }
        }

        /** Image direction of the tag's corner 0 → corner 2 diagonal, degrees (atan2 of pixel dy, dx; image y down); NaN without corners. */
        fun diagonalDeg(tag: LLResultTypes.FiducialResult): Double {
            val corners = tag.targetCorners ?: return Double.NaN
            if (corners.size < 3 || corners[0].size < 2 || corners[2].size < 2) return Double.NaN
            return Math.toDegrees(atan2(corners[2][1] - corners[0][1], corners[2][0] - corners[0][0]))
        }
    }
}
