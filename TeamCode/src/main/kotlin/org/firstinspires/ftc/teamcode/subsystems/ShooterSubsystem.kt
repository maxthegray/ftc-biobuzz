package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.infinite
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import java.util.Locale
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Clock
import org.firstinspires.ftc.teamcode.core.SubsystemBase
import org.firstinspires.ftc.teamcode.core.logging.logged

/** One shot: flywheel speed in RPM and hood servo position. */
data class Shot(val rpm: Double, val hood: Double)

/**
 * The flywheel motors ([RobotConfig.Shooter.MOTORS], all at one power) and the
 * hood servo.
 *
 * The flywheel runs its own control: voltage-compensated feedforward plus a
 * proportional correction on the measured RPM, forward power only. [spin]
 * takes a shot each tick; a null shot keeps the previous target. The hood is
 * left where it is when [spin] ends, and unwritten until a shot first sets it.
 * Feeding balls is the transfer's job; wait for [atSpeed] first.
 */
class ShooterSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val batteryVolts: () -> Double = { Double.NaN },
) : SubsystemBase("Shooter") {

    private var motors: List<DcMotorEx> = emptyList()
    private var hoodServo: Servo? = null
    private var lastShot: Shot? = null
    private var inBandSinceNs: Long? = null

    /** Flywheel target RPM; 0 when idle. */
    var targetRpm: Double = 0.0
        private set

    /** Measured flywheel RPM. */
    var rpm: Double = 0.0
        private set

    /** Power written to every flywheel motor. */
    var power: Double = 0.0
        private set

    /** Commanded hood servo position; NaN until a shot first sets it. */
    var hood: Double = Double.NaN
        private set

    /** Measured RPM has stayed within [ShooterConfig.atSpeedRpm] of the target for [ShooterConfig.atSpeedMs]. */
    var atSpeed: Boolean = false
        private set

    init {
        defaultCommand = idle()
    }

    override fun init(hardwareMap: HardwareMap) {
        motors = RobotConfig.Shooter.MOTORS.map { name ->
            hardwareMap.get(DcMotorEx::class.java, name).apply {
                direction = if (name in REVERSED) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
                zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
                mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            }
        }
        hoodServo = hardwareMap.get(Servo::class.java, RobotConfig.Shooter.HOOD_SERVO)
    }

    override fun periodic() {
        val ticksPerSecond = motors.firstOrNull()?.velocity ?: 0.0
        rpm = ticksPerSecond / RobotConfig.Shooter.TICKS_PER_MOTOR_REV * 60.0 * RobotConfig.Shooter.FLYWHEEL_REVS_PER_MOTOR_REV

        val inBand = targetRpm > 0.0 && abs(targetRpm - rpm) <= ShooterConfig.atSpeedRpm
        if (inBand) {
            val since = inBandSinceNs ?: clock.nanos().also { inBandSinceNs = it }
            atSpeed = (clock.nanos() - since) / 1e6 >= ShooterConfig.atSpeedMs
        } else {
            inBandSinceNs = null
            atSpeed = false
        }
    }

    override fun writeHardware() {
        motors.forEach { it.power = power }
        if (hood.isFinite()) hoodServo?.position = hood
    }

    /**
     * Spins the flywheel to the shot [shot] returns each tick, until interrupted.
     * A null shot keeps the previous target, or [ShooterConfig.defaultRpm] and
     * [ShooterConfig.defaultHood] if there has never been one. Ends with the
     * flywheel off and the hood where it was.
     */
    fun spin(shot: () -> Shot?): Command = spinning("Shooter spin", shot)

    /**
     * [spin] at the shot for [distanceIn] (inches to the goal, NaN when not
     * centred), from [ShotModel.shotFor]. A NaN distance keeps the last shot.
     */
    fun forDistance(distanceIn: () -> Double): Command =
        spinning("Shooter for distance") { distanceIn().takeIf { it.isFinite() }?.let(ShotModel::shotFor) }

    private fun spinning(logName: String, shot: () -> Shot?): Command = logged(
        logName,
        infinite {
            shot()?.takeIf { it.rpm.isFinite() && it.hood.isFinite() }?.let { lastShot = it }
            val current = lastShot ?: Shot(ShooterConfig.defaultRpm, ShooterConfig.defaultHood).also { lastShot = it }
            hood = current.hood.coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
            drive(current.rpm.coerceAtLeast(0.0))
        }.requiring(this).setEnd { makeSafe() },
    )

    private fun idle(): Command = logged("Shooter idle", infinite { makeSafe() }.requiring(this).setEnd { makeSafe() })

    private fun drive(target: Double) {
        if (abs(target - targetRpm) > ShooterConfig.atSpeedRpm) {
            inBandSinceNs = null
            atSpeed = false
        }
        targetRpm = target
        if (target <= 0.0) {
            power = 0.0
            return
        }
        val volts = batteryVolts()
        val voltageScale = if (volts.isFinite() && volts > 0.0) ShooterConfig.nominalVolts / volts else 1.0
        val feedforward = (ShooterConfig.kV * target + ShooterConfig.kS) * voltageScale
        power = (feedforward + ShooterConfig.kP * (target - rpm)).coerceIn(0.0, 1.0)
    }

    private fun makeSafe() {
        targetRpm = 0.0
        power = 0.0
    }

    override fun health(): String =
        String.format(Locale.US, "target %.0f rpm, actual %.0f rpm", targetRpm, rpm)

    override fun onCommandFault() = makeSafe()

    override fun stop() {
        makeSafe()
        motors.forEach { it.power = 0.0 }
    }

    private companion object {
        /** Motor names whose positive power spins the flywheel backwards. */
        val REVERSED = emptySet<String>()
    }
}

/** The flywheel is up to speed and the turret is on the middle of the goal, not just on one of its tags: a shot can be fired. */
fun readyToFire(shooter: ShooterSubsystem, turret: TurretSubsystem): Boolean =
    shooter.atSpeed && turret.onTarget && turret.goalCentred

/**
 * Flywheel control and shot defaults, live-editable in Panels. Placeholders
 * until the shooter is built and its gains are measured.
 */
@Configurable
object ShooterConfig {
    /** Feedforward: power per flywheel RPM at [nominalVolts]. */
    @JvmField var kV = 1.0 / 6000.0

    /** Feedforward: power to overcome friction, applied whenever the target is above zero. */
    @JvmField var kS = 0.0

    /** Power per RPM of error. */
    @JvmField var kP = 0.0005

    /** Half-width of the band around the target that counts as up to speed. */
    @JvmField var atSpeedRpm = 100.0

    /** How long the RPM must stay inside the band before [ShooterSubsystem.atSpeed]. */
    @JvmField var atSpeedMs = 100.0

    /** Battery voltage [kV] and [kS] were measured at. */
    @JvmField var nominalVolts = 12.0

    /** Shot used when none has ever been available (no distance yet). */
    @JvmField var defaultRpm = 3000.0
    @JvmField var defaultHood = 0.15
}

/** A measured shot: at [distanceIn] from the goal, spin to [rpm] with the hood at [hood]. */
data class ShotPoint(val distanceIn: Double, val rpm: Double, val hood: Double)

/**
 * Shot for a distance to the HIVE goal, by linear interpolation over [table].
 * The input is `GoalSighting.distanceIn`: horizontal distance from the turret
 * axis to the centre of the raised CELL's opening, inches.
 *
 * [table] is empty until shots at measured distances are recorded; add a
 * [ShotPoint] per measured distance (any order). Outside the table, or with
 * no distance, there is no shot: callers keep the last valid one.
 */
object ShotModel {
    val table: MutableList<ShotPoint> = mutableListOf()

    fun shotFor(distanceIn: Double): Shot? {
        if (!distanceIn.isFinite()) return null
        val points = table.sortedBy { it.distanceIn }
        val first = points.firstOrNull() ?: return null
        if (distanceIn < first.distanceIn || distanceIn > points.last().distanceIn) return null
        val upperIndex = points.indexOfFirst { it.distanceIn >= distanceIn }
        val upper = points[upperIndex]
        val lower = points.getOrElse(upperIndex - 1) { upper }
        val span = upper.distanceIn - lower.distanceIn
        val t = if (span > 0.0) (distanceIn - lower.distanceIn) / span else 0.0
        return Shot(lower.rpm + t * (upper.rpm - lower.rpm), lower.hood + t * (upper.hood - lower.hood))
    }
}
