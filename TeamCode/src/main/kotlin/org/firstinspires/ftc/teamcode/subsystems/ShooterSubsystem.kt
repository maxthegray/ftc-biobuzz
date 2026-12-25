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
 * The flywheel motor and the hood servo.
 *
 * The flywheel runs its own control: voltage-compensated feedforward plus a
 * proportional correction on the measured RPM, forward power only, and the
 * motor's brake while it is [braking]. [spin] takes a shot each tick; a null
 * shot keeps the previous target. The hood is left where it is when [spin]
 * ends. From start until a shot first sets it, the hood is held at
 * [ShooterConfig.defaultHood].
 * Feeding balls is the transfer's job; wait for [atSpeed] first.
 */
class ShooterSubsystem(
    private val clock: Clock = Clock.SYSTEM,
    private val batteryVolts: () -> Double = { Double.NaN },
) : SubsystemBase("Shooter") {

    private var motor: DcMotorEx? = null
    private var hoodServo: Servo? = null
    private var lastShot: Shot? = null
    private var inBandSinceNs: Long? = null

    /** Flywheel target RPM; 0 when idle. */
    var targetRpm: Double = 0.0
        private set

    /** Measured flywheel RPM. */
    var rpm: Double = 0.0
        private set

    /** Power written to the flywheel motor. */
    var power: Double = 0.0
        private set

    /** Over the target by more than [ShooterConfig.atSpeedRpm], so the motor brakes; otherwise, and when off, it coasts at zero power. */
    var braking: Boolean = false
        private set

    /** Commanded hood servo position; NaN until the first write after start, then [ShooterConfig.defaultHood] until a shot sets it. */
    var hood: Double = Double.NaN
        private set

    /** [rpm] smoothed over [ShooterConfig.rpmSmoothingMs]: it reads in about 43 rpm steps. */
    var smoothedRpm: Double = 0.0
        private set

    /** [smoothedRpm] has stayed within [ShooterConfig.atSpeedRpm] of the target for [ShooterConfig.atSpeedMs]. */
    var atSpeed: Boolean = false
        private set

    private var lastReadNs: Long? = null

    init {
        defaultCommand = idle()
    }

    override fun init(hardwareMap: HardwareMap) {
        motor = hardwareMap.get(DcMotorEx::class.java, RobotConfig.Shooter.MOTOR).apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }
        hoodServo = hardwareMap.get(Servo::class.java, RobotConfig.Shooter.HOOD_SERVO)
    }

    override fun periodic() {
        val ticksPerSecond = (motor?.velocity ?: 0.0) * if (RobotConfig.Shooter.ENCODER_REVERSED) -1.0 else 1.0
        rpm = ticksPerSecond / RobotConfig.Shooter.TICKS_PER_MOTOR_REV * 60.0 * RobotConfig.Shooter.FLYWHEEL_REVS_PER_MOTOR_REV

        val now = clock.nanos()
        val dtMs = lastReadNs?.let { (now - it) / 1e6 } ?: Double.POSITIVE_INFINITY
        lastReadNs = now
        smoothedRpm += (rpm - smoothedRpm) * (dtMs / ShooterConfig.rpmSmoothingMs).coerceIn(0.0, 1.0)
        val inBand = targetRpm > 0.0 && abs(targetRpm - smoothedRpm) <= ShooterConfig.atSpeedRpm
        if (inBand) {
            val since = inBandSinceNs ?: clock.nanos().also { inBandSinceNs = it }
            atSpeed = (clock.nanos() - since) / 1e6 >= ShooterConfig.atSpeedMs
        } else {
            inBandSinceNs = null
            atSpeed = false
        }
    }

    override fun writeHardware() {
        motor?.zeroPowerBehavior = if (braking) DcMotor.ZeroPowerBehavior.BRAKE else DcMotor.ZeroPowerBehavior.FLOAT
        motor?.power = power
        if (hood.isNaN()) hood = ShooterConfig.defaultHood.coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
        hoodServo?.position = hood
    }

    /**
     * Spins the flywheel to the shot [shot] returns each tick, until interrupted.
     * A null shot keeps the previous target, or [ShooterConfig.defaultRpm] and
     * [ShooterConfig.defaultHood] if there has never been one. Ends with the
     * flywheel off and the hood where it was.
     */
    fun spin(shot: () -> Shot?): Command = spinning("Shooter spin", shot = shot)

    /**
     * [spin] at the shot for [distanceIn] (inches to the goal, NaN when not
     * centred), from [shotRpm] and [shotHood]. A NaN distance keeps the last shot.
     */
    fun forDistance(distanceIn: () -> Double): Command =
        spinning("Shooter for distance") { shotFor(distanceIn()) }

    /**
     * [forDistance] between shots, no faster than [ShooterConfig.preSpinMaxRpm].
     * The next shot still starts from the full speed for the last distance.
     */
    fun preSpin(distanceIn: () -> Double): Command =
        spinning("Shooter pre-spin", ShooterConfig::preSpinMaxRpm) { shotFor(distanceIn()) }

    private fun shotFor(distanceIn: Double): Shot? = distanceIn.takeIf { it.isFinite() }?.let { Shot(shotRpm(it), shotHood(it)) }

    private fun spinning(logName: String, maxRpm: () -> Double = { Double.POSITIVE_INFINITY }, shot: () -> Shot?): Command = logged(
        logName,
        infinite {
            shot()?.takeIf { it.rpm.isFinite() && it.hood.isFinite() }?.let { lastShot = it }
            val current = lastShot ?: Shot(ShooterConfig.defaultRpm, ShooterConfig.defaultHood).also { lastShot = it }
            hood = current.hood.coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
            drive(minOf(current.rpm, maxRpm()).coerceAtLeast(0.0))
        }.requiring(this).setEnd { makeSafe() },
    )

    /** Flywheel off, hood at [hood] each tick (clamped to its travel), until interrupted. For testing. */
    fun holdHood(hood: () -> Double): Command = logged(
        "Shooter hold hood",
        infinite {
            makeSafe()
            hood().takeIf { it.isFinite() }?.let { this.hood = it.coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX) }
        }.requiring(this).setEnd { makeSafe() },
    )

    private fun idle(): Command = logged("Shooter idle", infinite { makeSafe() }.requiring(this).setEnd { makeSafe() })

    private fun drive(target: Double) {
        if (abs(target - targetRpm) > ShooterConfig.atSpeedRpm) {
            inBandSinceNs = null
            atSpeed = false
        }
        targetRpm = target
        braking = target > 0.0 && rpm > target && smoothedRpm > target + ShooterConfig.atSpeedRpm
        if (target <= 0.0 || braking) {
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
        braking = false
        power = 0.0
    }

    override fun health(): String =
        String.format(Locale.US, "target %.0f rpm, actual %.0f rpm", targetRpm, rpm)

    override fun onCommandFault() = makeSafe()

    override fun stop() {
        makeSafe()
        motor?.power = 0.0
    }
}

/** The flywheel is up to speed and the turret is on the middle of the goal, not just on one of its tags: a shot can be fired. */
fun readyToFire(shooter: ShooterSubsystem, turret: TurretSubsystem): Boolean = shotBlockers(shooter, turret).isEmpty()

/** What [readyToFire] still waits on, as burst events name it. */
fun shotBlockers(shooter: ShooterSubsystem, turret: TurretSubsystem): List<String> = buildList {
    if (!shooter.atSpeed) add(shooter.offSpeed)
    if (!turret.onTarget) add("turret")
    if (!turret.goalCentred) add(turret.goalMissing)
}

/** Which way a flywheel that isn't [ShooterSubsystem.atSpeed] is off. */
val ShooterSubsystem.offSpeed: String get() = if (smoothedRpm > targetRpm) "flywheel fast" else "flywheel slow"

/** Why the goal isn't [TurretSubsystem.goalCentred]. */
val TurretSubsystem.goalMissing: String get() = if (goalTxDeg.isFinite()) "goal not centred" else "no goal"

/**
 * Flywheel control and shot defaults, live-editable in Panels. Not
 * tuned yet.
 */
@Configurable
object ShooterConfig {
    /** Feedforward: power per flywheel RPM at [nominalVolts]. */
    @JvmField var kV = 1.0 / 6000.0

    /** Feedforward: power to overcome friction, applied whenever the target is above zero. */
    @JvmField var kS = 0.0

    /** Power per RPM of error. */
    @JvmField var kP = 1.0

    /**
     * Half-width of the band around the target that counts as up to speed,
     * against [ShooterSubsystem.smoothedRpm]. 75: the flywheel runs about 35
     * above its target (2026-12-19 teleops), and smoothed it stays within 75.
     */
    @JvmField var atSpeedRpm = 75.0

    /** Time constant smoothing the RPM for [ShooterSubsystem.atSpeed], ms. */
    @JvmField var rpmSmoothingMs = 100.0

    /** How long the RPM must stay inside the band before [ShooterSubsystem.atSpeed]. */
    @JvmField var atSpeedMs = 100.0

    /** Battery voltage [kV] and [kS] were measured at. */
    @JvmField var nominalVolts = 12.0

    /** Shot used when none has ever been available (no distance yet). */
    @JvmField var defaultRpm = 2000.0
    @JvmField var defaultHood = 0.206

    /**
     * The flywheel's speed limit between teleop's shots and while an auto drives to one ([ShooterSubsystem.preSpin]).
     * It gained about 570 rpm a second but coasted down 15-35, so a shot from
     * closer than the last distance waited seconds for it. Set before
     * [ShooterSubsystem.braking], which may make it unnecessary. 2100: 90% of the
     * 2026-12-20 match shots were at 2106 or more.
     */
    @JvmField var preSpinMaxRpm = 2100.0
}

/**
 * Flywheel RPM for a shot from [distanceIn]: horizontal inches from the turret
 * axis to the centre of the raised CELL's opening (`GoalSighting.distanceIn`).
 * Quadratic with the curvature held at 0.1, fitted in Desmos to the RPM
 * measured at feed start of the bursts marked `MADE` (2026-12-16 and 12-19
 * Shot Tuning, 29 points, 26–67 in; RMS 48 rpm). No upper limit: past 67 in
 * isn't measured yet.
 */
fun shotRpm(distanceIn: Double): Double {
    val d = distanceIn.coerceAtLeast(26.0)
    return 0.1 * d * d - 1.193 * d + 2028.1
}

/**
 * Hood servo position for a shot from [distanceIn], as in [shotRpm]: flat
 * ([RobotConfig.Shooter.HOOD_MIN]) from [HOOD_LIFT_IN] out, rising 0.0372 an
 * inch closer in up to 0.204 above flat (reached by 29.5 in). Fitted in Desmos
 * to the `MADE` bursts: 0.164 above flat scored at 30.6 in, 0.016 at 34.5.
 * [ShooterSubsystem] clamps it to the hood's travel.
 */
fun shotHood(distanceIn: Double): Double =
    RobotConfig.Shooter.HOOD_MIN + minOf(0.204, 0.0372 * (HOOD_LIFT_IN - distanceIn).coerceAtLeast(0.0))

/** Closer than this the hood lifts; 35 in is the nearest shot made with it flat. */
private const val HOOD_LIFT_IN = 35.0
