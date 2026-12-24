package org.firstinspires.ftc.teamcode

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.PwmControl

/**
 * Central list of hardware-map names, wiring-level knobs, and season constants.
 *
 * This file holds the names the robot's active "Configuration" on the
 * Driver Station must use. Everything in [org.firstinspires.ftc.teamcode
 * .pedro.Constants] is physical (motor directions, pod offsets, Foresight
 * tuning); everything here is identity (what's this device called in the
 * config xml).
 *
 * Changing a name here must be matched on the Robot Controller's
 * "Configure Robot" screen — there is no runtime magic.
 */
object RobotConfig {

    object Drive {
        const val FRONT_LEFT_MOTOR = "frontLeftMotor"
        const val FRONT_RIGHT_MOTOR = "frontRightMotor"
        const val BACK_LEFT_MOTOR = "backLeftMotor"
        const val BACK_RIGHT_MOTOR = "backRightMotor"
    }

    object Localization {
        /** Hardware-map name of the GoBilda Pinpoint. */
        const val PINPOINT = "pinpoint"
    }

    /** The two FLOWER servos, each with a collecting and an up position. */
    object Flower {
        const val LEFT_SERVO = "flowerLeft"
        const val RIGHT_SERVO = "flowerRight"
    }

    object Vision {
        /** Limelight 3A (an Ethernet Device in the configuration). */
        const val LIMELIGHT = "limelight"
    }

    object Intake {
        const val MOTOR = "intakeMotor"

        /** REV HD Hex motor (28 ticks per motor turn) with an UltraPlanetary 4:1 cartridge (really 76:21): ticks per output turn, about 1650 rpm free. */
        const val TICKS_PER_REV = 28.0 * 76.0 / 21.0
    }

    /** Middle motor that lifts balls to the shooter, and the servo tab that blocks the turret entry. */
    object Transfer {
        const val MOTOR = "transferMotor"

        /** The aperture's servo; the robot configuration still has it by its old name. */
        const val APERTURE_SERVO = "blockerServo"

        /** REV HD Hex motor (28 ticks per motor turn) with an UltraPlanetary 4:1 cartridge (really 76:21): ticks per output turn, about 1650 rpm free. */
        const val TICKS_PER_REV = 28.0 * 76.0 / 21.0
    }

    /**
     * Flywheel motor, and the hood servo that sets the shot's launch angle.
     * Encoder ticks and gearing turn the motor's velocity into flywheel RPM.
     */
    object Shooter {
        const val MOTOR = "shooterMotor"
        const val HOOD_SERVO = "hoodServo"

        /** goBILDA 6000 rpm motor: encoder ticks per motor output revolution. */
        const val TICKS_PER_MOTOR_REV = 28.0

        /** The encoder counts backwards while the motor is powered forward (log 20280608-195715, 2026-12-11). */
        const val ENCODER_REVERSED = true

        /** Flywheel revolutions per motor revolution; not confirmed on the robot yet. */
        const val FLYWHEEL_REVS_PER_MOTOR_REV = 1.0

        /**
         * Hood servo positions at its two ends of travel: flat and highest,
         * measured in Hood Control after the hood was re-seated (2026-12-19;
         * the same 0.300 span as before, shifted 0.056 from 0.0–0.3).
         */
        const val HOOD_MIN = 0.056
        const val HOOD_MAX = 0.356
    }

    /**
     * Turret servos: goBILDA 5-turn servos in positional mode, geared 2.75:1
     * to the turret and all commanded to one angle (calibration in
     * `TurretConfig`). Plus where the turret and its
     * Limelight sit, from the competition robot CAD (2026-11-20); check them
     * on the built robot with a tape measure.
     */
    object Turret {
        val SERVOS = listOf("turretLeft", "turretRight")

        /**
         * The positions the turret servos may be sent to; every turret servo
         * write is clamped to them. The goBILDA 5-turn servos (2026-12-19) take
         * the full range; the 7-turn ones before them cracked past 0.110 / 0.890.
         */
        val SERVO_POSITIONS: ClosedFloatingPointRange<Double> = 0.0..1.0

        /** The turret servos' pulse range: goBILDA's rated 500–2500 µs, wider than the SDK's 600–2400. */
        val SERVO_PWM = PwmControl.PwmRange(500.0, 2500.0)

        /** ELC Encoder V2, analog (absolute) output on an analog port. */
        const val ENCODER = "turretEncoder"

        /**
         * The encoder's 63-tooth gear on the turret's 176-tooth gear. One turret
         * turn by hand in Turret Limits must read 360° (about 366° means 62 teeth).
         */
        const val ENCODER_TURNS_PER_TURRET_TURN = 176.0 / 63.0

        /** The ELC's analog output at the top of a turn, just before it wraps to 0 (measured 3.222 V, 2026-12-04). */
        const val ENCODER_FULL_SCALE_VOLTS = 3.22

        /** Turret rotation axis forward of the robot's centre (26 mm). */
        const val AXIS_FORWARD_IN = 26.0 / 25.4

        /** Limelight lens forward of the turret axis, along the turret's front (120 mm); no sideways offset. */
        const val LENS_FORWARD_OF_AXIS_IN = 120.0 / 25.4

        /** Limelight lens above the tiles (92.614 + 246.2 mm). */
        const val LENS_HEIGHT_IN = (92.614 + 246.2) / 25.4

        /** The lens's line of sight above horizontal: the camera's back face is 50° from horizontal, so 90° − 50°. */
        const val CAMERA_PITCH_UP_DEG = 40.0
    }

    object Match {
        /**
         * Where every auto parks (LOADING ZONE), RED coordinates. Teleop
         * assumes `alliance.mirror(PARK_RED)` when auto hands over no pose.
         */
        val PARK_RED = Pose(16.0, 106.0, Math.PI / 2)

        /**
         * The only places the shoot button works, for both alliances: the
         * 36 in strips along the audience and far walls. Which one can score
         * depends on which CELL is raised; from the other the camera doesn't
         * see the goal, so it doesn't fire. Checked against the robot's
         * centre, only with a pose that can be trusted (`outsideShootZones`);
         * gamepad2's override shoots anywhere.
         */
        val SHOOT_ZONES: List<Box> = listOf(
            Box(0.0, 0.0, Field.LENGTH_INCHES, 36.0),
            Box(0.0, Field.LENGTH_INCHES - 36.0, Field.LENGTH_INCHES, Field.LENGTH_INCHES),
        )
    }

    /** A field rectangle, Pedro inches. */
    data class Box(val xMin: Double, val yMin: Double, val xMax: Double, val yMax: Double) {
        operator fun contains(p: Pose): Boolean = p.x() in xMin..xMax && p.y() in yMin..yMax
    }

    /** Game-level constants that change every season. Edit when the new game launches. */
    object Field {
        /** Distance from one end of the field to the other along the x-axis, in inches. */
        const val LENGTH_INCHES = 141.5
    }
}
