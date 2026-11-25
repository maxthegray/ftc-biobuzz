package org.firstinspires.ftc.teamcode

import com.pedropathing.math.Pose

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

    object Vision {
        /** Limelight 3A (an Ethernet Device in the configuration). */
        const val LIMELIGHT = "limelight"
    }

    /** Intake motors; add a name when a second motor is fitted. */
    object Intake {
        val MOTORS = listOf("intakeMotor")
    }

    /** Middle motors that lift balls to the shooter, and the servo tab that blocks the turret entry. */
    object Transfer {
        val MOTORS = listOf("transferMotor")
        const val BLOCKER_SERVO = "blockerServo"
    }

    /**
     * Flywheel motor(s) spun together, and the hood servo that sets the shot's
     * launch angle. Encoder ticks and gearing turn the first motor's velocity
     * into flywheel RPM.
     */
    object Shooter {
        val MOTORS = listOf("shooter_motor")
        const val HOOD_SERVO = "hoodServo"

        /** goBILDA 6000 rpm motor: encoder ticks per motor output revolution. */
        const val TICKS_PER_MOTOR_REV = 28.0

        /** Flywheel revolutions per motor revolution; placeholder until the gearing is built. */
        const val FLYWHEEL_REVS_PER_MOTOR_REV = 1.0

        /** Hood servo positions at its two ends of travel, from the Shooter Test. */
        const val HOOD_MIN = 0.0
        const val HOOD_MAX = 0.3
    }

    /**
     * Turret servos in continuous-rotation mode, all on the turret gear at one
     * power. Plus where the turret and its
     * Limelight sit, from the competition robot CAD (2026-11-20); check them
     * on the built robot with a tape measure.
     */
    object Turret {
        val SERVOS = listOf("turretLeft", "turretRight")

        /** Turret rotation axis forward of the robot's centre (26 mm). */
        const val AXIS_FORWARD_IN = 26.0 / 25.4

        /** Limelight lens forward of the turret axis, along the turret's front (120 mm); no sideways offset. */
        const val LENS_FORWARD_OF_AXIS_IN = 120.0 / 25.4

        /** Limelight lens above the tiles (92.614 + 246.2 mm). */
        const val LENS_HEIGHT_IN = (92.614 + 246.2) / 25.4

        /** The lens's line of sight above horizontal: the camera's back face is 50° from horizontal, so 90° − 50°. */
        const val CAMERA_PITCH_UP_DEG = 40.0

        /**
         * Motor port whose encoder input reads the turret's REV Through Bore
         * encoder, by that motor's hardware-map name; null until it is fitted
         * (then nothing knows the turret's angle: camera-only tracking, no
         * travel limits, and tags never fix the pose). Nothing may ever set
         * that motor to `STOP_AND_RESET_ENCODER`: the count is the turret's
         * angle across op-modes (see `TurretZero`).
         */
        val ENCODER: String? = null

        /** REV Through Bore encoder counts per encoder revolution (quadrature, at the hub). */
        const val ENCODER_COUNTS_PER_REV = 8192.0

        /** Encoder revolutions per turret revolution; placeholder until the encoder's gearing is known. */
        const val ENCODER_REVS_PER_TURRET_REV = 1.0

        const val ENCODER_TICKS_PER_TURRET_REV = ENCODER_COUNTS_PER_REV * ENCODER_REVS_PER_TURRET_REV

        /** True when the encoder counts down while the turret turns counterclockwise. */
        const val ENCODER_REVERSED = false

        /**
         * How far the turret may turn each way from the robot's front, degrees
         * CCW; null if it can spin forever. Must span more than 360° so every
         * direction fits (tracking swings the long way round at a limit). A
         * placeholder until the cables are routed. Enforced only with the encoder.
         */
        val TRAVEL_DEG: ClosedFloatingPointRange<Double>? = -200.0..200.0
    }

    /** BIOBUZZ period lengths and milestones measured from teleop start. */
    object Match {
        const val AUTO_NANOS = 30_000_000_000L
        const val DRIVER_NANOS = 120_000_000_000L
        const val FLOWER_UNLOCK_NANOS = 60_000_000_000L
        const val FINAL_TWENTY_NANOS = 100_000_000_000L

        /**
         * Where every auto parks (LOADING ZONE), RED coordinates. Teleop
         * assumes `alliance.mirror(PARK_RED)` when auto hands over no pose.
         */
        val PARK_RED = Pose(16.0, 106.0, Math.PI / 2)
    }

    /** Game-level constants that change every season. Edit when the new game launches. */
    object Field {
        /** Distance from one end of the field to the other along the x-axis, in inches. */
        const val LENGTH_INCHES = 141.5

        /**
         * How RED coordinates map onto BLUE this season — reflection or 180°
         * rotation. Check the game manual's field drawings when the game
         * launches; getting this wrong silently breaks every BLUE auton path.
         *
         * BIOBUZZ is ROTATE: the red LOADING ZONE is on tile A5 and the blue
         * on F2, the red GARDEN on A1 and the blue on F6 (manual Figures 9-2,
         * 9-5), and the CELLs raised at setup are RED audience and BLUE far
         * (Figure 10-2). Only a 180° rotation maps each onto the other.
         */
        val SYMMETRY = org.firstinspires.ftc.teamcode.core.FieldSymmetry.ROTATE

        /**
         * Counter-clockwise quarter turns from Pedro's axes onto the FTC field
         * frame, used only by the flight recorder's `Field/Robot` channel so
         * AdvantageScope's 2D field (*Center/Rotated*) draws the robot where it
         * really is. Pedro: (0, 0) at the corner on the audience's left, +X
         * along the audience wall, +Y away from the audience. FTC: origin at
         * the centre, +Y from the red wall to the blue wall. So this is +1 when
         * the red wall is on the audience's left (FTC +X then points at the
         * audience) and −1 when it is on the right (the usual layout).
         *
         * BIOBUZZ is +1: the red ALLIANCE AREA is on the left wall (Pedro
         * x = 0) as seen from the audience (manual Figure 9-17). Display only:
         * paths, start poses and `Alliance` stay in Pedro's frame. Verify with
         * the axis check in dutchdocs/OPERATIONS.md.
         */
        const val FIELD_VIEW_QUARTER_TURNS = 1
    }
}
