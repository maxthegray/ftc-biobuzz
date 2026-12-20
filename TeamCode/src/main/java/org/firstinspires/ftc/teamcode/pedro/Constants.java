package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.DriveConfig;

/**
 * Pedro Pathing 3 constants for this robot, in the layout AutoTune generates
 * (https://pedropathing.com/docs/pathing/tuning/constants). Paste AutoTune's
 * Java output over the matching block; keep the hardware names pointing at
 * {@link RobotConfig}.
 *
 * <p>Provenance of every value:
 * <ul>
 *   <li>Motor names: {@link RobotConfig.Drive}. Motor directions: competition chassis
 *       (FR/BR reversed, 2026-12-02). Re-check with AutoTune's Mecanum
 *       procedure on the competition chassis.</li>
 *   <li>Pinpoint offsets: competition-chassis CAD (2026-12-02). Encoder
 *       directions: the forward pod flipped to FORWARD on 2026-12-19, when every
 *       teleop that day had odometry forward opposite the drive motors (strafe
 *       still agreed) and was REVERSED before; re-check with PinpointTuner. Pedro 2's forwardPodY/strafePodX map to
 *       xPodOffset/yPodOffset: both versions pass them to
 *       {@code GoBildaPinpointDriver.setOffsets(x, y)} in that order. In-place
 *       spins in the April RobotCentricDrive logs hold position within 1 in with
 *       these offsets; PinpointTuner's x -3.22 in (23209-biobuzz) has the wrong
 *       sign and would swing the pose through about a foot.</li>
 *   <li>Foresight: AutoTune output for the competition chassis (2026-12-17).</li>
 * </ul>
 *
 * <p>Pedro 3 has no voltage compensation for mecanum; {@link VoltageCompensatedMecanum}
 * adds it, for the op-modes and AutoTune alike.
 */
public final class Constants {

    private Constants() {}

    /**
     * The battery voltage {@link #foresightConfig} is expressed at: every follower power
     * is scaled by NOMINAL_VOLTS / battery volts. AutoTune drives through the same
     * compensation, so change it only together with a re-tune.
     */
    public static final double NOMINAL_VOLTS = 12.0;

    public static final MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotConfig.Drive.FRONT_LEFT_MOTOR);
        c.backLeftName.set(RobotConfig.Drive.BACK_LEFT_MOTOR);
        c.frontRightName.set(RobotConfig.Drive.FRONT_RIGHT_MOTOR);
        c.backRightName.set(RobotConfig.Drive.BACK_RIGHT_MOTOR);

        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static final PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(RobotConfig.Localization.PINPOINT);
        // goBILDA's convention: the forward (X) pod's offset is how far left of the
        // robot centre it sits, the strafe (Y) pod's how far forward. The forward
        // pod is 12 mm left of centre; the strafe pod is on the lateral centreline.
        c.xPodOffset.set(12.0);
        c.yPodOffset.set(0.0);
        c.offsetUnits.set(DistanceUnit.MM);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // No device command at construction. LocalizerSubsystem writes the start
        // pose at every INIT instead. RECALIBRATE_IMU (Pedro's default) and
        // RESET_AND_RECALIBRATE_IMU would recalibrate the gyro every run, which
        // needs a stationary robot for ~0.25 s and is not needed to zero the pose.
        c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
    });

    /** AutoTune's Foresight output (competition chassis, 2026-12-17). */
    public static final ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.39871953181710346);
        Controller secondaryTranslationalForward = Controller.proportional(0.14731621302431236);
        Controller primaryTranslationalLateral = Controller.proportional(0.5954009561734117);
        Controller secondaryTranslationalLateral = Controller.proportional(0.21998474389951894);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.010682225721373064));
        c.brake.set(Controller.proportionalFeedforward(0.009079891863167103));

        c.headingFeedback.set(Controller.proportional(4.755289672520769));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05910418919476076, 0.00357831859494725));

        c.linearBrakeCoefficients.set(Matrix.diag(0.1387167863833191, 0.07966605951522869));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016557410896898962, 0.0017717365404201087));

        c.maxAchievableForwardVelocity.set(77.09587182941932);
        c.maxAchievableStrafeVelocity.set(64.5095820027243);
        c.naturalForwardDeceleration.set(19.520767695097305);
        c.naturalStrafeDeceleration.set(57.92863472864758);
    });

    /**
     * Builds the follower: Pinpoint localizer, mecanum drivetrain and Foresight.
     * Call once per op-mode.
     *
     * <p>The Pinpoint is read synchronously inside {@code Follower.update()}.
     * Moving that I2C read to a background thread was tried and reverted: the
     * Pinpoint shares the Control Hub's Lynx serial link with the drive-motor
     * writes, so a background poll starves on link contention (~12–25 ms per
     * read) while the main loop spins on a stale pose.
     */
    public static Follower create(HardwareMap hardwareMap, DoubleSupplier batteryVolts) {
        drivetrainConfig.manualBrakeMode.set(DriveConfig.brakeOnTeleop);
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                drivetrain(hardwareMap, batteryVolts),
                new Foresight(foresightConfig)
        );
    }

    public static VoltageCompensatedMecanum drivetrain(HardwareMap hardwareMap, DoubleSupplier batteryVolts) {
        return new VoltageCompensatedMecanum(hardwareMap, drivetrainConfig, NOMINAL_VOLTS, batteryVolts);
    }
}
