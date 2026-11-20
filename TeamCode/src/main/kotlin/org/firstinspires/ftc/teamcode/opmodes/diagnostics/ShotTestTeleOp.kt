package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.commands.Commands.conditional
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import java.util.Locale
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBase
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Collects shot data to fill `ShotModel.table`. The driver drives on gamepad1;
 * the turret tracks the goal in view. Operator (gamepad2):
 *  - **Triangle**: flywheel on / off at the test RPM and hood.
 *  - **Dpad up / down**: test RPM +/- 100. **R1 / L1**: +/- 10.
 *  - **Dpad right / left**: test hood +/- 0.005.
 *  - **Cross**: feed one ball and log `SHOT FIRED` with the distance and speed.
 *  - **Circle**: log `SHOT MADE`. **Square**: log `SHOT MISSED`.
 * Mark every shot; the events give `(distance, rpm, hood, made)` rows.
 */
@TeleOp(name = "Shot Test", group = "Diagnostics")
class ShotTestTeleOp : TeleOpBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem

    private var testRpm = ShooterConfig.defaultRpm
    private var testHood = ShooterConfig.defaultHood
    private var spinning = false
    private var fired = 0
    private var made = 0
    private var missed = 0

    override val startsAtFieldPose: Boolean get() = false

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard +
            Preflight.Requirement(RobotConfig.Vision.LIMELIGHT, Limelight3A::class.java) +
            RobotConfig.Turret.SERVOS.map { Preflight.Requirement(it, CRServo::class.java) } +
            RobotConfig.Shooter.MOTORS.map { Preflight.Requirement(it, DcMotorEx::class.java) } +
            Preflight.Requirement(RobotConfig.Shooter.HOOD_SERVO, Servo::class.java) +
            listOfNotNull(RobotConfig.Turret.ENCODER).map { Preflight.Requirement(it, DcMotorEx::class.java) } +
            RobotConfig.Transfer.MOTORS.map { Preflight.Requirement(it, DcMotorEx::class.java) } +
            Preflight.Requirement(RobotConfig.Transfer.BLOCKER_SERVO, Servo::class.java) +
            RobotConfig.Intake.MOTORS.map { Preflight.Requirement(it, DcMotorEx::class.java) }

    override fun configureTeleop() {
        limelight = robot.register(LimelightSubsystem())
        turret = robot.register(TurretSubsystem())
        shooter = robot.register(ShooterSubsystem(robot.clock) { robot.hubPower.batteryVolts })
        transfer = robot.register(TransferSubsystem(robot.clock))
        intake = robot.register(IntakeSubsystem())

        turret.defaultCommand = turret.track(
            goal = { Alliance.entries.firstNotNullOfOrNull { GoalAim.goal(it, limelight.tags) } },
            frameNanos = { limelight.frameNanos },
            robotTurnRate = { drive.velocity.omega },
            captureNanos = { limelight.captureNanos },
            heading = { drive.pose.heading() },
        )

        operator.button(Button.TRIANGLE).onTrue(
            logged(
                "Shot test flywheel toggle",
                conditional(
                    { spinning },
                    instant { }.requiring(shooter),
                    shooter.spin { Shot(testRpm, testHood) },
                ),
            ),
        )
        operator.button(Button.DPAD_UP).onTrue(instant { testRpm += 100.0 })
        operator.button(Button.DPAD_DOWN).onTrue(instant { testRpm = (testRpm - 100.0).coerceAtLeast(0.0) })
        operator.button(Button.R1).onTrue(instant { testRpm += 10.0 })
        operator.button(Button.L1).onTrue(instant { testRpm = (testRpm - 10.0).coerceAtLeast(0.0) })
        operator.button(Button.DPAD_RIGHT).onTrue(instant { nudgeHood(HOOD_STEP) })
        operator.button(Button.DPAD_LEFT).onTrue(instant { nudgeHood(-HOOD_STEP) })

        operator.button(Button.CROSS).onTrue(
            logged(
                "Shot test feed",
                sequential(
                    instant { recordFired() },
                    race(transfer.feed(), intake.collect(), waitMs(ShotTestConfig.feedMs)),
                ),
            ),
        )
        operator.button(Button.CIRCLE).onTrue(instant { made++; robot.recordEvent("SHOT MADE") })
        operator.button(Button.SQUARE).onTrue(instant { missed++; robot.recordEvent("SHOT MISSED") })
    }

    override fun onLoop() {
        if (operator.pressed(Button.TRIANGLE)) spinning = !spinning
        telemetryBag.section("Shot test") {
            put("distance in", turret.goalDistanceIn)
            put("centred", turret.goalCentred)
            put("onTarget", turret.onTarget)
            put("test rpm", testRpm)
            put("test hood", testHood)
            put("spinning", spinning)
            put("target rpm", shooter.targetRpm)
            put("actual rpm", shooter.rpm)
            put("hood", shooter.hood)
            put("atSpeed", shooter.atSpeed)
            put("fired", fired)
            put("made", made)
            put("missed", missed)
        }
    }

    private fun nudgeHood(delta: Double) {
        testHood = (testHood + delta).coerceIn(RobotConfig.Shooter.HOOD_MIN, RobotConfig.Shooter.HOOD_MAX)
    }

    private fun recordFired() {
        fired++
        robot.recordEvent(
            String.format(
                Locale.US,
                "SHOT FIRED distance=%.1f rpm=%.0f actual=%.0f hood=%.3f onTarget=%b atSpeed=%b",
                turret.goalDistanceIn,
                shooter.targetRpm,
                shooter.rpm,
                shooter.hood,
                turret.onTarget,
                shooter.atSpeed,
            ),
        )
    }

    private companion object {
        const val HOOD_STEP = 0.005
    }
}

/** Shot Test settings, live-editable in Panels. */
@Configurable
object ShotTestConfig {
    /** How long one Cross press runs the transfer and intake, enough to push one ball through. */
    @JvmField var feedMs = 400.0
}
