package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.loop
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.readyToFire
import org.firstinspires.ftc.teamcode.vision.GoalAim

/**
 * Match teleop. The driver drives on gamepad1 with [TeleOpBase]'s controls;
 * the turret tracks our alliance's goal. Operator (gamepad2):
 *  - **R1** (hold): collect, intake and transfer staging.
 *  - **L1** (hold): eject, intake and transfer reversed.
 *  - **Triangle**: pre-spin the flywheel for the goal distance, press again to stop.
 *  - **R2** (hold): shoot. Spins for the goal distance and feeds only while the
 *    flywheel is at speed and the turret is on a camera goal; feeding pauses
 *    when that stops being true and resumes when it returns. R1, L1 or Triangle
 *    replace it (newest command wins), so press R2 again afterwards.
 */
@TeleOp(name = "Match RED", group = "Match")
open class MatchTeleOp : TeleOpBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem

    private var preSpin: Command? = null

    override val requiredDevices: List<Preflight.Requirement>
        get() = Preflight.standard +
            Preflight.Requirement(RobotConfig.Vision.LIMELIGHT, Limelight3A::class.java) +
            RobotConfig.Turret.SERVOS.map { Preflight.Requirement(it, CRServo::class.java) } +
            RobotConfig.Shooter.MOTORS.map { Preflight.Requirement(it, DcMotorEx::class.java) } +
            Preflight.Requirement(RobotConfig.Shooter.HOOD_SERVO, Servo::class.java) +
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
            goal = { GoalAim.goal(alliance, limelight.tags) },
            frameNanos = { limelight.frameNanos },
            robotTurnRate = { drive.velocity.omega },
        )

        operator.button(Button.R1).whileTrue(parallel(intake.collect(), transfer.stage()))
        operator.button(Button.L1).whileTrue(parallel(intake.eject(), transfer.reverse()))
        operator.button(Button.TRIANGLE).onTrue(logged("Pre-spin toggle", instant { togglePreSpin() }))
        operator.trigger { operator.r2 > 0.5 }.whileTrue(
            parallel(
                shooter.forDistance { turret.goalDistanceIn },
                feedWhile({ readyToFire(shooter, turret) }, parallel(transfer.feed(), intake.collect())),
            ),
        )
    }

    private fun togglePreSpin() {
        val running = preSpin?.takeIf { Scheduler.isScheduled(it) }
        if (running != null) {
            Scheduler.cancel(running)
            preSpin = null
        } else {
            preSpin = shooter.forDistance { turret.goalDistanceIn }.also { Scheduler.schedule(it) }
        }
    }

    override fun onLoop() {
        telemetryBag.section("Match") {
            put("goal centred", turret.goalCentred)
            put("goal distance in", turret.goalDistanceIn)
            put("onTarget", turret.onTarget)
            put("target rpm", shooter.targetRpm)
            put("actual rpm", shooter.rpm)
            put("readyToFire", readyToFire(shooter, turret))
            put("poseSource", localizer.poseSource.name)
        }
    }
}

@TeleOp(name = "Match BLUE", group = "Match")
class MatchTeleOpBlue : MatchTeleOp() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}

/** Runs [feed] only while [ready] is true, pausing and resuming within one hold. */
internal fun feedWhile(ready: () -> Boolean, feed: Command): Command =
    loop(sequential(waitUntil(ready), race(feed, waitUntil { !ready() })))
