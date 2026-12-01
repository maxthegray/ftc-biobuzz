package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.loop
import com.pedropathing.ivy.groups.Groups.parallel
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
 * Match teleop. The driver drives on gamepad1 with [TeleOpBase]'s controls.
 * Operator (gamepad2):
 *  - **Right stick X**: aim the turret by hand until the camera sees our
 *    alliance's raised goal; then the camera takes over and the stick is
 *    ignored. **R3 held + right stick X** overrides the camera. The turn
 *    feedforward always runs, so the turret roughly keeps its direction while
 *    the robot turns.
 *  - **R1** (hold): collect, intake and transfer staging.
 *  - **L1** (hold): eject, intake and transfer reversed.
 *  - **Triangle**: pre-spin the flywheel for the goal distance, press again to
 *    stop. The pre-spin is the operator's intent: it survives R2 and comes
 *    back when R2 is released.
 *  - **R2** (hold): dump the mag. Spins for the goal distance; the blocker
 *    opens the first time the flywheel is at speed and the turret is on a
 *    camera goal, and stays open until R2 is released. The transfer and intake
 *    run only while that holds, so they pause while the flywheel recovers
 *    between balls. R1 or L1 replace it (newest command wins), so press R2
 *    again afterwards.
 */
@TeleOp(name = "Match RED", group = "Match")
open class MatchTeleOp : TeleOpBase() {

    protected lateinit var limelight: LimelightSubsystem
    protected lateinit var turret: TurretSubsystem
    protected lateinit var shooter: ShooterSubsystem
    protected lateinit var transfer: TransferSubsystem
    protected lateinit var intake: IntakeSubsystem

    private var preSpinOn = false
    private var preSpin: Command? = null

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
            goal = { GoalAim.goal(alliance, limelight.tags) },
            frameNanos = { limelight.frameNanos },
            robotTurnRate = { drive.velocity.omega },
            manual = { -operator.rightStickX },
            override = { operator.held(Button.R3) },
        )

        operator.button(Button.R1).whileTrue(parallel(intake.collect(), transfer.stage()))
        operator.button(Button.L1).whileTrue(parallel(intake.eject(), transfer.reverse()))
        operator.button(Button.TRIANGLE).onTrue(logged("Pre-spin toggle", instant { preSpinOn = !preSpinOn; syncPreSpin() }))
        operator.trigger { operator.r2 > 0.5 }.whileTrue(
            parallel(
                shooter.forDistance { turret.goalDistanceIn },
                transfer.feed { readyToFire(shooter, turret) },
                feedWhile({ readyToFire(shooter, turret) }, intake.collect()),
            ),
        )
        operator.trigger { operator.r2 <= 0.5 }.onTrue(logged("Pre-spin resume", instant { syncPreSpin() }))
    }

    /** Makes the pre-spin match [preSpinOn]. Skipped while R2 holds the shooter; R2's release calls it again. */
    private fun syncPreSpin() {
        if (operator.r2 > 0.5) return
        val running = preSpin?.takeIf { Scheduler.isScheduled(it) }
        if (preSpinOn && running == null) {
            preSpin = shooter.forDistance { turret.goalDistanceIn }.also { Scheduler.schedule(it) }
        } else if (!preSpinOn && running != null) {
            Scheduler.cancel(running)
        }
    }

    override fun onLoop() {
        telemetryBag.section("Match") {
            put("goal centred", turret.goalCentred)
            put("goal distance in", turret.goalDistanceIn)
            put("onTarget", turret.onTarget)
            put("pre-spin", preSpinOn)
            put("target rpm", shooter.targetRpm)
            put("actual rpm", shooter.rpm)
            put("readyToFire", readyToFire(shooter, turret))
            put("turret angle deg", turret.angleDeg)
            put("turret aim", turret.aimMode.name)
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
