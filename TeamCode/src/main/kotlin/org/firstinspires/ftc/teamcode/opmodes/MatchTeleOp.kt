package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.loop
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Servo
import java.util.Locale
import kotlin.math.hypot
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem.PoseSource
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem
import org.firstinspires.ftc.teamcode.subsystems.readyToFire
import org.firstinspires.ftc.teamcode.vision.GoalAim
import org.firstinspires.ftc.teamcode.vision.TagFix

/**
 * Match teleop. The driver drives on gamepad1 with [TeleOpBase]'s controls;
 * the turret tracks our alliance's goal. Operator (gamepad2):
 *  - **R1** (hold): collect, intake and transfer staging.
 *  - **L1** (hold): eject, intake and transfer reversed.
 *  - **Triangle**: pre-spin the flywheel for the goal distance, press again to
 *    stop. The pre-spin is the operator's intent: it survives R2 and comes
 *    back when R2 is released.
 *  - **R2** (hold): shoot. Spins for the goal distance and feeds only while the
 *    flywheel is at speed and the turret is on a camera goal; feeding pauses
 *    when that stops being true and resumes when it returns. R1 or L1 replace
 *    it (newest command wins), so press R2 again afterwards.
 *
 * Driver **Square**: fix the pose's x/y from the raised CELLs' tags
 * ([TagFix]) within 2 s; two blips on a fix, one on giving up, and telemetry
 * shows why not. On an assumed park pose it waits for the driver's Triangle
 * (squared up); after that Triangle one automatic attempt runs until the
 * first fix.
 */
@TeleOp(name = "Match RED", group = "Match")
open class MatchTeleOp : TeleOpBase() {

    private lateinit var limelight: LimelightSubsystem
    private lateinit var turret: TurretSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var transfer: TransferSubsystem
    private lateinit var intake: IntakeSubsystem

    private var preSpinOn = false
    private var preSpin: Command? = null

    private var manualFixUntilNs: Long? = null
    private var fixStatus = "not tried"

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
            captureNanos = { limelight.captureNanos },
            heading = { drive.pose.heading() },
            pivotDirection = {
                GoalAim.pivotDirectionRad(drive.pose, alliance)
                    .takeIf { localizer.fault == null && localizer.statusFault == null }
            },
        )

        driver.button(Button.SQUARE).onTrue(logged("Pose fix try", instant { startManualFix() }))

        operator.button(Button.R1).whileTrue(parallel(intake.collect(), transfer.stage()))
        operator.button(Button.L1).whileTrue(parallel(intake.eject(), transfer.reverse()))
        operator.button(Button.TRIANGLE).onTrue(logged("Pre-spin toggle", instant { preSpinOn = !preSpinOn; syncPreSpin() }))
        operator.trigger { operator.r2 > 0.5 }.whileTrue(
            parallel(
                shooter.forDistance { turret.goalDistanceIn },
                feedWhile({ readyToFire(shooter, turret) }, parallel(transfer.feed(), intake.collect())),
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

    private fun startManualFix() {
        val blocked = TagFix.allowed(localizer.poseSource, headingReset)
        if (blocked != null) {
            fixStatus = blocked
            return
        }
        manualFixUntilNs = robot.clock.nanos() + MANUAL_FIX_NS
    }

    /** Runs a fix attempt this loop: a Square try, or the one automatic try after Triangle on an assumed park pose. */
    private fun tryPoseFix() {
        val manualUntil = manualFixUntilNs
        val automatic = headingReset && localizer.poseSource == PoseSource.ASSUMED_PARK
        if (manualUntil == null && !automatic) return
        if (localizer.fault != null || localizer.statusFault != null) {
            manualFixUntilNs = null
            fixStatus = "localizer fault"
            return
        }
        val v = drive.velocity
        val input = TagFix.Input(
            goals = GoalAim.goals(limelight.tags),
            pose = drive.pose,
            speedInPerS = hypot(v.vx, v.vy),
            turnDegPerS = Math.toDegrees(v.omega),
            turretRad = turret.angleRad,
            turretStillMs = turret.stillForMs,
        )
        when (val result = TagFix.evaluate(input)) {
            is TagFix.Result.Fix -> {
                manualFixUntilNs = null
                fixStatus = String.format(Locale.US, "fixed x=%.1f y=%.1f", result.x, result.y)
                Scheduler.schedule(applyFix(result))
            }
            is TagFix.Result.Rejected -> {
                fixStatus = result.reason
                if (manualUntil != null && robot.clock.nanos() >= manualUntil) {
                    manualFixUntilNs = null
                    driver.raw.rumbleBlips(1)
                }
            }
        }
    }

    private fun applyFix(fix: TagFix.Result.Fix): Command = logged(
        "Pose fix",
        instant {
            localizer.setPose(Pose(fix.x, fix.y, drive.pose.heading()))
            localizer.poseSource = PoseSource.TAGS
            robot.recordEvent(
                String.format(Locale.US, "POSE FIX x=%.1f y=%.1f from=%s", fix.x, fix.y, fix.cells.joinToString(",")),
            )
            driver.raw.rumbleBlips(2)
        }.requiring(drive),
    )

    override fun onLoop() {
        tryPoseFix()
        telemetryBag.section("Match") {
            put("goal centred", turret.goalCentred)
            put("goal distance in", turret.goalDistanceIn)
            put("onTarget", turret.onTarget)
            put("pre-spin", preSpinOn)
            put("target rpm", shooter.targetRpm)
            put("actual rpm", shooter.rpm)
            put("readyToFire", readyToFire(shooter, turret))
            put("poseSource", localizer.poseSource.name)
            put("pose fix", fixStatus)
            put("turret angle deg", turret.angleDeg)
            put("turret aim", turret.aimMode.name)
        }
    }

    private companion object {
        const val MANUAL_FIX_NS = 2_000_000_000L
    }
}

@TeleOp(name = "Match BLUE", group = "Match")
class MatchTeleOpBlue : MatchTeleOp() {
    override val initialAlliance: Alliance get() = Alliance.BLUE
}

/** Runs [feed] only while [ready] is true, pausing and resuming within one hold. */
internal fun feedWhile(ready: () -> Boolean, feed: Command): Command =
    loop(sequential(waitUntil(ready), race(feed, waitUntil { !ready() })))
