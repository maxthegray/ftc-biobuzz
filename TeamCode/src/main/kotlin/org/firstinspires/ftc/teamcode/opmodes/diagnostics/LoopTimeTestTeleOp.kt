package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.groups.Groups.parallel
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.LoopPhase
import org.firstinspires.ftc.teamcode.opmodes.MatchTeleOp
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.TeleopInput
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.vision.GoalLock

/**
 * Match RED under a chosen load, to measure loop times: every subsystem
 * registered, intake collecting, transfer staging, flywheel spinning, turret
 * tracking. Driver dpad up/down picks the [Mode] (in init or running; a change
 * resets the stats), Square resets them.
 *
 * The hub only sends a motor or servo write when its value changes, so what
 * costs time is how often the drive, turret and flywheel change; the intake
 * and transfer hold one power. The modes flip those values' sign to force a
 * real write without moving anything: the drive gets a tiny stick input (the
 * driver can't drive), the turret a stick just past its deadband until the
 * camera sees a RED tag, and the flywheel alternates between
 * [ShooterConfig.defaultRpm] and off. Motors and servos may be unplugged; plug
 * in the Pinpoint and Limelight, which cost real time. Every device must
 * still be in the configuration.
 */
@TeleOp(name = "Loop Time Test", group = "Diagnostics")
class LoopTimeTestTeleOp : MatchTeleOp() {

    /** How often the drive writes; the turret and flywheel write every loop in every mode. */
    enum class Mode(val driveWritesEvery: Int?) {
        /** Drive, turret and flywheel write every loop: the worst case. */
        HEAVY(1),

        /** Driving around between shots: the drive writes every other loop. */
        MIDDLE(2),

        /** Parked, aiming and shooting: the drive never writes. */
        LIGHT(null),
    }

    private var mode = Mode.HEAVY
    private var tick = 0L
    private val flip: Boolean get() = tick % 2 == 0L
    private val sign: Double get() = if (flip) 1.0 else -1.0

    private var loops = 0
    private var totalNs = 0L
    private var worstNs = 0L
    private val phaseNs = LongArray(LoopPhase.entries.size)

    override fun configureTeleop() {
        super.configureTeleop()
        val goalLock = GoalLock(alliance, robot.clock)
        turret.defaultCommand = turret.track(
            goal = { yaw -> goalLock.goal(limelight.tags, yaw) },
            captureNanos = { limelight.captureNanos },
            robotHeading = { drive.pose.heading() },
            robotVelocity = { drive.liveVelocity },
            manual = { sign * (TurretConfig.manualDeadband + 0.1) },
        )
        drive.defaultCommand = drive.teleopCommand("Loop test drive") { driveInput() }
    }

    private fun driveInput(): TeleopInput {
        val every = mode.driveWritesEvery ?: return TeleopInput(0.0, 0.0, 0.0)
        val s = if ((tick / every) % 2 == 0L) 1.0 else -1.0
        return TeleopInput(forward = s * 0.1, strafe = 0.0, turn = s * 0.05)
    }

    override fun onInitLoop() {
        super.onInitLoop()
        pickMode()
        telemetryBag.section("Loop Time Test") { put("mode (dpad up/down)", mode.name) }
    }

    override fun onStart() {
        super.onStart()
        Scheduler.schedule(
            parallel(
                intake.collect(),
                transfer.stage(),
                shooter.spin { Shot(if (flip) ShooterConfig.defaultRpm else 0.0, ShooterConfig.defaultHood) },
            ),
        )
    }

    override fun onLoop() {
        tick++
        super.onLoop()
        pickMode()
        if (driver.pressed(Button.SQUARE)) reset()
        val last = robot.lastLoopNanos
        if (last > 0) {
            loops++
            totalNs += last
            worstNs = maxOf(worstNs, last)
            LoopPhase.entries.forEach { phaseNs[it.ordinal] += robot.profile[it] }
        }
        telemetryBag.section("Loop Time Test") {
            put("mode (dpad up/down)", mode.name)
            if (loops == 0) return@section
            put("loops", loops)
            put("mean ms", totalNs / loops / 1e6, decimals = 2)
            put("mean hz", 1e9 * loops / totalNs, decimals = 1)
            put("worst ms", worstNs / 1e6, decimals = 1)
            LoopPhase.entries.forEach { put("${it.label} ms", phaseNs[it.ordinal] / loops / 1e6, decimals = 2) }
            robot.subsystems().forEach {
                put("${it.name} read/write ms", "%.2f / %.2f".format(it.periodicNanos / 1e6, it.writeHardwareNanos / 1e6))
            }
            put("localizer", localizer.health())
            put("limelight tags", limelight.tags.size)
        }
    }

    private fun pickMode() {
        val step = when {
            driver.pressed(Button.DPAD_DOWN) -> 1
            driver.pressed(Button.DPAD_UP) -> -1
            else -> return
        }
        val modes = Mode.entries
        mode = modes[(mode.ordinal + step + modes.size) % modes.size]
        robot.recordEvent("Loop Time Test mode: $mode")
        reset()
    }

    private fun reset() {
        loops = 0
        totalNs = 0L
        worstNs = 0L
        phaseNs.fill(0L)
    }
}
