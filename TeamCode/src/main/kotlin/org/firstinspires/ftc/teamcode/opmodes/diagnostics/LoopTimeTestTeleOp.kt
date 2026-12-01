package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.groups.Groups.parallel
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.LoopPhase
import org.firstinspires.ftc.teamcode.opmodes.MatchTeleOp
import org.firstinspires.ftc.teamcode.subsystems.Shot
import org.firstinspires.ftc.teamcode.subsystems.ShooterConfig

/**
 * Match RED with a match's worst-case load on from START, to measure loop
 * times: every subsystem registered, intake collecting, transfer staging,
 * flywheel spinning, turret tracking (show it a printed RED tag), the drive
 * running Pedro. Motors and servos may be unplugged (their hub traffic is the
 * same); plug in the Pinpoint and Limelight, which cost real time. Every
 * device must still be in the configuration. Driver Square resets the stats.
 */
@TeleOp(name = "Loop Time Test", group = "Diagnostics")
class LoopTimeTestTeleOp : MatchTeleOp() {

    private var loops = 0
    private var totalNs = 0L
    private var worstNs = 0L
    private val phaseNs = LongArray(LoopPhase.entries.size)

    override fun onStart() {
        super.onStart()
        Scheduler.schedule(
            parallel(
                intake.collect(),
                transfer.stage(),
                shooter.spin { Shot(ShooterConfig.defaultRpm, ShooterConfig.defaultHood) },
            ),
        )
    }

    override fun onLoop() {
        super.onLoop()
        if (driver.pressed(Button.SQUARE)) reset()
        val last = robot.lastLoopNanos
        if (last > 0) {
            loops++
            totalNs += last
            worstNs = maxOf(worstNs, last)
            LoopPhase.entries.forEach { phaseNs[it.ordinal] += robot.profile[it] }
        }
        if (loops == 0) return
        telemetryBag.section("Loop Time Test") {
            put("loops", loops)
            put("mean ms", totalNs / loops / 1e6, decimals = 2)
            put("mean hz", 1e9 * loops / totalNs, decimals = 1)
            put("worst ms", worstNs / 1e6, decimals = 1)
            LoopPhase.entries.forEach { put("${it.label} ms", phaseNs[it.ordinal] / loops / 1e6, decimals = 2) }
            put("localizer", localizer.health())
            put("limelight tags", limelight.tags.size)
        }
    }

    private fun reset() {
        loops = 0
        totalNs = 0L
        worstNs = 0L
        phaseNs.fill(0L)
    }
}
