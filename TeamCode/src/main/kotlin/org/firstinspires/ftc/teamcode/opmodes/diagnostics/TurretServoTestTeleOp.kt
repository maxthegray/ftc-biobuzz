package org.firstinspires.ftc.teamcode.opmodes.diagnostics

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.Servo
import java.util.Locale
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.Preflight
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.subsystems.TurretConfig
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem

/**
 * The turret alone (nothing else moves), for calibrating its servos. Gamepad1:
 *  - **Right stick X**: turn it (CCW positive), inside the reach.
 *  - **Cross**: the automatic calibration, about 1.5 minutes, robot still:
 *    1. zero at the front;
 *    2. servo-port current held at the front with both servos, left only,
 *       right only, both again (fighting: both much more than left + right);
 *    3. scale: steps to ±90°, encoder against command, giving the
 *       [TurretConfig.degPerPosition] it should be;
 *    4. speed: steps of 10, 30, 90 and 180° each way from 0°, each with
 *       its start delay, peak speed and time to 90 %.
 *    Each result is an event in the log and stays on the screen.
 *  - **Circle**: stop the calibration.
 * The screen shows the live servo-port current (all servo ports of every hub:
 * the SDK can't read one servo).
 */
@TeleOp(name = "Turret Servo Test", group = "Diagnostics")
class TurretServoTestTeleOp : OpModeBase() {

    private lateinit var turret: TurretSubsystem
    private lateinit var hubs: List<LynxModule>
    private lateinit var calibration: Command

    override val requiredDevices: List<Preflight.Requirement>
        get() = RobotConfig.Turret.SERVOS.map { Preflight.Requirement(it, Servo::class.java) } +
            Preflight.Requirement(RobotConfig.Turret.ENCODER, AnalogInput::class.java)

    private var aimDeg = 0.0
    private var lastLoopNs = 0L
    private var ampsNow = Double.NaN

    private var ampsMode: String? = null
    private var ampsSum = 0.0
    private var ampsCount = 0
    private val amps = linkedMapOf<String, Double>()

    private var step: Step? = null
    private val ratios = mutableListOf<Double>()
    private val results = mutableListOf<String>()
    private var phase = "stick (Cross: calibrate)"

    private class Step(val name: String, val fromDeg: Double, val commandDeg: Double, val startNs: Long) {
        val moves = mutableListOf<Pair<Long, Double>>()
    }

    override fun configure() {
        turret = robot.register(TurretSubsystem(robot.clock))
        hubs = hardwareMap.getAll(LynxModule::class.java)
        turret.defaultCommand = turret.aim { aimDeg }
        calibration = logged("Turret calibration", routine())
        driver.button(Button.CROSS).onTrue(instant {
            results.clear()
            ratios.clear()
            amps.clear()
            Scheduler.schedule(calibration)
        })
        driver.button(Button.CIRCLE).onTrue(instant { Scheduler.cancel(calibration) })
    }

    private fun routine(): Command {
        val ampsSteps = listOf("both", "left", "right", "both").mapIndexed { i, mode ->
            sequential(
                instant { turret.servoPower = mode },
                waitMs(1500.0),
                instant { startAmps(if (i == 3) "both again" else mode) },
                waitMs(1500.0),
                instant { endAmps() },
            )
        }
        val scaleSteps = listOf(90.0, 0.0, -90.0, 0.0).map { stepTo(it, scale = true) }
        val speedSteps = listOf(10.0, 30.0, 90.0, 180.0).flatMap { size -> listOf(size, 0.0, -size, 0.0) }.map { stepTo(it, scale = false) }
        return sequential(
            instant { phase = "zeroing at the front"; aimDeg = 0.0 },
            waitMs(2500.0),
            instant { phase = "current" },
            logged("Servo current", sequential(*ampsSteps.toTypedArray())),
            instant { turret.servoPower = "both"; phase = "scale" },
            waitMs(1000.0),
            logged("Scale", sequential(*scaleSteps.toTypedArray())),
            instant { finishScale(); phase = "speed" },
            logged("Speed", sequential(*speedSteps.toTypedArray())),
            instant { phase = "done (Cross: again)" },
        )
    }

    private fun stepTo(deg: Double, scale: Boolean): Command = sequential(
        instant {
            val from = aimDeg
            aimDeg = deg
            step = Step(String.format(Locale.US, "%+.0f→%+.0f", from, deg), turret.measuredDeg, deg - from, robot.clock.nanos())
        },
        waitMs(STEP_MS),
        instant { endStep(scale) },
    )

    private fun startAmps(mode: String) {
        ampsMode = mode
        ampsSum = 0.0
        ampsCount = 0
    }

    private fun endAmps() {
        val mode = ampsMode ?: return
        ampsMode = null
        val mean = if (ampsCount > 0) ampsSum / ampsCount else Double.NaN
        amps[mode] = mean
        robot.recordEvent(String.format(Locale.US, "TURRET AMPS %s %.2f", mode, mean))
    }

    private fun finishScale() {
        if (ratios.isEmpty()) return
        val ratio = ratios.sorted()[ratios.size / 2]
        val line = String.format(Locale.US, "degPerPosition should be %.0f (now %.0f, encoder/command %.3f)",
            TurretConfig.degPerPosition * ratio, TurretConfig.degPerPosition, ratio)
        results += line
        robot.recordEvent("TURRET SCALE $line")
    }

    private fun endStep(scale: Boolean) {
        val s = step ?: return
        step = null
        val moved = turret.measuredDeg - s.fromDeg
        if (!moved.isFinite()) {
            results += "${s.name}: no encoder angle"
            return
        }
        if (scale && abs(s.commandDeg) >= 30.0) ratios += moved / s.commandDeg
        val startNs = s.moves.firstOrNull { abs(it.second) > MOVED_DEG }?.first
        val ninetyNs = s.moves.firstOrNull { abs(it.second) >= 0.9 * abs(moved) }?.first
        var peak = 0.0
        for (i in s.moves.indices) {
            val later = s.moves.drop(i + 1).firstOrNull { it.first - s.moves[i].first >= SPEED_WINDOW_NS } ?: break
            peak = maxOf(peak, abs(later.second - s.moves[i].second) / ((later.first - s.moves[i].first) / 1e9))
        }
        val ms = { ns: Long? -> ns?.let { String.format(Locale.US, "%.0f", (it - s.startNs) / 1e6) } ?: "-" }
        val line = String.format(Locale.US, "%s: moved %+.1f, start %s ms, peak %.0f°/s, 90%% %s ms, stop error %+.1f",
            s.name, moved, ms(startNs), peak, ms(ninetyNs), turret.stopErrorDeg)
        results += line
        robot.recordEvent("TURRET STEP $line")
    }

    override fun onLoop() {
        val now = robot.clock.nanos()
        val dt = if (lastLoopNs == 0L) 0.0 else (now - lastLoopNs) / 1e9
        lastLoopNs = now
        if (!Scheduler.isScheduled(calibration)) {
            turret.servoPower = "both"
            step = null
            ampsMode = null
            if (!phase.startsWith("stick") && !phase.startsWith("done")) phase = "stopped (Cross: again)"
            aimDeg = (aimDeg - driver.rightStickX * STICK_DEG_PER_S * dt).coerceIn(turret.reachDeg())
        }

        ampsNow = hubs.sumOf { servoAmps(it) }
        if (ampsMode != null && ampsNow.isFinite()) {
            ampsSum += ampsNow
            ampsCount++
        }
        step?.let { s -> turret.measuredDeg.takeIf { it.isFinite() }?.let { s.moves += now to (it - s.fromDeg) } }

        telemetryBag.section("Turret") {
            put("phase", phase)
            put("target deg", turret.targetDeg, decimals = 1)
            put("measured deg", turret.measuredDeg, decimals = 1)
            put("servo position", turret.servoPosition, decimals = 3)
            put("servos powered", turret.servoPower)
            put("servo amps now", ampsNow, decimals = 2)
            put("encoder fault", turret.encoderFault)
        }
        telemetryBag.section("Results") {
            amps.forEach { (mode, a) -> put("amps $mode", a, decimals = 2) }
            amps["left"]?.let { l -> amps["right"]?.let { r -> amps["both"]?.let { b -> put("both − (left + right)", b - l - r, decimals = 2) } } }
            results.forEachIndexed { i, line -> put("${i + 1}", line) }
        }
    }

    /** One hub's servo-port current, amps (a Lynx transaction each call); 0 if the read fails. */
    private fun servoAmps(hub: LynxModule): Double = try {
        LynxGetADCCommand(hub, LynxGetADCCommand.Channel.SERVO_CURRENT, LynxGetADCCommand.Mode.ENGINEERING)
            .sendReceive().value / 1000.0
    } catch (e: InterruptedException) {
        Thread.currentThread().interrupt()
        0.0
    } catch (e: Exception) {
        0.0
    }

    private companion object {
        const val STICK_DEG_PER_S = 120.0
        const val STEP_MS = 3000.0
        const val MOVED_DEG = 2.0
        const val SPEED_WINDOW_NS = 50_000_000L
    }
}
