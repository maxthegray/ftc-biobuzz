package org.firstinspires.ftc.teamcode.opmodes

import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.Disabled
import org.firstinspires.ftc.teamcode.RobotConfig
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.core.GamepadEx.Button
import org.firstinspires.ftc.teamcode.core.OpModeBase
import org.firstinspires.ftc.teamcode.core.logging.logged
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem

/**
 * Drives to the GARDEN, the far FLOWER and the LOADING ZONE with no
 * mechanisms: a pathing test. RED only.
 *
 * Every path turns along its length (`.linear`). The robot settles in the
 * LOADING ZONE with a hold, then the op-mode stops.
 */
@Disabled
@Autonomous(name = "Just Path RED", group = "Diagnostics")
class JustPathAutoRed : OpModeBase() {

    private lateinit var drive: MecanumDriveSubsystem
    private lateinit var localizer: LocalizerSubsystem
    // Picked on dpad left/right during init.
    private var startDelaySec = 0
    private lateinit var auto: AutoRoutine

    override val initialAlliance: Alliance get() = Alliance.RED

    // Poses (x, y, heading°) in RED coordinates.
    private val poses get() = alliance.poses()
    private val start get() = poses.of(48.0, 9.0, 180.0)
    private val gardenSweep get() = poses.of(10.0, 10.0, 180.0)
    private val crossToFarSide get() = poses.of(48.0, 124.0, 90.0)
    // Not 129: the FLOWER stopped the old test chassis at y ≈ 128.8, short of where Pedro ends the path.
    private val intoFarFlower get() = poses.of(48.0, 128.0, 90.0)
    private val parkInLoadingZone get() = alliance.mirror(RobotConfig.Match.PARK_RED)

    override fun configure() {
        val follower = Constants.create(hardwareMap) { robot.hubPower.batteryVolts }
        drive = robot.register(MecanumDriveSubsystem(follower))
        localizer = robot.register(
            LocalizerSubsystem(
                follower,
                isFollowing = drive::isFollowing,
                onFault = { auto.cancel() },
                onStatusFault = {},
                startingPose = start,
                handoffAlliance = alliance,
            ),
        )
        auto = AutoRoutine(robot, localizer, ::requestOpModeStop, ::buildRoutine)
    }

    private fun gardenSweepPath(): Path = line(start, gardenSweep).linear(start, gardenSweep)

    private fun crossToFarSidePath(): Path = curve(
        gardenSweep,
        poses.of(26.0, 40.0, 0.0),
        poses.of(24.0, 108.0, 0.0),
        crossToFarSide,
    ).linear(gardenSweep, crossToFarSide)

    private fun intoFarFlowerPath(): Path = line(crossToFarSide, intoFarFlower).linear(crossToFarSide, intoFarFlower)

    private fun parkInLoadingZonePath(): Path = curve(
        intoFarFlower,
        poses.of(30.0, 126.0, 0.0),
        parkInLoadingZone,
    ).linear(intoFarFlower, parkInLoadingZone)

    private fun buildRoutine(): Command = logged(
        "Just Path routine",
        race(
            sequential(
                logged("Start delay", waitMs(startDelaySec * 1000.0)),
                drive.followCommand(gardenSweepPath(), name = "Garden sweep"),
                drive.followCommand(crossToFarSidePath(), name = "Cross to far side"),
                drive.followCommand(intoFarFlowerPath(), name = "Into far FLOWER"),
                drive.followCommand(parkInLoadingZonePath(), name = "Park in LOADING ZONE"),
                drive.holdCommand(parkInLoadingZone, name = "Settle in LOADING ZONE"),
                instant { robot.recordEvent("AUTO: complete") },
            ),
            logged("Routine time limit", waitMs(29_000.0)),
        ),
    )

    override fun onInitLoop() {
        if (driver.pressed(Button.DPAD_RIGHT)) startDelaySec = (startDelaySec + 1).coerceAtMost(10)
        if (driver.pressed(Button.DPAD_LEFT)) startDelaySec = (startDelaySec - 1).coerceAtLeast(0)
        telemetryBag.section("Auto") { put("start delay s", startDelaySec) }
    }

    override fun onStart() = auto.start()

    override fun onLoop() {
        auto.update()
        telemetryBag.section("Auto") {
            put("alliance", alliance.name)
            put("pose", drive.pose)
            put("mode", drive.driveModeName)
            put("routine running", auto.running)
        }
    }
}
