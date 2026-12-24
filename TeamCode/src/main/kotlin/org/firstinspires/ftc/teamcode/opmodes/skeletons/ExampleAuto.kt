package org.firstinspires.ftc.teamcode.opmodes.skeletons

import com.pedropathing.api.Paths.line
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.deadline
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.Disabled
import org.firstinspires.ftc.teamcode.core.Alliance
import org.firstinspires.ftc.teamcode.opmodes.MatchAuto

/**
 * Minimal end-to-end auton: shoot the preload, drive out 24", settle, turn,
 * and drive back. Not game code; copy it as the skeleton for a real routine.
 *
 *  - [MatchAuto] does the rest: the subsystems, the start delay, aiming, and
 *    steps to shoot, collect and check the tip.
 *  - Poses are written once in RED coordinates (degrees); BLUE gets them
 *    mirrored. Bare headings go through [Alliance.mirror].
 *  - Paths come from Pedro's `Paths` API; `.linear(a, b)` turns along a path.
 *  - [steps] is plain Ivy composition: `sequential`, `race` for timeouts,
 *    `deadline` for a mid-path marker that fires once and is dropped if the
 *    path ends first. Waits and timeouts use Ivy's `waitMs`. Wrap a step of
 *    your own in `logged()`, so the log shows it.
 *  - One op-mode per alliance and routine: the BLUE one extends this one and
 *    overrides [initialAlliance].
 *  - Teleop starts at the pose this auto ends at. Match autos end at
 *    `RobotConfig.Match.PARK_RED`, the pose teleop assumes otherwise.
 *
 * Disabled: it needs real poses before it means anything.
 */
@Disabled
@Autonomous(name = "Example Auto", group = "Match")
class ExampleAuto : MatchAuto() {

    override val routineName get() = "Example Auto"

    override val start get() = poses.of(8.0, 56.0, 0.0)
    private val out get() = poses.of(32.0, 56.0, 0.0)
    private val outTurned get() = poses.of(32.0, 56.0, 90.0)

    private fun outPath(): Path = line(start, out).constant(start)

    private fun backPath(): Path = line(outTurned, start).linear(outTurned, start)

    override fun steps(): List<Command> = listOf(
        shootAt(start, "preload"),
        race(
            deadline(
                drive.followCommand(outPath(), name = "Drive out"),
                sequential(
                    waitUntil { drive.pathProgress() >= 0.5 },
                    instant { robot.recordEvent("AUTO: outbound midpoint") },
                ),
            ),
            waitMs(4_000.0),
        ),
        drive.holdCommand(out, name = "Settle at out"),
        drive.turnToCommand(alliance.mirror(Math.toRadians(90.0)), name = "Turn to 90 deg"),
        drive.followCommand(backPath(), holdEnd = true, name = "Drive back"),
    )
}
