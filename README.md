# ftc-biobuzz

robot code for biobuzz. it's command based, using ivy for commands and pedro pathing for driving.

you need jdk 17. coding assistants: read [ai/AI-GUIDE.md](ai/AI-GUIDE.md), which has the full detail.

- [Make commands](#make-commands) · [Where stuff is](#where-stuff-is) · [Driver Station config](#driver-station-config)
- [How the code works](#how-the-code-works) · [Add a subsystem](#add-a-subsystem) · [Bind a button](#bind-a-button) · [Write an autonomous](#write-an-autonomous) · [Tuning values](#tuning-values)
- [Match controls](#match-controls) · [Robot setup](#robot-setup-in-this-order) · [Logs](#logs) · [Next season](#next-season)

## Make commands

```sh
make help         # list all the commands
make build        # build the apk
make test         # run the tests
make deploy       # put the code on the robot (use this one normally)
make install      # full apk install
make hot          # quick hot reload with sloth, teamcode only
make connect      # wait for the control hub to connect
make scrcpy       # show the control hub's screen
make pull-logs    # download the robot logs to robot-logs/
make pull-logs 2  # download just the newest 2 logs
make watch        # download and sum up each run as it ends
make viewer       # open Black Box to look at logs (http://127.0.0.1:8008)
make export MATCH="Playoff 3"  # one html file of a match to send to a teammate
```

`make deploy` figures out if it needs a full install or can just hot reload.

## Where stuff is

- [teamcode](TeamCode/src/main/): opmodes, subsystems, vision, and pedro config
- [core](TeamCode/src/main/kotlin/org/firstinspires/ftc/teamcode/core/): shared framework code

## Driver Station config

name every device exactly this in Configure Robot (names live in `RobotConfig.kt`).
Ports count from 0, the top one on the hub.

| Device | Name | Hub | Port |
|---|---|---|---|
| Front left drive motor | `frontLeftMotor` | Control | motor 0 |
| Front right drive motor | `frontRightMotor` | Control | motor 1 |
| Back left drive motor | `backLeftMotor` | Control | motor 2 |
| Back right drive motor | `backRightMotor` | Control | motor 3 |
| Aperture servo | `blockerServo` | Control | servo 0 |
| Hood servo | `hoodServo` | Control | servo 1 |
| Left turret servo | `turretLeft` | Control | servo 2 |
| Right turret servo | `turretRight` | Control | servo 3 |
| Left FLOWER servo | `flowerLeft` | Control | servo 4 |
| Right FLOWER servo | `flowerRight` | Control | servo 5 |
| Turret encoder (ELC V2, analog; Analog Input) | `turretEncoder` | Control | analog 0 |
| Pinpoint | `pinpoint` | Control | I²C bus 1 |
| Limelight (Ethernet Device) | `limelight` | Control | USB |
| Intake motor | `intakeMotor` | Expansion (address 2) | motor 0 |
| Transfer (feeder) motor | `transferMotor` | Expansion (address 2) | motor 1 |
| Shooter motor | `shooterMotor` | Expansion (address 2) | motor 2 |

Code paths are relative to `TeamCode/src/main/kotlin/org/firstinspires/ftc/teamcode/`.

## How the code works

- **A subsystem is one mechanism** (intake, transfer, shooter, turret, drive).
  It owns its motors and sensors and keeps a *target*, like `power = 0.0`.
- **A command is something a subsystem is doing** ("collect", "follow this
  path"). One command per subsystem at a time, and **the newest one wins**.
- **A default command** is what a subsystem does when nothing else uses it
  (stick driving, aperture closed). It comes back by itself.
- **Every loop:** subsystems read sensors (`periodic()`) → buttons start and
  stop commands → commands set targets → subsystems write to hardware
  (`writeHardware()`). Commands never touch a motor.
- **Autos are commands glued together:** `sequential(a, b)`, `parallel(a, b)`,
  `race(a, waitMs(2000.0))` for a timeout.

Commands come from [Ivy](https://pedropathing.com/docs/ivy), paths and driving
from [Pedro Pathing 3](https://pedropathing.com/docs/pathing).

## Add a subsystem

```kotlin
class LiftSubsystem : SubsystemBase("Lift") {
    private lateinit var motor: DcMotorEx
    var power = 0.0
        private set

    override fun init(hardwareMap: HardwareMap) {
        motor = hardwareMap.get(DcMotorEx::class.java, RobotConfig.Lift.MOTOR).apply {
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }
    }

    override fun writeHardware() { motor.power = power }

    fun raise(): Command = logged(
        "Lift raise",
        infinite { power = 1.0 }.requiring(this).setEnd { power = 0.0 },
    )

    override fun onCommandFault() { power = 0.0 }
    override fun stop() { power = 0.0; motor.power = 0.0 }
}
```

- Put the device name in `RobotConfig.kt` and the README list.
- Register it in the op-mode's `configure()`: `val lift = robot.register(LiftSubsystem())`.
- Public read-only values (`var x … private set`) are logged automatically.
- Wrap commands in `logged("Name", …)`: if one crashes, only it stops.
- `setEnd` may only make things safe (power 0, aperture closed). It can run
  twice or without a start.
- Never write `TODO()`: it ends the op-mode. Use `error("…")`.

## Bind a button

In `configure()` / `configureTeleop()` (PS5 names only):

```kotlin
operator.button(Button.R1).whileTrue(intake.collect())       // runs while held
driver.button(Button.CROSS).onTrue(lift.raise())             // starts on press
operator.trigger { operator.r2 > 0.5 }.whileTrue(…)
```

`TeleOpBase` already binds Triangle (reset heading: face away from your
alliance wall first), Circle (field-centric toggle) and stick driving.
Teleop starts at the pose auto ended at, or assumes the park pose and says so
in Health.

## Write an autonomous

Copy `opmodes/skeletons/ExampleAuto.kt`; it already handles the start pose,
start delay (dpad in init), timeouts, faults and parking. Write poses in RED
coordinates through `alliance.poses()`; the BLUE class only overrides
`initialAlliance`.

- `drive.followCommand(path)` ends at the path's end, **not** when the robot
  arrives. Add `drive.holdCommand(pose)` when arrival matters.
- Every path gives up after 5 s and the auto moves on, so a wall can't hold it
  up. Longer path: `followCommand(path, timeoutMs = 8000.0)`.
- Timeout: `race(step, waitMs(ms))`. Marker part-way along a path:
  `deadline(drive.followCommand(path), sequential(waitUntil { drive.pathProgress() >= 0.5 }, instant { … }))`.
- Turn along a path with `.linear(a, b)`, keep a heading with `.constant(a)`.
- Every auto ends parked at `RobotConfig.Match.PARK_RED` (mirrored).

## Tuning values

Tunables live in `@Configurable` objects (`IntakeConfig`, `TurretConfig`, …)
and Panels (`http://192.168.43.1:8001`) edits them live. **Nothing is saved:**
when a value is right, type it into the code.

## Match controls

**Red Teleop** and **Blue Teleop** are the same but for the alliance. The
turret tracks our goal by itself. With no goal in view it aims by odometry
once the pose is known (from auto or the HIVE tags), else it holds its direction.

| Driver (gamepad1) | Action |
|---|---|
| Sticks | drive (left) and turn (right), field-centric |
| Triangle | reset heading: face away from your alliance wall first |
| Circle | field-centric on/off |
| R2 (hold) | intake and feeder forward (R2 does nothing while a shot waits to fire) |
| L2 (hold) | intake and feeder backward |
| R1 | FLOWER mechanism down/up; it goes up by itself 1 s after you stop intaking |
| Cross | shoot; keep holding to keep feeding. Only in the shoot zones, the 36 in along the audience and far walls: elsewhere the screen says `OUTSIDE SHOOT ZONE` |
| Dpad right / up / down | mark the last shot made / too high / too low, for the log |

| Operator (gamepad2) | Action |
|---|---|
| Triangle or L2 | shoot, same as the driver's Cross |
| R2 | override shot: only waits for the flywheel, not for aim or the robot to stop, and works outside the shoot zones |
| Right stick X | turn the turret by hand, over the camera |
| Cross | keep the flywheel spinning between shots on/off (starts on) |
| Square (hold) | intake forward |
| Circle (hold) | intake and feeder backward, aperture open |
| Dpad right / R1 / L1 | mark the last shot made / too high / too low |

- A shot fires once the robot is still, the flywheel is at speed and the turret
  is on the goal; the screen says what it is waiting for. No shot, override
  included, fires with the turret more than 15° off its aim.
- Both gamepads share one shot: a press while it is feeding does nothing.
- **Gamepad1 buzzes** while a shot waits for the robot to stop, twice when the
  shot is done, and once for 2 s if odometry is lost. Driving is then
  robot-centric for the rest of the run, and the screen says so.
- **Gamepad2 buzzes** when the camera finds the goal again.

## Robot setup (in this order)

1. **Config.** Name every device as in the README. A missing name is listed
   at init.
2. **Drive motors (on blocks).** AutoTune (`http://192.168.43.1:10158`) →
   **Mecanum Tuner**. Fix directions in `pedro/Constants.java`, not by rewiring.
3. **Pinpoint.** Power on with the robot still (it calibrates then). Push it
   by hand in **Drive Only**: forward is +x, left is +y, CCW raises
   heading. If not, run **Pinpoint Tuner** and paste into `localizerConfig`.
4. **Driving (slow, on carpet).** Check stick signs and field-centric in
   Drive Only.
5. **Foresight Tuner** (clear carpet, full battery). Paste the Java tab into
   `foresightConfig` (last done 2026-12-19). Then run AutoTune's **Tests** (Line before Curve).
6. **Mechanisms.** If a motor runs backwards, change its `direction` in its
   subsystem's `init`. Tune powers in Panels.

### Limelight

USB-C into the Control Hub's USB 3.0 port; in Configure Robot, Scan and name
the Ethernet Device `limelight`. Set up pipeline 0 at
`http://limelight.local:5801`: AprilTags, family 36h11, marker size
**82.55 mm**, ID filter `30-45`, **Full 3D on**, low exposure. Leave the robot
camera pose unset. **Vision Test** shows every tag and the goal it picks;
raising a tag must make its `ty` grow. The mount numbers in
`RobotConfig.Turret` are from CAD; tape-measure them on the robot.

### Turret

The turret servos are positional (goBILDA Servo Programmer); in the
configuration they are **Servo**. Calibrate in **Turret Test** (operator,
gamepad2): turn it to face the front and press Touchpad to make that 0° (L1/R1 fine-tune `forwardPosition`), so 0° is the
robot's front; dpad down must face 90° left, else fix
`degPerPosition`, and `measured deg` (the encoder) must read +90, else flip
`encoderReversed`. Touchpad also zeroes the encoder. Cross tracks a tag,
Square stops. Copy the values into `TurretConfig`.

### Shoot Test

The robot can't drive. Gamepad1: Triangle flywheel on/off (`ShooterConfig`
default RPM and hood), R1/L1 held intake forward/backward, R2/L2 held feeder
forward/backward (both full power), Cross aperture open/closed.

### Shot Tuning

The robot can't drive; the turret tracks the goal for the camera's distance.
Gamepad1: Triangle flywheel on/off, dpad up/down RPM ±50, dpad right/left
hood ±0.01, Cross burst, Circle abort, Square marks the last burst as all 4
in (a `MADE` event in the log), L3 tracking on/off, left stick X turns the
turret, R3 loads the fitted RPM and hood, R1/L1 (held) intake forward/backward,
R2/L2 (held) feeder forward/backward (aperture stays closed). After a burst the screen
shows the distance and aim error. Settings are in
Panels (`ShotTuningConfig`).

## Logs

Every op-mode records a `.wpilog` on the hub automatically (30 kept).

- `make pull-logs 2` downloads the newest two (usually auto + teleop) into
  `robot-logs/`.
- `make watch` does that by itself while you test: after each run it downloads
  the log and prints its length, battery, loop speed and problems.
- `make viewer` opens Black Box at `http://127.0.0.1:8008`: field playback,
  graphs, commands and events on one timeline.
- `make export MATCH="Playoff 3"` puts a labelled match in one file in
  `robot-logs/shared/`. Teammates just open it in a browser.
- AdvantageScope also works: put `Field/Robot` on a 2D FTC field (not `pose`,
  whose inches it reads as metres).

| Symptom | Look at |
|---|---|
| Op-mode stopped | Driver Station error, `LOOP CRASHED` event, battery |
| A mechanism stopped / auto skipped a step | `COMMAND FAULT` / `SUBSYSTEM FAULT` events, `FAIL` in `commands/events` |
| Auto did the wrong thing | `commands/events` and `commands/active` at that moment |
| Path stopped short | `PATH TIMEOUT` event (took over 5 s), `follow/translationalErrorIn`; add a `holdCommand` |
| Wrong only on BLUE | a pose or heading not going through `alliance` |
| Paths refuse to start | A localizer fault |
| Drifted | small `follow/translationalErrorIn` = odometry, large = following |
| Driving robot-centric unexpectedly (long buzz, `ODOMETRY LOST` on screen) | `LOCALIZER FAULT` event |
| Field-centric wrong | `Localizer/poseSource` ASSUMED_PARK: square up and press Triangle |
| Slow loop | `loop/windowMax/` phase peaks |

Swap batteries below 12.0 V resting.

## Next season

Keep `core/`, the drive, localizer and Limelight; replace the mechanisms,
vision and op-modes. Set `RobotConfig.Field` from the game manual, and re-run
AutoTune whenever the chassis, weight, wheels or odometry change.
