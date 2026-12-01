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
make viewer       # open maxscope to look at logs (http://127.0.0.1:8008)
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
| Blocker servo | `blockerServo` | Control | servo 0 |
| Hood servo | `hoodServo` | Control | servo 1 |
| Left turret servo | `turretLeft` | Control | servo 2 |
| Right turret servo | `turretRight` | Control | servo 3 |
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
  (stick driving, blocker closed). It comes back by itself.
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
- `setEnd` may only make things safe (power 0, blocker closed). It can run
  twice or without a start.
- Never write `TODO()`: it ends the op-mode. Use `error("…")`.

## Bind a button

In `configure()` / `configureTeleop()` (PS5 names only):

```kotlin
operator.button(Button.R1).whileTrue(intake.collect())       // runs while held
driver.button(Button.CROSS).onTrue(lift.raise())             // starts on press
operator.trigger { operator.r2 > 0.5 }.whileTrue(…)
(driver.button(Button.CREATE) and driver.button(Button.TRIANGLE)).onTrue(…)
```

`TeleOpBase` already binds Triangle (reset heading: face away from your
alliance wall first), Create+Circle (field-centric toggle) and stick driving.
Teleop starts at the pose auto ended at, or assumes the park pose and says so
in Health. Controllers buzz at 1:00 and 0:20 left.

## Write an autonomous

Copy `opmodes/skeletons/ExampleAuto.kt`; it already handles the start pose,
start delay (dpad in init), timeouts, faults and parking. Write poses in RED
coordinates through `alliance.poses()`; the BLUE class only overrides
`initialAlliance`.

- `drive.followCommand(path)` ends at the path's end, **not** when the robot
  arrives. Add `drive.holdCommand(pose)` when arrival matters.
- Timeout: `race(step, waitMs(ms))`. Marker part-way along a path:
  `deadline(drive.followCommand(path), sequential(waitUntil { drive.pathProgress() >= 0.5 }, instant { … }))`.
- Turn along a path with `.linear(a, b)`, keep a heading with `.constant(a)`.
- Every auto ends parked at `RobotConfig.Match.PARK_RED` (mirrored).

## Tuning values

Tunables live in `@Configurable` objects (`IntakeConfig`, `TurretConfig`, …)
and Panels (`http://192.168.43.1:8001`) edits them live. **Nothing is saved:**
when a value is right, type it into the code.

## Match controls

Driver (gamepad1): sticks drive, Triangle resets heading, Create+Circle
toggles field-centric.

| Operator (gamepad2) | Action |
|---|---|
| Right stick X | aim the turret until the camera sees our goal; then the camera takes over |
| R3 held + right stick X | override the camera |
| R1 (hold) | collect (intake + transfer stage) |
| L1 (hold) | eject |
| Triangle | toggle flywheel pre-spin |
| R2 (hold) | dump the mag: feeds once the flywheel is at speed and the turret is on target |

R1 or L1 during R2 cancels the shot; press R2 again.

## Robot setup (in this order)

1. **Config.** Name every device as in the README. A missing name is listed
   at init.
2. **Drive motors (on blocks).** AutoTune (`http://192.168.43.1:10158`) →
   **Mecanum Tuner**. Fix directions in `pedro/Constants.java`, not by rewiring.
3. **Pinpoint.** Power on with the robot still (it calibrates then). Push it
   by hand in **Drive Only RED**: forward is +x, left is +y, CCW raises
   heading. If not, run **Pinpoint Tuner** and paste into `localizerConfig`.
4. **Driving (slow, on carpet).** Check stick signs and field-centric in
   Drive Only RED.
5. **Foresight Tuner** (clear carpet, full battery). Paste the Java tab into
   `foresightConfig` and set `FORESIGHT_TUNED = true`. Until then paths
   refuse to run. Then run AutoTune's **Tests** (Line before Curve).
6. **Mechanisms.** If a motor or servo runs backwards, add its name to
   `REVERSED` in its subsystem. Tune powers in Panels.

### Limelight

USB-C into the Control Hub's USB 3.0 port; in Configure Robot, Scan and name
the Ethernet Device `limelight`. Set up pipeline 0 at
`http://limelight.local:5801`: AprilTags, family 36h11, marker size
**82.55 mm**, ID filter `30-45`, **Full 3D on**, low exposure. Leave the robot
camera pose unset. **Vision Test** shows every tag and the goal it picks;
raising a tag must make its `ty` grow. The mount numbers in
`RobotConfig.Turret` are from CAD; tape-measure them on the robot.

### Turret

- **Power the robot on with the turret facing forward.** That's the encoder's
  zero. To re-zero without a power cycle, face it forward and press Triangle
  in Turret Tuning.
- Dpad left must turn it counterclockwise (seen from above); if not, add a
  servo to `REVERSED` in `TurretSubsystem`.
- Tune in **Turret Tuning** (bench, printed tag): raise `kS` until a small
  error just moves it, raise `kP` until it snaps on, back off at the first
  overshoot, add `kD` if it rings. Then in **Turret Test**, spin the robot
  while tracking and adjust `maxTurretDegPerS` (tx lags → lower, leads → raise).
- The encoder enforces `TRAVEL_DEG`; at a limit the turret swings the long
  way round (`aimMode` `UNWIND`). Without the encoder there are no limits:
  don't spin the robot more than the cables allow.

### Shot table (Shot Test)

Operator: Triangle flywheel, dpad up/down RPM ±100, R1/L1 ±10, dpad
right/left hood ±0.005, Cross fires one ball, Circle = made, Square = missed.
At 4–5 distances, try RPM/hood pairs, mark every shot, then `make pull-logs`
and read the `SHOT FIRED … / SHOT MADE` events. Add the best made shot per
distance to `ShotModel.table` as `ShotPoint(distance, rpm, hood)`.

## Logs

Every op-mode records a `.wpilog` on the hub automatically (30 kept).

- `make pull-logs 2` downloads the newest two (usually auto + teleop) into
  `robot-logs/`.
- `make viewer` opens MaxScope at `http://127.0.0.1:8008`: field playback,
  graphs, commands and events on one timeline.
- AdvantageScope also works: put `Field/Robot` on a 2D FTC field (not `pose`,
  whose inches it reads as metres).

| Symptom | Look at |
|---|---|
| Op-mode stopped | Driver Station error, `LOOP CRASHED` event, battery |
| A mechanism stopped / auto skipped a step | `COMMAND FAULT` / `SUBSYSTEM FAULT` events, `FAIL` in `commands/events` |
| Auto did the wrong thing | `commands/events` and `commands/active` at that moment |
| Path stopped short | `follow/translationalErrorIn`; add a `holdCommand` |
| Wrong only on BLUE | a pose or heading not going through `alliance` |
| Paths refuse to start | `FORESIGHT_TUNED` false, or a localizer fault |
| Drifted | small `follow/translationalErrorIn` = odometry, large = following |
| Driving robot-centric unexpectedly | `LOCALIZER FAULT` event |
| Field-centric wrong | `Localizer/poseSource` ASSUMED_PARK: square up and press Triangle |
| Slow loop | `loop/` phase maxima |

Swap batteries below 12.0 V resting.

## Next season

Keep `core/`, the drive, localizer and Limelight; replace the mechanisms,
vision and op-modes. Set `RobotConfig.Field` from the game manual, and re-run
AutoTune whenever the chassis, weight, wheels or odometry change.
