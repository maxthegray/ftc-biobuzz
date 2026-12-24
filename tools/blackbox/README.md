# Black Box

An offline WPILOG viewer for this robot. Python 3.10+ and a modern browser
are the only runtime requirements. There are no packages to install or
internet services to connect to.

From the repository root:

```sh
make viewer
```

Open <http://127.0.0.1:8008>. The newest run opens on its own. Choose another
from `robot-logs/`, including its subdirectories except `robot-logs/archive/` (move runs there to hide them), or use **Open WPILOG** for
another file. Imported files are temporary copies removed when the server
stops; original logs are never modified. The viewer does not connect to the
robot: run `make pull-logs` as usual and new runs appear within a few seconds,
marked NEW. If you were looking at the newest run, the newly pulled one opens.

The run list is grouped by day and shows each run's time from op-mode start
to its last record. Runs that never left init, or stopped within 5 s of start,
are hidden behind **Show** (a run you open stays listed). Lengths come from a
header-only scan of every log in the background when the server starts, about
10 s for 300 MB.

## Matches, practice and tests

- Every run is a **match**, **practice** or a **test**; **All / Matches / Practice
  / Tests** above the list filters by that, together with the search box (run names,
  match names and notes) and the short-run toggle. Until labelled, a diagnostic
  op-mode is a test and anything else is practice (`runType()` in `viewer/labels.mjs`).
- **+ Competition** beside a day marks it as a competition. Black Box then
  suggests its matches, dashed and named Match 1, 2, … in time order: an auto that
  ran for at least 5 s, the teleop opened within 2 min of the auto's log ending, and
  any teleop restart as close behind. **Confirm** saves one; **×** labels its runs
  practice, so it isn't suggested again. Nothing is suggested until every run of the
  day is measured. Only the time between logs counts, so a hub clock that is
  steadily off doesn't matter.
- A match's runs stay together under its heading (short ones too), with its note.
  **⋯** there changes its name (any text, like "Qual 9"), alliance and note, or
  deletes the match; its logs stay.
- After an event, `uv run tools/blackbox/match_video.py matches <season>/<event code> --save`
  names the matches from the official schedule instead ("Qual 9", "Playoff 3"). It goes by
  when each op-mode was started, so a hub clock that is steadily off doesn't matter, and
  it leaves names typed by hand alone.
- The flag on a run (hover it) labels it practice or test, moves it into one of
  that day's matches, or starts a new match with it.
- Labels are in `labels.json` in the logs directory, by log file name, so a run
  moved to `archive/` keeps its label. Logs are never changed. `robot-logs/`
  isn't in git, so neither are the labels. If the file can't be read, the sidebar
  says so, labelling is off, and the file is left alone until it is fixed.
  Imported files can't be labelled and show only under All.

Alternate directory or port:

```sh
python3 tools/blackbox/log_viewer.py --logs /path/to/logs --port 8010
```

## Sending a match to someone

```sh
make export MATCH="Playoff 3"   # one match, about 3 MB
make export                     # every labelled match of the newest day that has any
make export MATCH="Qual 2" DAY=2026-12-20
```

writes one HTML file to `robot-logs/shared/`: Black Box with those runs inside. Send the
file; it opens in a desktop browser (Chrome, Edge or Safari 16.4+) without Python, a server
or internet. Firefox and phones aren't tested.

- `MATCH` is the name in Black Box; the newest match with that name unless `DAY` is given.
- It is a read-only copy of that moment: labels can't be changed, other logs can't be opened,
  and there is no 3D view. Export again after changing labels or `shots.json`.
- It holds every channel of those runs, their shot results and the match's note, and whoever
  has the file can read all of it. Other matches' names and notes are left out. Samples keep
  their exact times; decimals are rounded to 6 digits.
- A log that was moved to `archive/` is found; one that is gone is named and left out.

`export_matches.py` packs the viewer's own files, so changes to the viewer carry over. In the
copy `viewer/shared.mjs` answers the page's requests instead of the server (`state.shared`).

## Coordinates

The field uses `pose = [x inches, y inches, heading radians]` directly:

- Origin at the audience-left corner.
- +X right along the audience wall; +Y away from the audience.
- Heading zero along +X; positive headings counterclockwise.
- Arrows in the origin corner show +X and +Y. With the mouse on the field, the
  bottom right corner shows its coordinate.
- Field size comes from this checkout's `RobotConfig.Field.LENGTH_INCHES`.

`Field/Robot`, WPILib structs, the metres conversion, centre-origin shift,
and the quarter turn are not used. Rendering only maps Cartesian
coordinates to canvas pixels. Existing AdvantageScope output remains
compatible. Field size is not historical metadata in today's logs, so older
logs with different field dimensions need a future metadata addition.

When the robot's centre goes more than half an inch past a wall (for example an
op-mode that never set a starting pose), the view grows on that side by whole tiles
to hold the whole robot marker, at most one field length past each wall. Corners
over a wall don't count: the marker isn't a measured footprint, so near a wall they
always are, and they may be cut off. The view stays square. The field keeps its outline;
the area outside it is hatched. A pose past that limit is shown as an arrow on
the edge of the view. The view is fixed for the run, so it doesn't move while
scrubbing.

**BIOBUZZ** in the field's **View** menu (on by default, saved) draws this
season's elements: red and blue alliance walls, LOADING ZONES (A5, F2),
GARDENS (A1, F6), the HIVE frame and both HIVES with their CELLS, the four
FLOWERS, and tile names A–F / 1–6. Positions come from the 2026-27 manual
(TU04) Section 9 and the Event Field Setup Guide, with the manual's ±1 in.
tolerance; each number and its figure is listed in `viewer/field-elements.js`.
The raised CELL of each HIVE is drawn solid: as the camera last saw it (see HIVE tips), else from
`Hive/<RED|BLUE>/state` when the log has it, otherwise the match setup (red audience, blue far), dashed.

Without it the grid is season-neutral. The robot is a 16 in marker (chassis outline,
wheel pods, heading line from the centre to the front), not a measured
footprint. The faint trail is the recorded run and
the solid trail its elapsed portion, not a planned path; with View → Fade path
(on by default) only its last 3 s of driving show (parked time
doesn't count), fading behind the robot, and the faint trail only the run still
ahead
(`TRAIL_SECONDS` in `core.mjs`). Drawing uses a reduced trail; the coordinate readout always uses the full
pose series.

A yellow bar across the robot's front means the FLOWER mechanism is down
(`Flower/collecting`). That is what the code asked for, not a measurement: in
Playoff 3 on 2026-12-20 the arm rose 2.7 s after it was told to.

### HIVE tips

`hive.py` works out which CELL of each HIVE is up from the height of the tags the camera saw, in
teleop and autos, for both alliances: a raised CELL's row reads 45 to 51 in and a lowered one's 33
to 38, so either CELL in view is enough. In the four 2026-12-20 matches with logs it finds the 18
tips in the official scores and no others.

- The map changes CELL when the camera sees the tip, `Hive/<RED|BLUE>/raised` can be graphed, each
  tip is a line in Events, and the **HIVE tips** tile counts them.
- The last row under the timeline has a triangle in the alliance's colour for each, up when the far
  CELL went up and down for the audience one. Click it to go there.
- The camera only sees a tip while it looks at that HIVE. The line before a triangle is how long it
  hadn't, and past 1 s the event says "between 10.0 and 21.0 s". The HIVE could also tip twice in
  such a gap, which shows as nothing.
- A run's tips are those since its op-mode started, so one between auto and teleop is in neither.
- When over a fifth of the heights fit neither a raised nor a lowered CELL (the turret tests of
  2026-12-01, cause unknown), nothing is shown.

### Which balls went in

With results for a run, each ball crosses the map as the run plays. It leaves the turret at
the time given for it and moves in a straight line, along the logged turret angle and as far
as the CELL was. Only the launch is real: every ball takes 0.7 s, and the line is where the
turret pointed, not the ball's path. Its trace turns green if it went in, red with a cross
if it missed, grey if unclear, and fades in 1 s. A count such as **4/4** stays where the
burst was fired; hover it for the burst's numbers and how any missed, click it to go there.
The same results are a row under the timeline, the **Shots in** tile and the right of
each `BURST` line in Events. **View → Shots** (on by default, saved) hides them on the map.

Results come from `shots.json` in the logs directory, by log file name; `viewer/shots.mjs`
describes it. It is written by hand or by `match_video.py mark`, never by Black Box; reopen the run
after changing it. The `match-shots` skill (`.claude/skills/match-shots/`) reads a match's
shots off the event's stream; each call is made by eye. A burst with no balls listed fired nothing and isn't on the map. One
that isn't in the file is "not marked": unknown, never a miss. Bursts marked on a gamepad
(`MADE`, `HIGH`, `LOW`) show the same way, as one ball, unless the file has them. That ball,
like any with no launch time in the file, leaves when its burst starts. Shot Tuning logs no
pose, so its marks show everywhere but the map. `robot-logs/` isn't in git, so neither are
the results.

## Controls

- Three tabs with fixed layouts: **Field** (field, graphs, gamepads, run
  summary; click **Gamepads** to open it), **Signals** and **Events** (commands and
  the event list). All share playback time and the same graphs. The field is
  as large as the window's height allows; columns stack on narrow windows.
  Graph selections and the field's **View** options are saved in this browser.
- The sidebar lists each run's start time, op-mode and length; hover one for
  its file name and size. The folder icon opens a WPILOG from anywhere.
- Signals starts with one large graph. **+ Graph** adds another (up to eight);
  × beside a graph removes it. With several graphs, the expand icon temporarily
  fills the Signals view with one; the same icon restores the others. Hover any
  icon for its name.
  Existing saved graphs are retained when upgrading from the earlier viewer.
- The sun or moon in the sidebar switches the theme. The choice is saved
  in this browser; until you pick one, the viewer follows the system setting.
- Every time shown counts from the op-mode `start` event, like the driver
  station; init time is negative and hovering the clock shows the log time.
  A run is opened at its start.
- Drag the playhead on the timeline, click a graph, event, or command bar to seek.
- Click the field to jump to when the robot was there. If it passed that spot
  more than once, the note says how many times and each click goes to the
  next pass.
- Play at 0.25–4×. Space toggles playback when focus is outside a control.
- Left/right arrow steps 20 ms; Shift+arrow steps one second.
- Each graph's **⋯** menu has Overview, Drive, Timing, Shooter, Turret and Vision presets for its own
  signal layers. Applying a preset replaces that graph’s selection. Click a
  graph's **+ Signal** button to browse expandable folders (for example,
  `Drive → motors → leftFront → power`) or search full channel paths and the
  plain descriptions shown on hover (`viewer/channel-notes.mjs`; add a line there
  for a new channel). **Rarely needed** at the bottom holds settings, loop timing
  details and anything that never changed in the run; search still finds them.
  Arrays such as `pose` expand into named components. Escape closes the
  picker, and **Clear graph** empties that graph. Each graph supports up to
  eight overlaid signals. Signals with matching units share a scale; each
  unit gets its own, alternating left and right (L, R, L2, R2, … in the
  legend). Past two scales, each scale's numbers take its first signal's color. Checkboxes hide individual
  layers; × removes them. Missing channels stay labeled when switching logs.
  `velocity` also has a derived **Speed** component, √(vx² + vy²).
- Click a signal's name in the legend, or double-click its line, to highlight
  it: the other signals dim, and its max and min in view are marked on the
  graph and listed under its name. Click either to jump there. Click the name
  again, double-click away from the lines, or press Escape to clear.
- **+ State** in the **⋯** menu adds state lanes below a graph: strings, booleans, integer
  states, or individual gamepad buttons. Commands appears under the first
  graph by default. Each lane shares the graph's time axis, zoom, and cursor;
  click to seek and hover to inspect a state. Lane selections are saved.
- Under the field, a warning names hardware trouble at the playhead: Camera
  unplugged (`Limelight/connected` false after it first connected, or never
  connected), Odometry fault (`Localizer/faulted`), Robot-centric fallback
  (`Drive/odometryFallback`) and Turret not following (`Turret/encoderFault`).
- Under the field, one line describes the shot at the playhead:
  - red **NOT FEEDING**: what it is waiting on (robot moving, flywheel slow, fast or
    settling, turret off or settling, no goal, goal not centred, pose unknown, outside
    shoot zones);
  - orange **KINGSHOT TRIGGERED**: it feeds anyway, and the reasons are what a normal
    shot would still be waiting on (**KINGSHOT WAITING** until it feeds, as it still needs
    the flywheel; an auto's shot forced at its time limit is orange too);
  - green **SHOOTING**, or **KINGSHOT · ready anyway** from when a normal shot would
    have fed too. It stays green for the rest of that shot, through the rpm dips.

  While a kingshot feeds, the right end says how much time it **saved**: from when it fed
  until a normal shot would have. "So far" means a normal shot still wouldn't feed. The
  flywheel slowing from the kingshot's own balls doesn't count against the normal shot.

  The Feeder's row on the timeline is red (Waiting) wherever a shot waited; hover one
  for its reasons. The robot logs these as `Transfer/shot`, `waitingOn` and `skipping`
  since 2026-12-22; for older logs `feed_wait.py` rebuilds them from the turret,
  flywheel, camera and speed channels with the rules the robot had on 2026-12-20.
- Under the field, a column per subsystem shows its status, and the timeline has
  a row per subsystem for the whole run (click a bar to jump there).
  `status()` in `log_viewer.py` derives them from each subsystem's own channels:
  Drive (Following path, Holding pose from `driveMode`; Driving over 2 in/s or
  0.3 rad/s from `velocity`; else Still; Pushed when it moves over 5 in/s or
  0.5 rad/s after 0.75 s with no drive power, longer than it coasts, which needs
  no wheel encoders; in teleop, where `driveMode` is TELEOP, only Pushed, else
  OK), Intake (Intaking, Ejecting from
  `Intake/power`), Feeder (Feeding; Firing with the aperture open; Reversing;
  Waiting while a shot isn't feeding yet),
  Shooter (Spinning up, Ready from `Shooter/atSpeed`, Shooting while the
  aperture is open and the shot isn't waiting, from `Shooter/targetRpm`) and Turret (Camera aim, Odometry
  aim, Seeking, Holding from `Turret/aimMode`; Locked when `Turret/onTarget`).
  Seeking is `MANUAL`: Red Teleop's scan, another op-mode's operator stick.
  **Status** in **View** toggles the columns. Commands stay in the graph's
  Commands lane.
- **Turret** (shown when the log has turret channels) draws the turret on the
  robot and a solid ray from its axis (26 mm ahead of the robot's centre)
  where the camera points. With the turret encoder in the log
  (`Turret/measuredDeg`) that is `Turret/angleDeg`, the measured angle. Older
  logs use what the servos were told, up to 10° off under load:
  `Turret/servoPosition` back through the logged `forwardPosition` and
  `degPerPosition`, then the robot's servo model (the logged `servoLagMs`
  delay, then `maxTurretDegPerS`). While the camera sees the goal, a
  dashed line runs to it along `Turret/goalAngleDeg`, ending in a dot at
  `Turret/goalDistanceIn` when that is known; the corner readout gives both
  angles (degrees CCW from the robot's front) and the distance. Every
  AprilTag in the Limelight frame is drawn too, from where the robot and
  turret were when the image was taken (`Limelight/frameAgeMs` earlier): a
  labelled square where the Full 3D solve placed it, or a dotted ray along its
  `tx` without one. Tags off the camera ray mean the turret is off target.
  Until `0073b0d` (2026-12-21) the robot aimed by the camera's `tx`, so in those logs the dashed
  line falls about a quarter short of the tags' middle, measured from the camera ray.
- **Start** in the field's **View** menu shows where the run's pose began. When the robot
  started somewhere other than where the op-mode assumed (Turret Test assumes
  the field's centre facing +X), type the real start X, Y and heading: the
  whole path, the turret and the tags move rigidly with it. Reset puts back
  the logged pose. Only the open run moves; nothing is saved.
- **Shots** in the Events filter shows only the shots: how long each waited, for
  what, and how the feed went (`ai/LOGGING.md`, Shots), plus made/high/low marks and
  what went in.
- The Commands view (Events tab) has a bar for each execution and the
  playback cursor; click a bar to seek. Instrumented logs use the recorded
  executions; older logs fall back to spans derived from the sampled active
  set, labelled "sampled", whose edges are only as exact as the sampling.
- Graphs follow playback: every graph shows the same fixed window (10 s by
  default) with the cursor two thirds across, so a short run and a long one
  read the same. **5 s / 10 s / 30 s / All** beside **+ Graph** pick the
  window, and the choice is saved; All is the whole run. Scrolling over a
  graph zooms; while following it changes the window length and keeps
  following. Dragging pans and detaches the graphs where you leave them;
  **Follow playback** (or F) puts them back on the cursor. While detached, a
  soft band under the field path marks the stretch the graphs show. Hovering a
  graph draws a crosshair on all of them and lists that graph's values at the
  pointer. The timeline always spans the complete run.
- **Check faults** in the playback bar scans the run for moments worth a
  look. It is off when the viewer opens, so nothing is drawn until you ask.
  The rules use channels already logged: battery under 9.5 V (a fault under
  8 V; readings of 1 V or less are ignored as dead), loops over 50 ms
  (skipping the two startup loops), `<Subsystem>/connected` going false
  after it was true, `Localizer/faulted`, `Drive/odometryFallback`, pose
  jumps over 3 in between samples (not the reset as the op-mode stops),
  fault events, failed commands, lost command records, a cut-off log end,
  and traction (see **Traction**). Spans closer than a second merge
  (battery: five seconds, one per stretch of hard driving); the time listed
  is only the time actually past the threshold, with how many dips merged.
  While on, they
  show as marks on the timeline, faint bands on every graph and squares on
  the field where the robot was, and the Faults list joins every tab; its
  buttons filter by kind. Solid marks are faults, hollow ones are warnings. It stays on as you switch runs. Click the
  button again to turn it off. `[` and `]`
  step to the previous and next one, turning it on first if needed.
  Rules live in `problems()` in `log_viewer.py`; a log without a channel
  just has no problems of that kind.
- **Overlay runs** in the header lays up to four other runs over the open
  one, lettered B–E (the open run is A). The picker lists runs of the same
  op-mode first; the **+** on a run in the sidebar overlays it directly and
  shows its letter once it is on. On the field each run has its own color:
  its path, the part played so far, and its robot at the cursor tagged with
  its letter. On graphs a line's color stays its signal's and each run draws
  its own dash pattern, shown on its chip; the legend, hover tooltip, pose
  readout and summary tiles give every run's value by letter. The overlay
  bar under the playback controls has a chip per run with show/hide, its own
  shift in seconds and remove, plus the alignment for all of them: op-mode
  `start` event (default), first movement (more than an inch), or log start.
  Each discrete lane gets a thin strip per shown overlay under the open run's
  strip, lettered in the margin: the same value has the same color in every
  strip, and the lane's header and hover list every run's value. Overlays
  stay when you open another run; opening one of them drops it from the
  overlays. Events, commands and gamepads show the open run only.
- Current command logs show instrumented commands only. Missing commands
  may be unlogged; lost-record counts and incomplete log tails are surfaced.
  The Commands lane has a row per command name, its runs drawn as bars, from
  the recorded active set (concurrent commands each on their own row); hover a
  row for its run. It does not infer activity for unlogged commands. Event messages
  stay in Events rather than being drawn as continuously active states.
- Legacy logs show sampled active commands without lifecycle bars. A command
  finishing does not prove physical arrival. Suspensions are visible in the
  event list and active text; bars span the entire execution, including pauses.
- Selected scalar graphs, field, driver inputs, and events share one clock.
  Events combine recorder and command channels. Fault totals count records,
  not distinct root causes. Large event lists show up to 500 near the cursor.
- There is no camera-video replay, desired-path overlay or live tuning.
  Problems are fixed threshold rules, not a diagnosis of the cause.
- The parser supports the types this recorder emits; it does not decode
  arbitrary WPILib structs. Logs without raw `pose` still open but have no
  field playback.
- File limit: 256 MiB. Parsing happens in the local Python server, which
  keeps up to six decoded runs while their files total 64 MiB (decoded, a
  run takes about 8× its file size), so overlays of long teleop runs may be
  re-parsed when you add signals. Large files can take several seconds and use much
  more RAM than their on-disk size. Playback channels and selected graphs
  are transferred in full; this is not a streaming large-log database.
- Run dates come from the filename's hub clock, which may be wrong.

## Battery

`battery.py` measures how much the battery sags per amp: the resistance of the
battery, its connector, the power switch and the wiring together. The hub
reads resting voltage − resistance × current.

- Current and voltage come from the Control Hub's own reading
  (`hubs/control/currentAmps` and `hubs/control/volts`, read back to back):
  everything it powers, mechanisms included. Expansion Hub readings are left
  out: it's unchecked whether the Control Hub's reading includes the power it
  passes through to them. If it doesn't, Expansion Hub loads that run while
  driving read as extra resistance.
- Older logs only have the drive motors' current, one motor at a time, and a
  `battery` reading every 250 ms. There the total needs all four motors read
  within 300 ms, other mechanisms go uncounted (one that runs while driving
  reads as extra resistance), and the timing mismatch makes the fit read low.
  The tile says "drive motors only".
- The resting voltage (what the battery would read with no load) is a 20 s
  rolling median, so a fresh charge settling or a weak battery fading during
  the run doesn't bias the fit. Resistance and resting voltage are refined
  together until they agree.
- It needs at least 20 totals of 10 A or more; lighter runs say "not enough
  driving load to measure". Light runs that just pass still read low, never
  high.
- The **Battery resistance** tile in the run summary shows it in mΩ, with
  the total current that would sag the run's lowest resting voltage to 8 V
  (brownout, an estimate). Overlaid runs show theirs, so runs on different
  batteries can be compared.
- Derived channels: `BlackBox/battery/currentAmps` and
  `BlackBox/battery/restingVolts` (graph it with `battery` to see the sag).
- There is no problem rule for it: what's normal depends on the battery,
  wiring and robot, so compare runs (overlays) instead. For reference,
  sensorbot runs (drive motors only) measured 60–110 mΩ ordinarily and
  400–535 mΩ on the runs that sagged to 5–6 V and cut off.

## Traction (wheels vs Pinpoint)

For logs with drive encoders (`Drive/motors/velocityTps`), the server compares
how fast the wheels say the robot moved with what the Pinpoint measured, in
the robot's frame. `traction.py` does the work; nothing is logged on the robot
for it.

- The wheel scales are fitted from each log: inches per tick forward, inches
  per tick strafing (mecanum rollers lose some), radians per tick turning. Each
  is the median ratio over samples where that axis moves, so hits and slips
  don't skew it. A log without enough strafing uses the forward scale; one
  without turning skips the turn term. The fit is in the run report as
  `traction`.
- Derived channels under `BlackBox/traction/`: `wheels` and `pinpoint`
  (`[forward, left, turn]`), `mismatchInPerS` (the difference, smoothed over
  5 samples; turn counts as the inches a wheel would travel),
  `thresholdInPerS`, and `wheelsMinusPinpointInPerS` (positive: the wheels
  outran the robot).
- **Check faults** looks at stretches where the mismatch stays over
  8 in/s + 25% of wheel speed for at least 0.1 s (stretches 0.5 s apart
  merge). Hard driving skids past that all the time, so only two kinds are
  reported. **Wheels slipping**: the wheels turned while the robot stayed
  put (under 6 in/s) for at least 0.3 s, as when pushing a wall or robot.
  **Pushed**: the robot moved without its wheels while the driver wasn't
  driving (mean wheel power under 0.1), as when hit or shoved. Wheels that
  stall against a wall agree with the Pinpoint and are not flagged.
- If wheels and Pinpoint disagree by more than 30% in ordinary driving (an
  encoder reversed or unplugged), the check reports **Traction check off**
  with the reason instead of flagging the whole run.
- Tuned on one run with known hits (two wall pushes and three kicks, all
  found, nothing else flagged); a soft push into a foot was not flagged.

## 3D field (experimental)

**3D ↗** on the field card opens `/3d` in its own tab: the run on a 3D model
of the BIOBUZZ field, for fun and for a feel of heights. The field, perimeter
walls, alliance areas, tape, HIVE frame, tilting HIVES (from
the camera, `Hive/<RED|BLUE>/state` or the match setup) and FLOWERS use the same numbers
as the 2D drawing (`field-elements.js`), as an approximate model. The robot is
a 16 in. box with its trail. Drag to orbit, right-drag to pan, scroll to zoom;
Audience, Red driver, Blue driver, Top and Chase set the camera.

It is kept apart from the viewer: only that page loads it and three.js
(vendored in `viewer/vendor/three`, see its README). The viewer's one link to
it is a `BroadcastChannel('blackbox')` message on every seek, so with **Sync
with Black Box** on the 3D tab follows the run and time open in Black Box; off,
it has its own run picker and playback.

## Development

`tools/blackbox/log_viewer.py` serves the UI and reuses `analyze_wpilog.py`. Browser
code is plain ES modules and Canvas; reload after edits. The server binds
only to `127.0.0.1`, exposes an allowlist of assets, and accepts same-origin
local requests. No cloud hosting or build step is needed.

All spacing, color, radius and type live in the token blocks at the top of
`viewer/style.css` (shared, light, dark); the canvases and the 3D page read the
same tokens. The accent is only for the active state, the primary action and
selection. Green and red only mean made and missed; faults and warnings are
`--warning`. Icons are in `viewer/icons.svg`. Type is the system font, with its
monospace for values and names from the log.

```sh
python3 -m unittest tools/logs/test_analyze_wpilog.py tools/blackbox/test_log_viewer.py tools/blackbox/test_traction.py tools/blackbox/test_battery.py tools/blackbox/test_match_video.py tools/blackbox/test_export_matches.py
node --test tools/blackbox/viewer/core.test.mjs
```

Node is needed only for the browser-math unit tests. Python integration tests
briefly bind a loopback HTTP server.
