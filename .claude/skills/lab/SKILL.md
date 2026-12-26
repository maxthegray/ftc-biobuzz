---
name: lab
description: Use when the user is with the robot and wants to work on it live - "I have the robot", "lab session", "let's tune", "let's do this now", "tune the turret" or "tune the flywheel" - or wants runs watched or Panels values changed while they drive.
---

# Lab session

The user drives. You say what to run, read every run's log, and change the numbers.

## Safety

You can't see the robot or who is next to it.

- The user starts and stops every op-mode on the Driver Station. Never use Panels' OpMode Control or Gamepad, or start one any other way.
- Change a value or deploy only after the user says the robot is stopped, or parked with everyone clear. A log that stopped growing, or a run that should be over, doesn't count: ask.
- While they drive, only watch.
- One value at a time. Say it first: `leadMs 210 → 230`.
- Ask before each change to a limit, position or direction: `minDeg`, `maxDeg`, `maxShotOffDeg`, `forwardPosition`, `degPerPosition`, `encoderReversed`, any `*Position`, anything in `DriveConfig`.

## Start

1. `later +robot`, then agree on one item; "start +robot 1" means the first one there. Say its title and use its `#id` from then on, since the numbers move as items close. Read it in full (`later '#160'`) with the items it unlocks: they say what passing means.
2. If #188, "pull the missing match logs first", is still open, do it before INIT on anything: the hub keeps 30 logs, and every INIT deletes its oldest.
3. `make connect`. You need internet while the Mac is on the robot's Wi-Fi: iPhone by cable with Personal Hotspot on, or the hub on USB (then Panels isn't at its usual address).
4. Ask whether the robot has the current code; if not, use the `deploy` skill.
5. Run `make watch` in the background with the Monitor tool, so each finished run reaches you.
6. Open `http://192.168.43.1:8001` in Chrome (claude-in-chrome tools). First time in a session, prove edits arrive: `cameraDeadbandDeg` 1.0 → 1.1, a short run, check the log, put it back.

## Each run

1. Tell the user the op-mode, the moves, how long, and what passing looks like.
2. When the run arrives, check the value it really ran with: `--channel Turret/config/leadMs --stats`. Only `TurretConfig` is in the log; reload Panels to check the others.
3. Measure with narrow queries (`ai/LOGGING.md`), on the same kind of moment each time. Which way to turn a number is in `ai/OPERATIONS.md`: section 9 turret, section 11 shots.
4. Answer in a few lines: what happened, the number, the next change.

Logs don't show whether balls went in: ask ("3 of 4, all short").

**Parked** (flywheel spinning, turret holding on a tag): several values can be tried in one run. `make pull-logs 1` works mid-run; the log is about a second behind. Note the time of each change.

**Better or noise?** Repeat a run two or three times before calling a number better, and compare battery voltage. If two changes the right way don't help, suspect something mechanical and say so.

## Finish

Panels edits are lost when the app restarts or anything is deployed.

1. List every value tried, with its result.
2. Put the winners in the code's defaults, run `make build`, show the diff, and ask to deploy. Confirm with one run on the deployed code.
3. `later done '#161' '<result>'` for what passed, `later note` for what didn't.
4. Stop the watcher. Commit only if asked.
