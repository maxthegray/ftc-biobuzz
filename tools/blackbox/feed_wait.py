"""What each shot waited on or skipped, for logs from before the robot logged it.

The robot writes Transfer/shot, waitingOn and skipping since 2026-12-22. For older logs this applies the rules the
robot had at the 2026-12-20 competition to the channels it decided from. Of the 391 unforced
shots that fed on Dec 19 and 20, all but 5 had nothing left to wait on by the next sample.
"""

import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "logs"))
import analyze_wpilog

SHOT, WAITING, SKIPPING = "Transfer/shot", "Transfer/waitingOn", "Transfer/skipping"
STILL_IN_PER_S = 2.0
STILL_DEG_PER_S = 10.0
NEEDED = ("Shooter/atSpeed", "Shooter/targetRpm", "Turret/onTarget", "Turret/goalCentred")
USED = (*NEEDED, "velocity", "Shooter/smoothedRpm", "Turret/goalTxDeg", "Turret/aimMode", "Turret/nearAim",
        "Limelight/connected", "TagFix/snapped", "Localizer/poseSource", "Drive/odometryFallback")
FED = re.compile(r"BURST \d+ distance=")


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def reasons(now, override, teleop):
    found = []
    if not override and teleop and now.get("Drive/odometryFallback") is not True:
        vx, vy, omega = now.get("velocity") or (0.0, 0.0, 0.0)
        if math.hypot(vx, vy) > STILL_IN_PER_S or abs(math.degrees(omega)) > STILL_DEG_PER_S:
            found.append("robot moving")
    camera = now.get("Limelight/connected") is not False
    if not override and not camera and now.get("TagFix/snapped") is not True and now.get("Localizer/poseSource") != "AUTO":
        found.append("pose unknown")
    if now.get("Shooter/atSpeed") is not True:
        rpm, target = now.get("Shooter/smoothedRpm"), now.get("Shooter/targetRpm")
        found.append("flywheel fast" if finite(rpm) and finite(target) and rpm > target else "flywheel slow")
    settled = now.get("Turret/onTarget") is True and (camera or now.get("Turret/aimMode") == "ODOMETRY")
    if now.get("Turret/nearAim") is False or (not override and not settled):
        found.append("turret")
    if not override and camera and now.get("Turret/goalCentred") is not True:
        found.append("goal not centred" if finite(now.get("Turret/goalTxDeg")) else "no goal")
    return found


def analyze(records):
    if WAITING in records or not all(records.get(name) for name in NEEDED):
        return {}
    commands, _ = analyze_wpilog.command_executions(records)
    shots = [run for run in commands if run["name"] in ("Burst", "Burst override")]
    if not shots:
        return {}
    teleop = any(run["name"] == "Drive teleop" for run in commands)
    feeds = [(ts, text) for ts, text in records.get("events", []) if FED.match(text)]
    samples = [(ts, name, value) for name in USED for ts, value in records.get(name, [])]
    samples = sorted(samples + [(ts, "fed", True) for ts, _ in feeds], key=lambda sample: sample[0])
    found = {SHOT: [], WAITING: [], SKIPPING: []}

    def put(ts, *values):
        for series, value in zip(found.values(), values):
            if series and series[-1][0] == ts:
                series.pop()
            if value != (series[-1][1] if series else ""):
                series.append((ts, value))

    now, i = {}, 0
    for shot in shots:
        kingshot = shot["name"] == "Burst override"
        start = round(shot["startSec"] * 1e6)
        end = samples[-1][0] if shot["endSec"] is None else round(shot["endSec"] * 1e6)
        fed, text = next(((ts, text) for ts, text in feeds if start <= ts <= end), (end, ""))
        forced = text.endswith(" forced")
        waits, rows = [], []
        would_feed = fed_at_speed = False
        while i < len(samples) and samples[i][0] <= start:
            now[samples[i][1]] = samples[i][2]
            i += 1
        ts = start
        while True:
            normal = reasons(now, False, teleop)
            if ts < fed:
                waits.append((ts, reasons(now, kingshot, teleop), normal))
            else:
                # The shot's own balls slow the flywheel; a normal shot wouldn't have had that dip yet.
                fed_at_speed = fed_at_speed or kingshot or now.get("Shooter/atSpeed") is True
                if fed_at_speed:
                    normal = [reason for reason in normal if not reason.startswith("flywheel")]
                would_feed = would_feed or not normal
                rows.append((ts, [], [] if would_feed else normal))
            if i == len(samples) or samples[i][0] >= end:
                break
            ts = samples[i][0]
            while i < len(samples) and samples[i][0] == ts:
                now[samples[i][1]] = samples[i][2]
                i += 1
        # It hadn't fed, so a sample that looks ready is a stale one (mostly the first, from before the
        # shot asked for its own flywheel speed): it takes the next one's reasons, or the last one's.
        held = next(((waiting, normal) for _, waiting, normal in reversed(waits) if waiting), None)
        for n in reversed(range(len(waits))):
            ts, waiting, normal = waits[n]
            held = (waiting, normal) if waiting else held
            waits[n] = (ts, *(held or (waiting, normal)))
        for ts, waiting, normal in waits + rows:
            kind = "kingshot" if kingshot else "forced" if forced and ts >= fed else "normal"
            put(ts, kind, ", ".join(waiting), "" if kind == "normal" else ", ".join(normal))
        put(end, "", "", "")
    return {name: ("string", series) for name, series in found.items()}
