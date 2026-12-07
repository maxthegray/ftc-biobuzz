"""One row per Shot Calibration burst, from its events and the shooter and transfer channels.

ShotCalibrationTeleOp records `SHOT FIRED burst=N distance=… rpm=… hood=… …` on Cross, then
`SHOT MADE|MISSED burst=N ball=K` for each ball in firing order, and `SHOT NOTE burst=N` on the driver's R1. Those marks are pressed later, by
hand, so they give the order of the balls but not when each one left: RPM is per burst, not per ball.
"""

import math
import re

FIRED = re.compile(r"^SHOT FIRED (.*)$")
MARK = re.compile(r"^SHOT (MADE|MISSED) burst=(\d+) ball=(\d+)$")
NOTE = re.compile(r"^SHOT NOTE burst=(\d+)$")


def number(text):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def feed_rpm(records, start, end):
    """(feed start, flywheel RPM then, lowest RPM until the feeder stops); Nones if it never fed."""
    feeding = [ts for ts, tps in records.get("Transfer/targetTps", []) if start <= ts < end and tps > 0]
    if not feeding:
        return None, None, None
    rpm = [value for ts, value in records.get("Shooter/rpm", []) if feeding[0] <= ts <= feeding[-1]]
    return feeding[0] / 1e6, rpm[0] if rpm else None, min(rpm, default=None)


def bursts(records):
    found = {}
    events = records.get("events", [])
    for ts, text in events:
        if fired := FIRED.match(text):
            fields = dict(part.split("=", 1) for part in fired[1].split() if "=" in part)
            if "burst" not in fields:
                continue
            found[int(fields["burst"])] = {
                "burst": int(fields["burst"]), "firedSec": ts / 1e6,
                "distanceIn": number(fields.get("distance")), "rpm": number(fields.get("rpm")),
                "hood": number(fields.get("hood")), "feedTps": number(fields.get("feedTps")),
                "openMs": number(fields.get("openMs")), "feedMs": number(fields.get("feedMs")),
                "onTarget": fields.get("onTarget") == "true", "balls": "", "notes": 0}
        elif (mark := MARK.match(text)) and int(mark[2]) in found:
            found[int(mark[2])]["balls"] += "O" if mark[1] == "MADE" else "X"
        elif (note := NOTE.match(text)) and int(note[1]) in found:
            found[int(note[1])]["notes"] += 1
    rows = list(found.values())
    for row, following in zip(rows, rows[1:] + [None]):
        end = following["firedSec"] * 1e6 if following else math.inf
        row["feedSec"], row["feedRpm"], row["lowestRpm"] = feed_rpm(records, row["firedSec"] * 1e6, end)
    return rows
