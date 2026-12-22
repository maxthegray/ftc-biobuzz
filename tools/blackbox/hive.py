"""Which CELL of each HIVE is up, and when it tipped, from the tags the camera saw.

A raised CELL's tag row reads 45 to 51 in high and a lowered one's 33 to 38, so either CELL in view
tells which is up. In the four matches of 2026-12-20 with logs this finds the 18 tips in the
official scores and no others.
"""

import math
import statistics

IDS, DOWN, OUT = "Limelight/tags/id", "Limelight/tags/yInches", "Limelight/tags/zInches"
CELLS = {"RED": {"FAR": range(30, 34), "AUDIENCE": range(34, 38)},
         "BLUE": {"AUDIENCE": range(38, 42), "FAR": range(42, 46)}}
OTHER = {"FAR": "AUDIENCE", "AUDIENCE": "FAR"}
# RobotConfig.Turret.LENS_HEIGHT_IN and CAMERA_PITCH_UP_DEG.
LENS_HEIGHT_IN = (92.614 + 246.2) / 25.4
PITCH_UP_RAD = math.radians(40)
RAISED_IN, LOWERED_IN = 45, 41
# Rows read outside these in the turret tests of 2026-12-01, for an unknown reason, and gave false
# tips: at most 70% inside them, against 91% or more in every log since.
EXPECTED_IN = ((33, 39), (45, 54))
EXPECTED_SHARE = 0.8
FRAMES = 3


def frames(records):
    """(time, {(alliance, side): its tag row's height, inches}) for each camera frame with a CELL in it."""
    samples = sorted(((ts, name, value) for name in (IDS, DOWN, OUT) for ts, value in records.get(name, [])), key=lambda s: s[0])
    now, found = {}, []
    for i, (ts, name, value) in enumerate(samples):
        now[name] = value
        if i + 1 < len(samples) and samples[i + 1][0] == ts:
            continue
        ids, down, out = (now.get(name) or [] for name in (IDS, DOWN, OUT))
        if not len(ids) == len(down) == len(out):
            continue
        rows = {}
        for alliance, sides in CELLS.items():
            for side, tags in sides.items():
                heights = [LENS_HEIGHT_IN + z * math.sin(PITCH_UP_RAD) - y * math.cos(PITCH_UP_RAD)
                           for tag, y, z in zip(ids, down, out) if tag in tags and math.isfinite(y) and math.isfinite(z) and z > 0]
                if heights:
                    rows[alliance, side] = statistics.median(heights)
        if rows:
            found.append((ts, rows))
    return found


def raised(alliance, rows):
    """The side whose CELL is up, or None when the frame doesn't tell."""
    sides = set()
    for side in CELLS[alliance]:
        height = rows.get((alliance, side))
        if height is not None and not LOWERED_IN < height < RAISED_IN:
            sides.add(side if height >= RAISED_IN else OTHER[side])
    return sides.pop() if len(sides) == 1 else None


def analyze(records):
    """Hive/<alliance>/raised, and {alliance: [{side now up, afterSec: last seen the other way, tSec: first
    seen this way}]} since the op-mode's start. A HIVE the camera never saw is in neither."""
    seen = frames(records)
    heights = [height for _, rows in seen for height in rows.values()]
    if not heights or sum(any(low <= h < high for low, high in EXPECTED_IN) for h in heights) < EXPECTED_SHARE * len(heights):
        return {}, {}
    start = next((ts for ts, text in records.get("events", []) if text == "start"), 0)
    channels, tips = {}, {}
    for alliance in CELLS:
        series, last, candidate, since, count = [], None, None, None, 0
        for ts, rows in seen:
            side = raised(alliance, rows)
            if side is None:
                continue
            if side != candidate:
                candidate, since, count = side, ts, 0
            count += 1
            if series and side == series[-1][1]:
                last = ts
            elif count == FRAMES:
                if series and since >= start:
                    tips.setdefault(alliance, []).append({"side": side, "afterSec": last / 1e6, "tSec": since / 1e6})
                series.append((since, side))
                last = ts
        if series:
            tips.setdefault(alliance, [])
            channels[f"Hive/{alliance}/raised"] = "string", [(ts, f"{side}_RAISED") for ts, side in series]
    return channels, tips
