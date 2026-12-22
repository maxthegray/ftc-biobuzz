# /// script
# requires-python = ">=3.11"
# dependencies = ["certifi", "numpy", "opencv-python-headless", "yt-dlp"]
# ///
"""Names an event's runs and marks which balls went in, from the event's schedule and video.

The match-shots skill says how to use it. Run it with uv, which fetches what `clip` and `strip`
need: uv run tools/blackbox/match_video.py <command> --help
"""
import argparse
import copy
import json
import os
import re
import statistics
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

sys.path[:0] = [str(Path(__file__).parent), str(Path(__file__).parent.parent / "logs")]
import analyze_wpilog
from log_viewer import LogLibrary, check_shots

TEAM = 23208
LOGS = Path(__file__).resolve().parents[2] / "robot-logs"
MATCH_SEC = 170
# The flywheel slows this long after a ball leaves. Against 50 launches timed on video, two low
# readings in a row found 34, with 26 false ones: a hint of when to look, never proof of a ball.
DIP_LAG_SEC = 0.11
DIP_RPM = 30


def match_name(level, number, series):
    if level == "Quals":
        return f"Qual {number}"
    return f"{'Playoff' if level == 'DoubleElim' else level} {series or number}"


def log_day(name):
    return re.sub(r".*-(\d{4})(\d{2})(\d{2})-\d{6}-.*", r"\1-\2-\3", name)


def fits(match, name):
    alliance = re.match(r"[^-]*?(Red|Blue)", name)
    return not alliance or alliance[1] == match["alliance"]


def pair(matches, runs, offset=None):
    """{match name: its runs' names}, by when each op-mode was started. The hub's clock is off by a
    steady amount: the one that puts the most autos at a match's start, `offset` if given."""
    if offset is None:
        autos = [run for run in runs if "TeleOp" not in run["name"].split("-")[0]]
        def agreeing(candidate):
            return sum(any(fits(m, a["name"]) and abs(m["start"] - a["start"] - candidate) < 5 for a in autos) for m in matches)
        offset = max((m["start"] - a["start"] for m in matches for a in autos if fits(m, a["name"])), key=agreeing, default=0)
        if agreeing(offset) < 2:
            raise ValueError("Fewer than two autos agree on how far off the hub clock is; pass --offset (match start less the auto's start, s)")
    return {match["name"]: [run["name"] for run in runs if fits(match, run["name"])
                            and -5 < run["start"] + offset - match["start"] < MATCH_SEC] for match in matches}


def name_matches(labels, matches, found):
    """The labels with each match that has runs named, and what was left alone. A name typed by hand stays."""
    labels, notes = copy.deepcopy(labels), []
    for match in matches:
        runs = found.get(match["name"])
        if not runs:
            continue
        held = [m for m in labels["matches"] if set(m["runs"]) & set(runs)]
        kept = [m["name"] for m in held if m["name"] != match["name"] and not re.fullmatch(r"Match \d+", m["name"])]
        if len(held) > 1 or kept:
            notes.append(f"{match['name']} left alone: its runs are already in {', '.join(m['name'] for m in held)}")
            continue
        if not held:
            held = [{"day": log_day(runs[0]), "name": "", "alliance": "", "note": "", "runs": []}]
            labels["matches"] += held
        held[0].update(name=match["name"], alliance=match["alliance"], runs=sorted(set(held[0]["runs"]) | set(runs), key=lambda run: run.split("-", 1)[1]))
        for run in runs:
            labels["types"].pop(run, None)
        if held[0]["day"] not in labels["competitions"]:
            labels["competitions"].append(held[0]["day"])
    return labels, notes


def start_sec(records):
    return next((us / 1e6 for us, event in records.get("events", []) if event == "start"), None)


def bursts(records):
    """Each burst with when it fed and when the flywheel hints that balls left, in seconds from the start."""
    zero = start_sec(records)
    def channel(name):
        return [(us / 1e6 - zero, value) for us, value in records.get(name, [])]
    feeds, power, is_open = [], 0, False
    for t, name, value in sorted([(t, "power", v) for t, v in channel("Transfer/motorPower")]
                                 + [(t, "open", v) for t, v in channel("Transfer/blockerOpen")]):
        power, is_open = (value, is_open) if name == "power" else (power, value)
        feeding = power > .9 and is_open
        if feeding and (not feeds or feeds[-1][1] is not None):
            feeds.append([t, None])
        elif not feeding and feeds and feeds[-1][1] is None:
            feeds[-1][1] = t
    rpm = channel("Shooter/rpm")
    if feeds and feeds[-1][1] is None:
        feeds[-1][1] = rpm[-1][0]
    lines = [(t, event) for t, event in channel("events") if re.match(r"BURST \d+ ", event)]
    result = []
    for (at, line), (until, _) in zip(lines, lines[1:] + [(float("inf"), "")]):
        own = [(round(a, 2), round(b, 2)) for a, b in feeds if at - .05 <= a < until - .05]
        launches = []
        for a, b in own:
            level = statistics.median([v for t, v in rpm if a - .3 < t < b] or [0])
            low = []
            for t, value in rpm:
                low = low + [t] if a < t < b + .3 and value < level - DIP_RPM else []
                if len(low) == 2:
                    launches.append(round(low[0] - DIP_LAG_SEC, 2))
        result.append({"burst": int(line.split()[1]), "at": round(at, 2), "line": line, "feeds": own,
                       "launches": [t for t in launches if t >= own[0][0] - .05]})
    return result


def check_marks(rows, found):
    """Raises on marks the log rules out; returns the bursts that fed and aren't marked."""
    known = {burst["burst"]: burst for burst in found}
    for row in rows:
        if row["burst"] not in known:
            raise ValueError(f"The log has no burst {row['burst']}")
        left = [ball["leftSec"] for ball in row["balls"] if "leftSec" in ball]
        if left != sorted(left):
            raise ValueError(f"Burst {row['burst']}: balls are not in the order they left")
        for t in left:
            if not any(a - .05 <= t <= b + .2 for a, b in known[row["burst"]]["feeds"]):
                raise ValueError(f"Burst {row['burst']}: no ball can leave at {t}, it wasn't feeding")
    marked = {row["burst"] for row in rows}
    return [f"burst {b['burst']} at {b['at']} s fed and isn't marked: it will show as unknown"
            for b in found if b["feeds"] and b["burst"] not in marked]


def save_marks(path, log, rows):
    shots = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    shots[log] = rows
    check_shots(shots)
    body = ",\n".join(f"  {json.dumps(name)}: [\n" + ",\n".join(f"    {json.dumps(row)}" for row in marked) + "\n  ]"
                      for name, marked in shots.items())
    draft = path.with_suffix(".json.tmp")
    draft.write_text("{\n" + body + "\n}\n", encoding="utf-8")
    os.replace(draft, path)


def our_matches(event, team):
    season, code = event.split("/")
    body = subprocess.run(["curl", "-sf", "-m", "30", f"https://api.ftcscout.org/rest/v1/events/{season}/{code}/matches"],
                          capture_output=True, check=True).stdout
    result = []
    for m in json.loads(body):
        us = next((t for t in m["teams"] if t["teamNumber"] == team), None)
        if us and m["actualStartTime"]:
            scores = m["scores"] or {}
            result.append({"name": match_name(m["tournamentLevel"], m["id"], m["series"]), "alliance": us["alliance"],
                           "start": datetime.fromisoformat(m["actualStartTime"].replace("Z", "+00:00")).timestamp(),
                           "score": scores.get(us["alliance"].lower())})
    return sorted(result, key=lambda m: m["start"])


def started_runs(directory, days):
    result = []
    for path in sorted(directory.rglob("*.wpilog")):
        if log_day(path.name) in days:
            start = start_sec(analyze_wpilog.parse_wpilog(path)[0])
            stamp = re.search(r"-(\d{8}-\d{6})-", path.name)[1]
            if start is not None:
                opened = datetime.strptime(stamp, "%Y%m%d-%H%M%S").replace(tzinfo=timezone.utc).timestamp()
                result.append({"name": path.name, "start": opened + start})
    return sorted(result, key=lambda run: run["start"])


def video(url):
    import yt_dlp
    try:
        with yt_dlp.YoutubeDL({"quiet": True, "no_warnings": True, "noprogress": True}) as downloader:
            return downloader.extract_info(url, download=False)
    except yt_dlp.utils.DownloadError as error:
        raise ValueError(f"{url} can't be read: {error}") from error


def matches_command(args):
    matches = our_matches(args.event, args.team)
    if not matches:
        raise ValueError(f"No played matches for {args.team} at {args.event}")
    days = args.day or sorted({datetime.fromtimestamp(m["start"], timezone.utc).strftime("%Y-%m-%d") for m in matches})
    found = pair(matches, started_runs(args.logs, days), args.offset)
    streams = [video(url) for url in args.video]
    for match in matches:
        print(f"{match['name']} {match['alliance']}: {', '.join(found[match['name']]) or 'NO LOG'}")
        for stream in streams:
            second = match["start"] - (stream.get("release_timestamp") or stream["timestamp"])
            if 0 <= second < stream["duration"]:
                print(f"    {stream['id']} from {second:.0f} s, or up to 20 s later")
        if match["score"]:
            print("    official:", ", ".join(f"{k} {v}" for k, v in match["score"].items() if k.endswith(("HiveTips", "HivePollenNectar", "totalPoints"))))
    if args.save:
        with tempfile.TemporaryDirectory() as uploads:
            library = LogLibrary(args.logs, uploads)
            held = library.labels()
            labels, notes = name_matches(held["labels"], matches, found)
            library.save_labels(held["revision"], labels)
        print("\n".join(["Named in labels.json.", *notes]))


def clip_command(args):
    formats = [f for f in video(args.url)["formats"] if f.get("vcodec", "none") != "none" and (f.get("height") or 0) <= 1080
               and f.get("protocol") == "https"]
    best = max(formats, key=lambda f: (f["height"], f.get("fps") or 0, f["vcodec"].startswith("avc1")))
    # YouTube refuses the address until then, a few seconds after giving it out.
    time.sleep(max(0, (best.get("available_at") or 0) - time.time() + 1))
    done = subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", str(args.start), "-i", best["url"], "-t", str(args.duration),
                           "-an", "-c:v", "libx264", "-preset", "veryfast", "-crf", "18", str(args.out)], capture_output=True, text=True)
    if done.returncode:
        raise ValueError(f"ffmpeg couldn't save the clip: {re.sub(r'https?://[^ ]+', '<stream>', done.stderr).strip()[-300:]}")
    print(f"{args.out}: {best['height']}p{best.get('fps') or ''}, its second 0 is the stream's {args.start}")


def strip_command(args):
    import cv2
    import numpy as np
    if args.start + args.zero < 0:
        raise ValueError(f"The clip starts at {-args.zero} s on the log")
    width, height, x, y = map(int, args.crop.split(":"))
    columns, rows = map(int, args.grid.split("x"))
    body = subprocess.run(["ffmpeg", "-v", "error", "-ss", str(args.start + args.zero), "-i", str(args.clip), "-vf",
                           f"fps={args.fps},crop={width}:{height}:{x}:{y}", "-frames:v", str(columns * rows),
                           "-pix_fmt", "bgr24", "-f", "rawvideo", "-"], capture_output=True, check=True).stdout
    frames = np.frombuffer(body, np.uint8).reshape(-1, height, width, 3)
    size = (2400 // columns, round(2400 / columns * height / width))
    sheet = np.zeros((rows * size[1], columns * size[0], 3), np.uint8)
    for i, frame in enumerate(frames):
        cell = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
        for color, thick in ((0, 0, 0), 4), ((255, 255, 255), 1):
            cv2.putText(cell, f"{args.start + i / args.fps:.2f}", (5, 17), cv2.FONT_HERSHEY_SIMPLEX, .5, color, thick, cv2.LINE_AA)
        row, column = divmod(i, columns)
        sheet[row * size[1]:(row + 1) * size[1], column * size[0]:(column + 1) * size[0]] = cell
    cv2.imwrite(str(args.out), sheet)


def bursts_command(args):
    records = analyze_wpilog.parse_wpilog(args.log)[0]
    zero = start_sec(records)
    def at(name, t):
        return next((v for us, v in reversed(records.get(name, [])) if us / 1e6 - zero <= t), None)
    for burst in bursts(records):
        fed = burst["feeds"][0][0] if burst["feeds"] else burst["at"]
        pose, turret, target = at("pose", fed), at("Turret/angleDeg", fed), at("Turret/targetDeg", fed)
        print(f"{burst['at']} s  {burst['line']}")
        print(f"    fed {burst['feeds'] or 'nothing'}; flywheel hints at balls leaving at {burst['launches'] or 'no time'}"
              + (f"; at ({pose[0]:.0f}, {pose[1]:.0f})" if pose else "")
              + (f"; turret {turret - target:+.0f} deg from its target" if None not in (turret, target) else ""))


def mark_command(args):
    rows = json.loads(args.rows)
    notes = check_marks(rows, bursts(analyze_wpilog.parse_wpilog(args.log)[0]))
    save_marks(args.logs / "shots.json", args.log.name, rows)
    balls = [ball["result"] for row in rows for ball in row["balls"]]
    print("\n".join([f"{args.log.name}: {balls.count('made')} of {len(balls)} in", *notes]))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--logs", type=Path, default=LOGS)
    commands = parser.add_subparsers(required=True)
    def command(name, run, about):
        sub = commands.add_parser(name, help=about, description=about)
        sub.set_defaults(run=run)
        return sub
    sub = command("matches", matches_command, "List our matches at an event with their logs, video seconds and scores")
    sub.add_argument("event", help="season/code, as in 2026/USNYNYBRQ6")
    sub.add_argument("--team", type=int, default=TEAM)
    sub.add_argument("--video", action="append", default=[], metavar="URL", help="a stream of the event; repeat for more")
    sub.add_argument("--day", action="append", help="the logs' day, if the hub's date was wrong (YYYY-MM-DD)")
    sub.add_argument("--offset", type=float, help="match start less the auto's start on the hub clock, s")
    sub.add_argument("--save", action="store_true", help="name the matches in labels.json, for Black Box")
    sub = command("clip", clip_command, "Save part of a stream at full quality")
    sub.add_argument("url")
    sub.add_argument("start", type=float, help="stream second")
    sub.add_argument("duration", type=float)
    sub.add_argument("out", type=Path)
    sub = command("strip", strip_command, "Lay a clip's frames out in one picture, each with its log time")
    sub.add_argument("clip", type=Path)
    sub.add_argument("start", type=float, help="log second of the first frame")
    sub.add_argument("out", type=Path)
    sub.add_argument("--zero", type=float, default=0, help="clip second at which the log is at 0")
    sub.add_argument("--fps", type=float, default=30)
    sub.add_argument("--crop", default="1920:1080:0:0", metavar="W:H:X:Y")
    sub.add_argument("--grid", default="8x5", metavar="COLUMNSxROWS")
    sub = command("bursts", bursts_command, "List a log's bursts, when each fed and when balls probably left")
    sub.add_argument("log", type=Path)
    sub = command("mark", mark_command, "Save which balls went in for one log in shots.json")
    sub.add_argument("log", type=Path)
    sub.add_argument("rows", help='[{"burst": 3, "balls": [{"result": "made", "leftSec": 8.41}, {"result": "missed", "leftSec": 8.88, "note": "short"}]}]')
    args = parser.parse_args()
    try:
        args.run(args)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        sys.exit(f"{type(error).__name__}: {error}")


if __name__ == "__main__":
    main()
