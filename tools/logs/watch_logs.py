#!/usr/bin/env python3
"""Pull each run's log off the Control Hub as it ends and print what to look at.

Usage: tools/logs/watch_logs.py [HUB_IP] [HUB_PORT]     (or `make watch`)

Logs already on the hub at the start are left alone; `make pull-logs` gets those.
A run has ended once its log stops growing: the recorder flushes every second. The
problems are Black Box's, and times count from the op-mode start like its clock.
"""

import re
import subprocess
import sys
import time
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(TOOLS / "logs"), str(TOOLS / "blackbox")]
import analyze_wpilog  # noqa: E402
import log_viewer  # noqa: E402

LOG_DIR = "/sdcard/FIRST/logs"
DEST = TOOLS.parent / "robot-logs"
POLL_SEC = 3
# A deploy can drop the hub for a moment, and reconnecting may restart adb under it.
MISSES_BEFORE_RECONNECT = 5
LISTING = re.compile(r"\s(\d+)\s+\d{4}-\d\d-\d\d\s+\d\d:\d\d\s+(\S+\.wpilog)$")


def adb(*args, timeout):
    try:
        return subprocess.run(["adb", *args], capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None


def connect(hub):
    return subprocess.run([TOOLS / "hub-connect.sh", *hub, "86400"]).returncode == 0


def hub_logs():
    """{file name: size}, or None when the hub didn't answer."""
    result = adb("shell", f"ls -l {LOG_DIR}/*.wpilog 2>/dev/null; echo end", timeout=10)
    lines = result.stdout.split("\n") if result else []
    lines = [line.strip() for line in lines if line.strip()]
    if not lines or lines.pop() != "end":
        return None
    logs = {}
    for line in lines:
        match = LISTING.search(line)
        if match is None:
            raise ValueError(f"can't read the hub's file listing: {line}")
        logs[Path(match[2]).name] = int(match[1])
    return logs


def ended(logs, before, done):
    """Logs the same size as at the last look, except ones already handled at that size."""
    return sorted(name for name, size in logs.items() if before.get(name) == size != done.get(name))


def pull(name):
    """The pulled file, or None. It gets its name once complete, so Black Box never opens half of it."""
    DEST.mkdir(exist_ok=True)
    part = DEST / f"{name}.part"
    result = adb("pull", f"{LOG_DIR}/{name}", str(part), timeout=120)
    if result is None or result.returncode:
        part.unlink(missing_ok=True)
        return None
    return part.replace(DEST / name)


def summary(path):
    op_mode = path.name.split("-")[0]
    try:
        records, types, truncated = analyze_wpilog.parse_wpilog(path)
    except ValueError:
        records = {}
    if not records:
        return f"{op_mode} · the log is empty or damaged"
    report = analyze_wpilog.build_report(records, types, str(path), truncated)
    zero = analyze_wpilog.clock_zero(report)
    lines = [f"{op_mode} · never started"]
    if report["opModeStartSec"] is not None:
        length = round(max(series[-1][0] for series in records.values()) / 1e6 - zero)
        lines = [f"{op_mode} · {length // 60}:{length % 60:02d}"]
        if "battery" in report:
            volts = report["battery"]
            lines.append(f"  battery {volts['startV']:.1f} V at init, {volts['minV']:.1f} V lowest, "
                         f"{volts['endV']:.1f} V at the end")
        if "loop" in report:
            loop = report["loop"]
            lines.append(f"  loop {1e9 / loop['p50Ns']:.0f} Hz, slowest 1% over {loop['p99Ns'] / 1e6:.0f} ms")
    if all(text != "stop" for _, text in records.get("events", [])):
        lines.append("  ✗ No stop recorded: lost power, or the app closed")
    found, counts = log_viewer.problems(records, report)
    for kind, count in counts.items():
        first = next(problem for problem in found if problem["kind"] == kind)
        when = f"x{count}, first at" if count > 1 else "at"
        lines.append(f"  {'✗' if first['severity'] == 'fault' else '!'} {kind} {when} "
                     f"{first['startSec'] - zero:.1f} s: {first['detail']}")
    return "\n".join(lines)


def say(text):
    print(f"{time.strftime('%H:%M:%S')}  {text}", flush=True)


def main():
    hub = (sys.argv[1:] + ["192.168.43.1", "5555"][len(sys.argv) - 1:])[:2]
    if not connect(hub):
        return 1
    done = None
    before, misses = {}, 0
    while True:
        logs = hub_logs()
        if logs is None:
            misses += 1
            if misses == MISSES_BEFORE_RECONNECT:
                say("lost the hub")
                connect(hub)
                say("hub is back")
                misses = 0
            time.sleep(POLL_SEC)
            continue
        misses = 0
        if done is None:
            done = dict(logs)
            say(f"watching for new runs ({len(logs)} logs already on the hub). Ctrl-C to stop.")
        for name in ended(logs, before, done):
            path = pull(name)
            if path:
                done[name] = logs[name]
                say(f"{summary(path)}\n  {path.relative_to(TOOLS.parent)}")
            else:
                say(f"couldn't pull {name}, trying again")
        before = logs
        time.sleep(POLL_SEC)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
