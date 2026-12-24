#!/usr/bin/env python3
"""Post-match one-pager for the flight recorder's WPILOG files.

Usage:
    python3 tools/logs/analyze_wpilog.py [file.wpilog ...]
    python3 tools/logs/analyze_wpilog.py --json [--channel battery,Lift/outputPower] [file ...]

--json emits a compact machine-readable diagnostic bundle (the same metrics as
the text one-pager, plus a channel manifest and the full event timeline) for
programmatic post-match debugging. --channel adds the full [tSec, value]
series for the named channels.

To ask something narrow instead (one line of JSON, only the answer):

    ... --where 'battery<11' --where 'Shooter/atSpeed=false' [file]
    ... --channel battery --stats [file]
    ... --channel 'pose[0]' --from 20 --to 25 [file]

Times count from the op-mode start event, like the driver station clock and
Black Box; init is negative. The JSON's `clock` says which zero was used and
`opModeStartLogSec` where it falls in the log. A log whose op-mode never
started counts from the log's first record.

Command history comes in three generations, reported as `commandHistoryCoverage`:

- "all scheduled": logs from before the Ivy migration carry `commands/running`,
  the complete set of scheduled commands sampled after each loop.
- "none": logs from the Ivy migration until command tracing was added have no
  command history; only explicit events describe what commands did.
- "instrumented": current logs carry `commands/events`, `commands/active` and
  `commands/lost` for commands wrapped with `logged(...)` only. Untraced
  commands, including untraced children of a traced group, never appear, and
  `commands/lost` > 0 means records were dropped (`commandHistoryIntact` false).

With no arguments, analyzes the newest .wpilog under ./robot-logs (where
`make pull-logs` drops them). Ten minutes between matches is the real
debugging budget — this prints the questions worth asking first: loop-rate
percentiles, which phase spiked, battery sag, follower error, contained
faults, and the event timeline.
"""

import glob
import os
import operator
import re
import statistics
import struct
import sys
import time


DOUBLE = struct.Struct("<d")
INT64 = struct.Struct("<q")


def parse_wpilog(path):
    with open(path, "rb") as f:
        data = f.read()

    if data[:6] != b"WPILOG":
        raise ValueError(f"{path}: not a WPILOG file")
    if len(data) < 12:
        return {}, {}, True
    extra_len = struct.unpack_from("<I", data, 8)[0]
    pos = 12 + extra_len
    end = len(data)
    if pos > end:
        return {}, {}, True

    entries = {}   # id -> (name, type)
    channels = {}  # id -> (type, that channel's list in records)
    records = {}   # name -> list[(timestamp_us, value)]
    arrays = {}    # payload size -> struct for a double[] of that size
    truncated = False

    # Hot loop: a long run has millions of records, so headers are decoded inline.
    while pos < end:
        header = data[pos]
        entry_len = (header & 0x3) + 1
        size_len = ((header >> 2) & 0x3) + 1
        start = pos + 1 + entry_len + size_len + ((header >> 4) & 0x7) + 1
        if start > end:
            truncated = True
            break
        size_at = pos + 1 + entry_len
        entry_id = int.from_bytes(data[pos + 1:size_at], "little")
        payload_size = int.from_bytes(data[size_at:size_at + size_len], "little")
        timestamp = int.from_bytes(data[size_at + size_len:start], "little")
        pos = start + payload_size
        if pos > end:
            truncated = True
            break

        if entry_id == 0:
            payload = data[start:pos]
            if payload and payload[0] == 0:  # start record
                try:
                    eid = struct.unpack_from("<I", payload, 1)[0]
                    name_len = struct.unpack_from("<I", payload, 5)[0]
                    name_end = 9 + name_len
                    if name_end + 4 > len(payload):
                        raise EOFError
                    name = payload[9:name_end].decode("utf-8")
                    type_len = struct.unpack_from("<I", payload, name_end)[0]
                    type_end = name_end + 4 + type_len
                    if type_end > len(payload):
                        raise EOFError
                    type_name = payload[name_end + 4:type_end].decode("utf-8")
                except (EOFError, struct.error, UnicodeDecodeError):
                    truncated = True
                    break
                entries[eid] = (name, type_name)
                channels[eid] = (type_name, records.setdefault(name, []))
            continue

        channel = channels.get(entry_id)
        if channel is None:
            continue
        type_name, series = channel
        if type_name == "double":
            if payload_size != 8:
                truncated = True
                break
            value = DOUBLE.unpack_from(data, start)[0]
        elif type_name == "double[]":
            if payload_size % 8 != 0:
                truncated = True
                break
            array = arrays.get(payload_size)
            if array is None:
                array = arrays[payload_size] = struct.Struct(f"<{payload_size // 8}d")
            value = list(array.unpack_from(data, start))
        elif type_name == "int64":
            if payload_size != 8:
                truncated = True
                break
            value = INT64.unpack_from(data, start)[0]
        elif type_name == "string":
            value = data[start:pos].decode("utf-8", errors="replace")
        elif type_name == "boolean":
            if not payload_size:
                truncated = True
                break
            value = data[start] != 0
        else:
            continue
        series.append((timestamp, value))

    records = {name: series for name, series in records.items() if series}
    channel_types = {name: type_name for name, type_name in entries.values()}
    return records, channel_types, truncated


def percentile(sorted_values, fraction):
    if not sorted_values:
        return 0.0
    index = min(int(len(sorted_values) * fraction), len(sorted_values) - 1)
    return sorted_values[index]


def fmt_ms(nanos):
    return f"{nanos / 1e6:.2f} ms"


PHASES = [
    ("clearCaches", "loop/clearCachesNanos"),
    ("periodic", "loop/periodicNanos"),
    ("input", "loop/inputNanos"),
    ("control", "loop/controlNanos"),
    ("scheduler", "loop/schedulerNanos"),
    ("writeHardware", "loop/writeHardwareNanos"),
    ("telemetry", "loop/telemetryNanos"),
    ("record", "loop/recordNanos"),
]

_SCALAR_TYPES = ("double", "int64")

_COMMAND_RECORD_RE = re.compile(r"^(START|FINISH|INTERRUPT|SUSPEND|RESUME|FAIL|ABORT) #(\d+|-) (.*)$", re.S)


def command_executions(records):
    """Rebuild traced executions from `commands/events`, keyed by execution id."""
    executions = {}
    orphan_failures = []
    for ts, text in records.get("commands/events", []):
        match = _COMMAND_RECORD_RE.match(text)
        if match is None:
            continue
        verb, ident, rest = match.groups()
        if ident == "-":
            orphan_failures.append({"tSec": ts / 1e6, "text": text})
            continue
        ident = int(ident)
        if verb == "START":
            executions[ident] = {"id": ident, "name": rest, "startSec": ts / 1e6,
                                 "endSec": None, "outcome": "OPEN", "detail": "",
                                 "suspensions": 0}
            continue
        run = executions.get(ident)
        if run is None:
            continue  # its START was lost
        if verb == "SUSPEND":
            run["suspensions"] += 1
        elif verb in ("FINISH", "INTERRUPT", "FAIL", "ABORT"):
            run["endSec"] = ts / 1e6
            run["outcome"] = verb
            detail = rest[len(run["name"]):] if rest.startswith(run["name"]) else rest
            run["detail"] = detail.lstrip(": ").strip()
    return [executions[k] for k in sorted(executions)], orphan_failures


_SUBSYSTEM_TIMING_RE = re.compile(r"^(.+)/loop/(periodic|writeHardware)Nanos$")
_BULK_READ_RE = re.compile(r"^loop/bulkRead/(.+)Nanos$")


def subsystem_timing(records):
    """Mean and max ms of each subsystem's periodic and writeHardware, plus the hub power sample,
    each hub's bulk read and the drive's Pinpoint read, costliest first."""
    rows = {}

    def add(name, phase, series):
        values = [v for _, v in series]
        if values:
            rows.setdefault(name, {})[phase] = {
                "meanMs": round(statistics.mean(values) / 1e6, 3), "maxMs": round(max(values) / 1e6, 3)}

    for key, series in records.items():
        if match := _SUBSYSTEM_TIMING_RE.match(key):
            add(match.group(1), match.group(2), series)
        elif match := _BULK_READ_RE.match(key):
            add(f"(bulk read {match.group(1)})", "periodic", series)
    add("(hub power)", "periodic", records.get("loop/hubPowerNanos", []))
    add("(pinpoint, in Drive)", "writeHardware", records.get("Drive/loop/pinpointNanos", []))
    total = lambda row: sum(phase["meanMs"] for phase in row.values())
    return {name: rows[name] for name in sorted(rows, key=lambda n: -total(rows[n]))}


def build_report(records, channel_types, path, truncated=False):
    """Compute every metric once; both the text and JSON outputs read this."""
    report = {"file": os.path.basename(path), "truncated": truncated}
    all_ts = [ts for series in records.values() for ts, _ in series]
    if not all_ts:
        report["empty"] = True
        return report
    report["empty"] = False
    end_ts = max(all_ts)
    report["durationSec"] = (end_ts - min(all_ts)) / 1e6
    report["opModeStartSec"] = next((ts / 1e6 for ts, text in records.get("events", []) if text == "start"), None)
    report["recordCount"] = len(all_ts)
    report["channelCount"] = len(records)

    # --- loop timing -------------------------------------------------------
    totals = sorted(v for _, v in records.get("loop/totalNanos", []) if v > 0)
    if totals:
        p50, p90, p99 = (percentile(totals, f) for f in (0.50, 0.90, 0.99))
        window_total_maxima = [v for _, v in records.get("loop/windowMaxTotalNanos", [])]
        phases = []
        for label, key in PHASES:
            window_maxima = [v for _, v in records.get(f"loop/windowMax/{label}Nanos", [])]
            # Newer logs have only the peaks, so the mean there is of each window's longest run.
            series = [v for _, v in records.get(key, [])] or window_maxima
            if series:
                phases.append({"label": label,
                               "maxNs": max(window_maxima or series),
                               "meanNs": statistics.mean(series)})
        report["loop"] = {"p50Ns": p50, "p90Ns": p90, "p99Ns": p99,
                          "maxNs": max(window_total_maxima) if window_total_maxima else totals[-1],
                          "phases": phases,
                          "subsystems": subsystem_timing(records)}

    # --- battery -----------------------------------------------------------
    battery = [v for _, v in records.get("battery", [])]
    if battery:
        report["battery"] = {"startV": battery[0], "minV": min(battery),
                             "endV": battery[-1], "sagWarning": min(battery) < 9.5}

    # --- follower error ----------------------------------------------------
    trans = [v for _, v in records.get("follow/translationalErrorIn", [])]
    heading = [abs(v) for _, v in records.get("follow/headingErrorRad", [])]
    if trans:
        report["following"] = {
            "samples": len(trans),
            "transMaxIn": max(trans),
            "transMeanIn": statistics.mean(trans),
            "headingMaxRad": max(heading) if heading else 0.0,
            "headingMeanRad": statistics.mean(heading) if heading else 0.0,
        }

    # --- drive mode time ---------------------------------------------------
    modes = records.get("driveMode", [])
    if modes:
        time_in = {}
        for i, (ts, mode) in enumerate(modes):
            seg_end = modes[i + 1][0] if i + 1 < len(modes) else end_ts
            time_in[mode] = time_in.get(mode, 0) + (seg_end - ts)
        report["driveModeTimeSec"] = {m: time_in[m] / 1e6 for m in sorted(time_in)}

    # --- commands ----------------------------------------------------------
    if "commands/events" in channel_types or "commands/events" in records:
        coverage = "instrumented"
    elif "commands/running" in records:
        coverage = "all scheduled"
    else:
        coverage = "none"
    report["commandHistoryCoverage"] = coverage
    report["commandHistoryRecorded"] = coverage != "none"
    lost = records.get("commands/lost", [])
    report["commandHistoryLostRecords"] = lost[-1][1] if lost else 0
    report["commandHistoryIntact"] = coverage != "none" and report["commandHistoryLostRecords"] == 0
    executions, orphan_failures = command_executions(records)
    report["commandExecutions"] = executions
    report["commandFailures"] = [
        {"tSec": run["endSec"], "text": f"#{run['id']} {run['name']}: {run['detail']}"}
        for run in executions if run["outcome"] == "FAIL"
    ] + orphan_failures
    report["commandActive"] = [
        {"tSec": ts / 1e6, "active": [c for c in text.split("\n") if c]}
        for ts, text in records.get("commands/active", [])
    ]
    running = records.get("commands/running", [])
    report["commandChanges"] = len(running)
    report["commands"] = [
        {"tSec": ts / 1e6, "running": [c for c in text.split("\n") if c]}
        for ts, text in running
    ]

    # --- events ------------------------------------------------------------
    events = records.get("events", [])
    faults = [(ts, text) for ts, text in events
              if "FAULT" in text or "CRASH" in text]
    corrections = [(ts, text) for ts, text in events if "pose correction" in text]
    report["events"] = [{"tSec": ts / 1e6, "text": text} for ts, text in events]
    report["faults"] = [{"tSec": ts / 1e6, "text": text} for ts, text in faults]
    if corrections:
        applied = sum(1 for _, t in corrections if "applied" in t)
        report["poseCorrections"] = {"applied": applied,
                                     "rejected": len(corrections) - applied}

    # --- channel manifest --------------------------------------------------
    manifest = []
    for name in sorted(records):
        series = records[name]
        ctype = channel_types.get(name, "?")
        entry = {"name": name, "type": ctype, "count": len(series),
                 "tFirstSec": series[0][0] / 1e6, "tLastSec": series[-1][0] / 1e6}
        if ctype in _SCALAR_TYPES:
            values = [v for _, v in series]
            entry["minV"] = min(values)
            entry["maxV"] = max(values)
        manifest.append(entry)
    report["channels"] = manifest
    return report


def clock_zero(report, from_start=True):
    """Log time the reported clock counts from: the op-mode start, or the log start when the
    op-mode never started or from_start is False."""
    start = report.get("opModeStartSec")
    return start if from_start and start is not None else 0.0


def print_text_report(report):
    print(f"=== {report['file']} ===")
    if report["truncated"]:
        print("  WARNING: log is truncated; complete records before the damaged tail were analyzed")
    if report["empty"]:
        print("  (empty log)")
        return
    zero = clock_zero(report)
    print(f"duration: {report['durationSec']:.1f} s, "
          f"{report['recordCount']} records, {report['channelCount']} channels")
    print(f"times from op-mode start (log +{zero:.2f} s); init is negative"
          if report.get("opModeStartSec") is not None else "times from log start (op-mode never started)")

    loop = report.get("loop")
    if loop:
        print(f"\nloop: {1e9 / loop['p50Ns']:.0f} Hz median "
              f"(p50 {fmt_ms(loop['p50Ns'])}, p90 {fmt_ms(loop['p90Ns'])}, "
              f"p99 {fmt_ms(loop['p99Ns'])}, max {fmt_ms(loop['maxNs'])})")
        print("phase maxima:")
        for phase in loop["phases"]:
            print(f"  {phase['label']:<14} max {fmt_ms(phase['maxNs']):>10}   "
                  f"mean {fmt_ms(phase['meanNs']):>10}")
        if loop["subsystems"]:
            bulk = "" if any(name.startswith("(bulk read") for name in loop["subsystems"]) else \
                "; the first read of each hub pays its bulk read"
            print(f"by subsystem (mean / max ms{bulk}):")
            for name, row in loop["subsystems"].items():
                cells = "   ".join(f"{phase} {row[phase]['meanMs']:.2f} / {row[phase]['maxMs']:.2f}"
                                   for phase in ("periodic", "writeHardware") if phase in row)
                print(f"  {name:<22} {cells}")

    battery = report.get("battery")
    if battery:
        print(f"\nbattery: start {battery['startV']:.2f} V, min {battery['minV']:.2f} V, "
              f"end {battery['endV']:.2f} V")
        if battery["sagWarning"]:
            print("  WARNING: deep sag below 9.5 V — check battery health / brownout risk")

    following = report.get("following")
    if following:
        import math
        print(f"\nfollowing ({following['samples']} samples): "
              f"translational max {following['transMaxIn']:.2f} in, "
              f"mean {following['transMeanIn']:.2f} in")
        print(f"  heading max {math.degrees(following['headingMaxRad']):.1f} deg, "
              f"mean {math.degrees(following['headingMeanRad']):.1f} deg")

    drive_mode = report.get("driveModeTimeSec")
    if drive_mode:
        parts = ", ".join(f"{m} {t:.1f}s" for m, t in drive_mode.items())
        print(f"\ndrive mode time: {parts}")

    coverage = report["commandHistoryCoverage"]
    if coverage == "all scheduled":
        print(f"\ncommand-set changes: {report['commandChanges']}")
    elif coverage == "instrumented":
        runs = report["commandExecutions"]
        counts = {}
        for run in runs:
            counts[run["outcome"]] = counts.get(run["outcome"], 0) + 1
        summary = ", ".join(f"{n} {o.lower()}" for o, n in sorted(counts.items()))
        print(f"\ncommand history: instrumented commands only; {len(runs)} executions"
              + (f" ({summary})" if summary else ""))
        if report["commandHistoryLostRecords"]:
            print(f"  WARNING: {report['commandHistoryLostRecords']} command records lost; history is incomplete")
        for failure in report["commandFailures"]:
            print(f"  [{failure['tSec'] - zero:8.2f}s] FAIL {failure['text']}")
        for run in runs:
            end = f"{run['endSec'] - zero:8.2f}s" if run["endSec"] is not None else "    open "
            detail = f" ({run['detail']})" if run["detail"] else ""
            print(f"  [{run['startSec'] - zero:8.2f}s → {end}] #{run['id']} {run['name']}: {run['outcome']}{detail}")
    else:
        print("\ncommand history: not recorded (see explicit events)")

    if report["faults"]:
        print(f"\n!! {len(report['faults'])} fault/crash event(s):")
        for fault in report["faults"]:
            print(f"  [{fault['tSec'] - zero:8.2f}s] {fault['text'].splitlines()[0]}")
    corrections = report.get("poseCorrections")
    if corrections:
        print(f"\npose corrections: {corrections['applied']} applied, "
              f"{corrections['rejected']} rejected")
    if report["events"]:
        print(f"\nevent timeline ({len(report['events'])}):")
        for event in report["events"]:
            print(f"  [{event['tSec'] - zero:8.2f}s] {event['text'].splitlines()[0]}")
    print()


def to_json_dict(report, from_start=True):
    """Reshape the internal report into the compact, documented JSON bundle. Times count from
    the op-mode start unless from_start is False (Black Box keeps log time internally)."""
    out = {"file": report["file"], "empty": report["empty"],
           "truncated": report["truncated"]}
    if report["empty"]:
        return out
    zero = clock_zero(report, from_start)
    t = lambda sec: round(sec - zero, 3)
    start = report.get("opModeStartSec")
    out["clock"] = "op-mode start" if from_start and start is not None else "log start"
    out["opModeStartLogSec"] = None if start is None else round(start, 3)
    out["durationSec"] = round(report["durationSec"], 1)
    out["recordCount"] = report["recordCount"]
    out["channelCount"] = report["channelCount"]

    loop = report.get("loop")
    if loop:
        out["loop"] = {
            "hzMedian": round(1e9 / loop["p50Ns"]),
            "p50Ms": round(loop["p50Ns"] / 1e6, 3),
            "p90Ms": round(loop["p90Ns"] / 1e6, 3),
            "p99Ms": round(loop["p99Ns"] / 1e6, 3),
            "maxMs": round(loop["maxNs"] / 1e6, 3),
            "phaseMaxMs": {p["label"]: round(p["maxNs"] / 1e6, 3) for p in loop["phases"]},
            "phaseMeanMs": {p["label"]: round(p["meanNs"] / 1e6, 3) for p in loop["phases"]},
            "subsystems": loop["subsystems"],
        }

    battery = report.get("battery")
    if battery:
        out["battery"] = {"startV": round(battery["startV"], 2),
                          "minV": round(battery["minV"], 2),
                          "endV": round(battery["endV"], 2),
                          "sagWarning": battery["sagWarning"]}

    following = report.get("following")
    if following:
        import math
        out["following"] = {
            "samples": following["samples"],
            "transMaxIn": round(following["transMaxIn"], 3),
            "transMeanIn": round(following["transMeanIn"], 3),
            "headingMaxDeg": round(math.degrees(following["headingMaxRad"]), 1),
            "headingMeanDeg": round(math.degrees(following["headingMeanRad"]), 1),
        }

    if "driveModeTimeSec" in report:
        out["driveModeTimeSec"] = {m: round(t, 1) for m, t in report["driveModeTimeSec"].items()}

    out["commandHistoryRecorded"] = report["commandHistoryRecorded"]
    out["commandHistoryCoverage"] = report["commandHistoryCoverage"]
    if report["commandHistoryCoverage"] == "all scheduled":
        out["commands"] = [{"tSec": t(c["tSec"]), "running": c["running"]}
                           for c in report["commands"]]
    elif report["commandHistoryCoverage"] == "instrumented":
        out["commandHistoryIntact"] = report["commandHistoryIntact"]
        out["commandHistoryLostRecords"] = report["commandHistoryLostRecords"]
        out["commandExecutions"] = [
            {**run, "startSec": t(run["startSec"]),
             "endSec": None if run["endSec"] is None else t(run["endSec"])}
            for run in report["commandExecutions"]
        ]
        out["commandFailures"] = [{"tSec": t(f["tSec"]), "text": f["text"]}
                                  for f in report["commandFailures"]]
        out["commandActive"] = [{"tSec": t(a["tSec"]), "active": a["active"]}
                                for a in report["commandActive"]]
    out["events"] = [{"tSec": t(e["tSec"]), "text": e["text"]}
                     for e in report["events"]]
    out["faults"] = [{"tSec": t(f["tSec"]), "text": f["text"]}
                     for f in report["faults"]]
    out["poseCorrections"] = report.get("poseCorrections", {"applied": 0, "rejected": 0})

    out["channels"] = []
    for ch in report["channels"]:
        entry = {"name": ch["name"], "type": ch["type"], "count": ch["count"],
                 "tFirstSec": t(ch["tFirstSec"]), "tLastSec": t(ch["tLastSec"])}
        if "minV" in ch:
            entry["minV"] = round(ch["minV"], 4) if isinstance(ch["minV"], float) else ch["minV"]
            entry["maxV"] = round(ch["maxV"], 4) if isinstance(ch["maxV"], float) else ch["maxV"]
        out["channels"].append(entry)
    return out


def dump_channels(records, names, zero=0.0):
    out = {}
    for name in names:
        series = records.get(name)
        if series is None:
            out[name] = None
            continue
        out[name] = [[round(ts / 1e6 - zero, 4), v] for ts, v in series]
    return out


# Numbers are logged every loop, so one that goes quiet (follow/* off a path) is unknown after
# this long. Current is read less often (up to 2.25 s apart in match logs). Strings and these
# counters are logged only when they change and hold until then.
HOLD_US = 1_000_000
CURRENT_HOLD_US = 2_500_000
ON_CHANGE = {"commands/lost"}
RECORD_CHANNELS = {"events", "commands/events"}
CONDITION_RE = re.compile(r"\s*(.+?)\s*(<=|>=|!=|==|<|>|=)\s*(.*?)\s*")
COMPARE = {"<": operator.lt, "<=": operator.le, ">": operator.gt, ">=": operator.ge,
           "=": operator.eq, "==": operator.eq, "!=": operator.ne}


def read_channel(records, types, name):
    """(type, samples) for "channel" or "array[index]"; a sample too short for the index is None."""
    indexed = re.fullmatch(r"(.+)\[(\d+)\]", name)
    base = indexed.group(1) if indexed else name
    if base not in records:
        raise ValueError(f"{base} has no readable samples in this log" if base in types
                         else f"no channel named {base} in this log")
    type_name, series = types[base], records[base]
    if not indexed:
        return type_name, series
    if not type_name.endswith("[]"):
        raise ValueError(f"{base} is not an array")
    i = int(indexed.group(2))
    return type_name[:-2], [(ts, v[i] if i < len(v) else None) for ts, v in series]


def condition_spans(records, types, condition, log_end):
    parsed = CONDITION_RE.fullmatch(condition)
    if not parsed:
        raise ValueError(f"{condition!r} is not CHANNEL<op>VALUE")
    name, op, text = parsed.groups()
    type_name, series = read_channel(records, types, name)
    try:
        if type_name in ("double", "int64"):
            wanted = float(text)
        elif type_name in ("string", "boolean") and op in ("=", "==", "!="):
            wanted = text if type_name == "string" else {"true": True, "false": False}[text.lower()]
        else:
            raise ValueError
    except (ValueError, KeyError):
        raise ValueError(f"cannot test {condition!r}: {name} is {type_name}") from None

    hold = CURRENT_HOLD_US if name.endswith("currentAmps") else HOLD_US
    holds_forever = type_name == "string" or name in ON_CHANGE
    spans = []
    for i, (ts, value) in enumerate(series):
        if value is None or value != value or not COMPARE[op](value, wanted):
            continue
        end = series[i + 1][0] if i + 1 < len(series) else log_end
        if not holds_forever:
            end = min(end, ts + hold)
        if spans and ts <= spans[-1][1]:
            spans[-1][1] = end
        else:
            spans.append([ts, end])
    return spans


def intersect(a, b):
    out, i, j = [], 0, 0
    while i < len(a) and j < len(b):
        start, end = max(a[i][0], b[j][0]), min(a[i][1], b[j][1])
        if start < end:
            out.append([start, end])
        if a[i][1] < b[j][1]:
            i += 1
        else:
            j += 1
    return out


def summarize(type_name, name, values):
    if type_name not in ("double", "int64", "boolean"):
        raise ValueError(f"no stats for {name}: it is {type_name}" +
                         (f", ask for {name}[0]" if type_name.endswith("[]") else ""))
    finite = [float(v) for v in values if v == v]
    out = {"count": len(values), "nan": len(values) - len(finite),
           "min": None, "mean": None, "median": None, "max": None}
    if finite:
        out.update(min=min(finite), mean=round(statistics.fmean(finite), 4),
                   median=statistics.median(finite), max=max(finite))
    return out


def query(records, types, channels=(), stats=False, where=(), t_from=None, t_to=None, zero=0.0):
    """Answer a narrow question. Times in and out are seconds on the clock that starts at zero."""
    log_start = min((s[0][0] for s in records.values()), default=0)
    log_end = max((s[-1][0] for s in records.values()), default=0)
    start = log_start if t_from is None else round((t_from + zero) * 1e6)
    end = log_end if t_to is None else round((t_to + zero) * 1e6)
    seconds = lambda ts: round(ts / 1e6 - zero, 4)
    if start > end or start > log_end or end < log_start:
        raise ValueError(f"nothing in that window: the log runs from {seconds(log_start)} "
                         f"to {seconds(log_end)} s")

    out = {}
    if where:
        spans = [[start, end]]
        for condition in where:
            spans = intersect(spans, condition_spans(records, types, condition, log_end))
        out["where"] = {"conditions": list(where), "count": len(spans),
                        "totalSec": round(sum(b - a for a, b in spans) / 1e6, 3),
                        "periods": [[seconds(a), seconds(b)] for a, b in spans]}

    for name in channels:
        type_name, series = read_channel(records, types, name)
        inside = [(ts, v) for ts, v in series if start <= ts <= end and v is not None]
        if stats:
            out.setdefault("stats", {})[name] = summarize(type_name, name, [v for _, v in inside])
            continue
        if type_name == "string" and name not in RECORD_CHANNELS:
            if not inside or inside[0][0] > start:
                inside = [sample for sample in series if sample[0] < start][-1:] + inside
        out.setdefault("series", {})[name] = [[seconds(ts), v] for ts, v in inside]
    return out


_RUN_TIMESTAMP_RE = re.compile(r"-(\d{8})-(\d{6})-(\d{3})-.*[.]wpilog$")


def run_time(path):
    """Sort key for when the run was recorded: (True, the name's hub-clock stamp), or
    (False, mtime) when the name has none or one from the future (the hub's clock was
    wrong), so those sort below every run with a real stamp."""
    match = _RUN_TIMESTAMP_RE.search(os.path.basename(path))
    if match is not None:
        try:
            stamp = time.mktime(time.strptime(match.group(1) + match.group(2), "%Y%m%d%H%M%S"))
        except ValueError:
            stamp = None
        if stamp is not None and stamp <= time.time() + 86400:
            return True, stamp
    return False, os.path.getmtime(path)


def resolve_paths(paths):
    if paths:
        return paths
    candidates = glob.glob("robot-logs/**/*.wpilog", recursive=True)
    if not candidates:
        return []
    return [max(candidates, key=run_time)]


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Post-match WPILOG analyzer.")
    parser.add_argument("paths", nargs="*", help="log file(s); default: newest under robot-logs/")
    parser.add_argument("--json", action="store_true",
                        help="emit a machine-readable diagnostic bundle instead of the text one-pager")
    parser.add_argument("--channel", metavar="NAME[,NAME...]",
                        help="with --json, also dump full [tSec, value] series for these "
                             "comma-separated channels (e.g. battery,Lift/outputPower)")
    parser.add_argument("--stats", action="store_true",
                        help="min/mean/median/max of each --channel instead of its series")
    parser.add_argument("--where", action="append", default=[], metavar="CONDITION",
                        help="periods when CHANNEL<op>VALUE held, op one of < <= > >= = != "
                             "(e.g. 'battery<11'); repeat to require all of them")
    parser.add_argument("--from", dest="t_from", type=float, metavar="SEC",
                        help="only from this time, in seconds from the op-mode start")
    parser.add_argument("--to", dest="t_to", type=float, metavar="SEC", help="only up to this time")
    args = parser.parse_args()
    names = [n for n in (args.channel or "").split(",") if n]
    asking = args.stats or bool(args.where) or args.t_from is not None or args.t_to is not None
    if args.stats and not names:
        parser.error("--stats needs --channel")
    if asking and not names and not args.where:
        parser.error("--from and --to need --channel or --where")

    paths = resolve_paths(args.paths)
    if not paths:
        print("no .wpilog files under ./robot-logs — run `make pull-logs` first", file=sys.stderr)
        return 1

    if asking:
        import json
        answers = []
        for path in paths:
            records, channel_types, truncated = parse_wpilog(path)
            report = build_report(records, channel_types, path, truncated)
            zero = clock_zero(report)
            try:
                answer = query(records, channel_types, names, args.stats, args.where,
                               args.t_from, args.t_to, zero)
            except ValueError as error:
                print(f"{path}: {error}", file=sys.stderr)
                return 1
            answers.append({"file": path, "clock": "op-mode start" if zero else "log start",
                            "truncated": truncated, **answer})
        print(json.dumps(answers[0] if len(answers) == 1 else answers, separators=(",", ":")))
        return 0

    if args.json:
        import json
        bundles = []
        for path in paths:
            records, channel_types, truncated = parse_wpilog(path)
            report = build_report(records, channel_types, path, truncated)
            bundle = to_json_dict(report)
            if args.channel:
                bundle["series"] = dump_channels(records, names, clock_zero(report))
            bundles.append(bundle)
        print(json.dumps(bundles[0] if len(bundles) == 1 else bundles, indent=2))
        return 0

    for path in paths:
        records, channel_types, truncated = parse_wpilog(path)
        print_text_report(build_report(records, channel_types, path, truncated))
    return 0


if __name__ == "__main__":
    sys.exit(main())
