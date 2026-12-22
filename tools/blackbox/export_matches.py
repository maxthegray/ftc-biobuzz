#!/usr/bin/env python3
"""Write matches labelled in Black Box to one HTML file: the viewer and their logs, read-only, with no server."""

import argparse
import base64
import gzip
import json
import re
from pathlib import Path

from log_viewer import ASSETS, ROOT, LogLibrary, analyze_wpilog, json_safe


def chosen(matches, name, day):
    """That match, or every match of the day; the newest day that has any unless one is given."""
    found = [match for match in matches if (not name or match["name"].lower() == name.strip().lower())
             and (not day or match["day"] == day)]
    if not found:
        known = "\n".join(f"  {match['day']} {match['name']}" for match in sorted(matches, key=lambda match: match["day"], reverse=True))
        raise SystemExit(f"No match is labelled {' '.join(filter(None, (day, name))) or 'yet'}. "
                         + (f"The labelled ones:\n{known}" if known else "Label one in Black Box (make viewer) first."))
    newest = max(match["day"] for match in found)
    return [match for match in found if match["day"] == newest]


def rounded(value):
    if isinstance(value, float):
        return float(f"{value:.6g}")
    if isinstance(value, (list, tuple)):
        return [rounded(item) for item in value]
    return value


def packed(value):
    body = json.dumps(json_safe(value), allow_nan=False, separators=(",", ":")).encode()
    return base64.b64encode(gzip.compress(body, 9)).decode()


def shared_run(library, ident):
    """The run as viewer/shared.mjs unpacks it."""
    overview, records = library.overview(ident), library.load(ident)[0]
    playback = list(overview.pop("playback"))
    series = {}
    for name, points in records.items():
        times = [ts for ts, _ in points]
        series[name] = [now - before for before, now in zip([0, *times], times)], [rounded(value) for _, value in points]
    return packed({"overview": overview, "playback": playback, "problems": library.problems(ident), "series": series})


def bundled(source):
    return re.sub(r"from '\./([^']+)'", r"from 'blackbox/\1'", source).replace("/icons.svg#", "#icon-")


def modules():
    """An import map holding app.js, shared.mjs and everything they import."""
    urls, waiting = {}, ["app.js", "shared.mjs"]
    while waiting:
        name = waiting.pop()
        if f"blackbox/{name}" in urls:
            continue
        source = (ASSETS / name).read_text()
        urls[f"blackbox/{name}"] = "data:text/javascript;base64," + base64.b64encode(bundled(source).encode()).decode()
        waiting += re.findall(r"from '\./([^']+)'", source)
    return {"imports": urls}


START = """import {state} from 'blackbox/ui.js';
import {sharedApi} from 'blackbox/shared.mjs';
const text = id => document.getElementById(id).textContent;
state.shared = sharedApi(JSON.parse(text('shared')), text);
await import('blackbox/app.js');"""


def page(title, shared, runs):
    # "<" is only ever inside a JSON string here, and "</script>" in a note would end the block.
    as_json = lambda value: json.dumps(value).replace("<", "\\u003c")
    icons = (ASSETS / "icons.svg").read_text().replace(' id="', ' id="icon-').replace("<svg ", "<svg hidden ", 1)
    replacements = {
        '<html lang="en">': '<html lang="en" data-shared>',
        "<title>Black Box</title>": f"<title>{title.replace('&', '&amp;').replace('<', '&lt;')} · Black Box</title>",
        '<script src="/theme.js"></script>': f"<script>{(ASSETS / 'theme.js').read_text()}</script>",
        '<link rel="stylesheet" href="/style.css">': f"<style>{(ASSETS / 'style.css').read_text()}</style>",
        '<a class="brand" href="/">': '<a class="brand" href="">',
        ' href="/3d"': "",
        '<script type="module" src="/app.js"></script>': "\n".join([
            icons,
            f'<script type="application/json" id="shared">{as_json(shared)}</script>',
            *(f'<script type="text/plain" id="{ident}">{body}</script>' for ident, body in runs.items()),
            f'<script type="importmap">{as_json(modules())}</script>',
            f'<script type="module">{START}</script>']),
    }
    html = bundled((ASSETS / "index.html").read_text())
    for old, new in replacements.items():
        if html.count(old) != 1:
            raise ValueError(f"viewer/index.html changed: expected {old} once")
        html = html.replace(old, new)
    return html


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--match", help='as labelled in Black Box, like "Playoff 3"; every match of the day without it')
    parser.add_argument("--day", help="YYYY-MM-DD; the newest without it")
    parser.add_argument("--logs", type=Path, default=ROOT / "robot-logs")
    args = parser.parse_args(arguments)
    library = LogLibrary(args.logs)
    labels = library.labels()["labels"]
    matches = chosen(labels["matches"], args.match, args.day)
    day, names = matches[0]["day"], {run for match in matches for run in match["runs"]}
    paths = {path.name: path for path in library.directory.rglob("*.wpilog") if path.name in names}
    for name in sorted(names - paths.keys()):
        print(f"Left out, its log isn't in {args.logs}: {name}")
    if not paths:
        raise SystemExit("None of its logs are here. Nothing was written.")
    logs, runs = [], {}
    for path in sorted(paths.values(), key=analyze_wpilog.run_time, reverse=True):
        library.summarize(path)
        log = library.register(path)
        logs.append(log)
        runs[log["id"]] = shared_run(library, log["id"])
    title = f"{day} {matches[0]['name'] if args.match else 'matches'}"
    shared = {"logs": logs, "labels": {"competitions": [day] if day in labels["competitions"] else [], "types": {}, "matches": matches}}
    out = library.directory / "shared" / (re.sub(r"[^\w .()-]+", "-", title) + ".html")
    out.parent.mkdir(exist_ok=True)
    out.write_text(page(title, shared, runs))
    print(f"{out} ({out.stat().st_size / 1e6:.1f} MB): send it to anyone; it opens in a browser.")


if __name__ == "__main__":
    main()
