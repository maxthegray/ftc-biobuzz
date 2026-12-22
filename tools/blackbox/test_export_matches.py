import base64
import contextlib
import gzip
import io
import json
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import export_matches
from log_viewer import LogLibrary, json_safe
from test_log_viewer import fixture

AUTO = "RedAuto-20261220-155136-000-1.wpilog"
TELEOP = "RedTeleOp-20261220-155245-000-1.wpilog"
OTHER = "BlueTeleOp-20261220-113002-000-1.wpilog"
OLDER = "RedTeleOp-20261101-100000-000-1.wpilog"


def match(day, name, *runs, note=""):
    return {"day": day, "name": name, "alliance": "Red", "note": note, "runs": list(runs)}


def embedded(page, ident):
    return re.search(rf'<script type="[^"]*" id="{ident}">([^<]*)</script>', page)[1]


class ExportTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.logs = Path(self.temp.name)
        for name in (AUTO, TELEOP, OTHER, OLDER):
            (self.logs / name).write_bytes(fixture())
        self.label([match("2026-11-01", "Playoff 3", OLDER),
                    match("2026-12-20", "Qual 2", OTHER, note="driver mixed up </script> the alliance"),
                    match("2026-12-20", "Playoff 3", AUTO, TELEOP)])

    def label(self, matches):
        (self.logs / "labels.json").write_text(json.dumps(
            {"competitions": ["2026-11-01", "2026-12-20"], "types": {"Test-20261220-080000-000-1.wpilog": "test"}, "matches": matches}))

    def export(self, *args):
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed):
            export_matches.main(["--logs", str(self.logs), *args])
        files = list((self.logs / "shared").iterdir())
        self.assertEqual(1, len(files))
        self.printed = printed.getvalue()
        return files[0].name, files[0].read_text()

    def test_one_match_carries_its_runs_and_nothing_about_the_others(self):
        name, page = self.export("--match", "playoff 3")
        self.assertEqual("2026-12-20 Playoff 3.html", name)
        shared = json.loads(embedded(page, "shared"))
        self.assertEqual([TELEOP, AUTO], [log["name"] for log in shared["logs"]])
        self.assertEqual({"competitions": ["2026-12-20"], "types": {}, "matches": [match("2026-12-20", "Playoff 3", AUTO, TELEOP)]},
                         shared["labels"])
        self.assertTrue(all(log["scanned"] and not log["uploaded"] for log in shared["logs"]))
        self.assertNotIn(str(self.logs), page)

    def test_without_a_match_the_newest_day_goes_in_whole(self):
        name, page = self.export()
        self.assertEqual("2026-12-20 matches.html", name)
        self.assertEqual({AUTO, TELEOP, OTHER}, {log["name"] for log in json.loads(embedded(page, "shared"))["logs"]})
        self.assertIn("</script> the alliance", json.loads(embedded(page, "shared"))["labels"]["matches"][0]["note"])

    def test_a_day_picks_the_older_match_of_the_same_name(self):
        name, page = self.export("--match", "Playoff 3", "--day", "2026-11-01")
        self.assertEqual("2026-11-01 Playoff 3.html", name)
        self.assertEqual([OLDER], [log["name"] for log in json.loads(embedded(page, "shared"))["logs"]])

    def test_an_unknown_match_lists_the_real_ones(self):
        with self.assertRaises(SystemExit) as stopped:
            self.export("--match", "Playoff 4")
        for expected in ("Playoff 4", "2026-12-20 Playoff 3", "2026-12-20 Qual 2", "2026-11-01 Playoff 3"):
            self.assertIn(expected, str(stopped.exception))

    def test_archived_logs_are_found_and_missing_ones_are_named(self):
        (self.logs / "archive").mkdir()
        (self.logs / AUTO).rename(self.logs / "archive" / AUTO)
        (self.logs / TELEOP).unlink()
        _, page = self.export("--match", "Playoff 3")
        self.assertEqual([AUTO], [log["name"] for log in json.loads(embedded(page, "shared"))["logs"]])
        self.assertIn(TELEOP, self.printed)

    def test_a_match_with_no_logs_left_stops(self):
        (self.logs / AUTO).unlink()
        (self.logs / TELEOP).unlink()
        with self.assertRaises(SystemExit):
            self.export("--match", "Playoff 3")

    def test_every_run_holds_what_the_server_would_send(self):
        _, page = self.export("--match", "Playoff 3")
        ident = json.loads(embedded(page, "shared"))["logs"][0]["id"]
        run = json.loads(gzip.decompress(base64.b64decode(embedded(page, ident))))
        library = LogLibrary(self.logs)
        library.summarize(self.logs / TELEOP)
        served = library.overview(library.register(self.logs / TELEOP)["id"])
        channels = [channel["name"] for channel in served["channels"]]
        playback = served.pop("playback")
        self.assertEqual(json.loads(json.dumps(json_safe(served))), run["overview"])
        self.assertEqual(list(playback), run["playback"])
        self.assertEqual(json.loads(json.dumps(json_safe(library.problems(ident)))), run["problems"])
        self.assertEqual(set(channels), set(run["series"]))
        steps, values = run["series"]["pose"]
        self.assertEqual([1_000_001, 1_000_000], steps)
        self.assertEqual([[8, 56, 1.5708], [20, 60, None]], values)
        self.assertEqual("instrumented", run["overview"]["report"]["commandHistoryCoverage"])

    def test_the_page_needs_no_other_file(self):
        _, page = self.export("--match", "Playoff 3")
        modules = json.loads(re.search(r'<script type="importmap">([^<]*)</script>', page)[1])["imports"]
        sources = {name: base64.b64decode(url.partition("base64,")[2]).decode() for name, url in modules.items()}
        self.assertIn("app.js", " ".join(sources))
        for source in (page, *sources.values()):
            self.assertNotRegex(source, r"""(?:src|href)=["']/|from ['"]\.|/icons\.svg""")
        for source in sources.values():
            for wanted in re.findall(r"^import .* from '([^']+)'", source, re.M):
                self.assertIn(wanted, sources)

    def test_icons_do_not_take_the_ids_of_the_pages_own_buttons(self):
        _, page = self.export("--match", "Playoff 3")
        ids = re.findall(r'\sid="([^"]+)"', page)
        self.assertEqual(len(ids), len(set(ids)))
        for wanted in re.findall(r'<use href="#([^"]+)"', page):
            self.assertIn(f'<symbol id="{wanted}"', page)


if __name__ == "__main__":
    unittest.main()
