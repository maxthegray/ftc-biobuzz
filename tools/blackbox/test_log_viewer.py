import gzip
import http.client
import json
import math
import re
import struct
import sys
import tempfile
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import feed_wait
import hive
import log_viewer
from log_viewer import LogLibrary, ThreadingHTTPServer, handler_for, json_safe, problems, scan_run, status


def fixture(truncated=False):
    data = bytearray(b"WPILOG\x00\x01\x00\x00\x00\x00")

    def record(entry, timestamp, payload):
        data.extend(b"\x3f" + struct.pack("<III", entry, len(payload), timestamp) + payload)

    def string(value):
        encoded = value.encode()
        return struct.pack("<I", len(encoded)) + encoded

    channels = [("pose", "double[]"), ("Field/Robot", "struct:Pose2d"),
                ("battery", "double"), ("commands/events", "string"),
                ("commands/lost", "int64"), ("events", "string")]
    for i, (name, kind) in enumerate(channels, 1):
        record(0, 0, b"\x00" + struct.pack("<I", i) + string(name) + string(kind) + string(""))
    record(1, 1_000_001, struct.pack("<ddd", 8, 56, math.pi / 2))
    record(2, 1_000_001, struct.pack("<ddd", -0.5, 1.3, 3.14))
    record(1, 2_000_001, struct.pack("<ddd", 20, 60, float("nan")))
    record(3, 1_000_001, struct.pack("<d", 12.4))
    record(4, 1_000_001, b"START #1 Drive hold")
    record(4, 1_000_002, b"FINISH #1 Drive hold")
    record(5, 1, struct.pack("<q", 0))
    record(6, 1_000_002, b"start")
    if truncated:
        data.extend(b"\x3f\x01")
    return data


class ViewerTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.logs = self.root / "logs"
        self.uploads = self.root / "uploads"
        self.logs.mkdir()
        self.uploads.mkdir()
        self.path = self.logs / "Native-20260916-120000-000-1.wpilog"
        self.path.write_bytes(fixture(truncated=True))
        self.library = LogLibrary(self.logs, self.uploads)
        self.ident = self.library.catalog()[0]["id"]

    def tearDown(self):
        self.temp.cleanup()

    def test_channels_that_never_change_are_flagged(self):
        nan = float("nan")
        for series, expected in (([], True), ([(1, False)], True), ([(1, 2.0), (2, 2.0)], True), ([(1, nan), (2, nan)], True),
                                 ([(1, -0.0), (2, 0.0)], True), ([(1, nan), (2, 3.0)], False), ([(1, 3.0), (2, nan)], False),
                                 ([(1, [0.0, 0.0]), (2, [0.0, 0.0])], True), ([(1, [0.0, 0.0]), (2, [0.0, 1.0])], False)):
            self.assertEqual(expected, log_viewer.unchanged(series), series)
        flags = {channel["name"]: channel["constant"] for channel in self.library.overview(self.ident)["channels"]}
        self.assertFalse(flags["pose"])
        self.assertTrue(flags["commands/lost"])

    def test_the_viewers_own_modules_are_all_served(self):
        source = Path(log_viewer.__file__).read_text()
        for script in log_viewer.ASSETS.glob("*.*js"):
            if ".test." not in script.name:
                self.assertIn(f'"/{script.name}"', source)

    def test_every_channel_the_page_plays_back_is_sent(self):
        made_by_the_page = {"Turret/servoAngleDeg"}
        read = {name for script in log_viewer.ASSETS.glob("*.*js") if ".test." not in script.name
                for name in re.findall(r"""playback\??\.?\[['"]([^'"]+)['"]\]""", script.read_text())}
        self.assertIn("Turret/angleDeg", read)
        self.assertEqual(set(), read - made_by_the_page - set(log_viewer.PLAYBACK_CHANNELS))

    def test_native_pose_and_microsecond_command_times_survive(self):
        run = self.library.overview(self.ident)
        self.assertEqual([1.000001, [8, 56, math.pi / 2]], run["playback"]["pose"][0])
        self.assertNotIn("Field/Robot", run["playback"])
        self.assertTrue(run["report"]["truncated"])
        self.assertEqual("instrumented", run["report"]["commandHistoryCoverage"])
        execution = run["report"]["commandExecutions"][0]
        self.assertEqual(1.000001, execution["startSec"])
        self.assertEqual(1.000002, execution["endSec"])
        self.assertEqual(2.000001, run["endSec"])

    def test_nonfinite_values_are_gaps_in_valid_json(self):
        result = self.library.series(self.ident, ["pose", "missing"])
        encoded = json.dumps(json_safe(result), allow_nan=False)
        decoded = json.loads(encoded)
        self.assertIsNone(decoded["pose"][1][1][2])
        self.assertEqual([], decoded["missing"])

    def test_several_runs_stay_decoded_for_overlays(self):
        other = self.logs / "Other-20260916-130000-000-1.wpilog"
        other.write_bytes(fixture())
        second = self.library.register(other)["id"]
        self.library.overview(self.ident)
        self.library.overview(second)
        self.assertEqual({self.ident, second}, set(self.library.cache))
        for n in range(8):
            extra = self.logs / f"Extra-20260916-14000{n}-000-1.wpilog"
            extra.write_bytes(fixture())
            self.library.overview(self.library.register(extra)["id"])
        self.assertEqual(6, len(self.library.cache))
        self.assertNotIn("problems", self.library.overview(self.ident)["report"])
        self.assertEqual({"Pose jump": 1, "Log ends early": 1}, self.library.problems(self.ident)["counts"])

    def test_the_page_gets_the_hive_tips(self):
        self.assertEqual({}, self.library.overview(self.ident)["report"]["hiveTips"])
        self.assertIn("Hive/RED/raised", self.library.overview(self.ident)["playback"])

    def test_arbitrary_file_paths_cannot_be_requested(self):
        with self.assertRaises(KeyError):
            self.library.overview("../../README.md")
        outside = self.root / "outside.wpilog"
        outside.write_bytes(fixture())
        (self.logs / "escape.wpilog").symlink_to(outside)
        self.assertEqual(1, len(self.library.catalog()))

    def test_archived_runs_are_not_listed(self):
        (self.logs / "archive").mkdir()
        (self.logs / "archive" / "Old-20260101-120000-000-1.wpilog").write_bytes(fixture())
        self.assertEqual([self.path.name], [log["name"] for log in self.library.catalog()])

    def test_empty_and_wrong_format_files(self):
        empty = self.logs / "empty.wpilog"
        empty.write_bytes(b"WPILOG\x00\x01\x00\x00\x00\x00")
        result = self.library.overview(self.library.register(empty)["id"])
        self.assertTrue(result["report"]["empty"])
        self.assertEqual(0, result["endSec"])
        wrong = self.logs / "wrong.wpilog"
        wrong.write_bytes(b"not a log file")
        with self.assertRaises(ValueError):
            self.library.overview(self.library.register(wrong)["id"])

    def test_local_http_load_upload_and_origin_boundary(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler_for(self.library))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        connection = http.client.HTTPConnection("127.0.0.1", server.server_port)
        try:
            connection.request("GET", f"/api/log?id={self.ident}", headers={"Accept-Encoding": "gzip"})
            response = connection.getresponse()
            data = response.read()
            if response.getheader("Content-Encoding") == "gzip":
                data = gzip.decompress(data)
            self.assertEqual(200, response.status)
            self.assertEqual([8, 56, math.pi / 2], json.loads(data)["playback"]["pose"][0][1])
            connection.request("POST", "/api/upload?name=Imported.wpilog", body=fixture())
            response = connection.getresponse()
            imported = json.loads(response.read())
            self.assertEqual(200, response.status)
            self.assertEqual("Imported.wpilog", self.library.overview(imported["id"])["name"])
            for path in ("/3d", "/field3d.js", "/vendor/three/three.module.js", "/vendor/three/OrbitControls.js",
                         "/icons.svg"):
                connection.request("GET", path)
                response = connection.getresponse()
                response.read()
                self.assertEqual(200, response.status, path)
            connection.request("GET", "/vendor/three/package.json")
            response = connection.getresponse()
            response.read()
            self.assertEqual(404, response.status)
            connection.request("GET", "/api/logs", headers={"Origin": "https://example.com"})
            response = connection.getresponse()
            response.read()
            self.assertEqual(403, response.status)
            connection.request("POST", "/api/upload?name=bad.wpilog", body=b"invalid")
            response = connection.getresponse()
            response.read()
            self.assertEqual(400, response.status)
            self.assertEqual(1, len(list(self.uploads.iterdir())))
        finally:
            connection.close()
            server.shutdown()
            server.server_close()
            thread.join()


if __name__ == "__main__":
    unittest.main()


def seconds(*points):
    return [(round(t * 1e6), v) for t, v in points]


class LabelsTest(unittest.TestCase):
    LABELS = {"competitions": ["2026-12-20"], "types": {"Red-20261220-160020-182-1.wpilog": "test"},
              "matches": [{"day": "2026-12-20", "name": "Qual 9", "alliance": "Red", "note": "died from ESD – loose lead",
                           "runs": ["RedAuto-20261220-120903-057-1.wpilog", "RedTeleOp-20261220-121431-623-1.wpilog"]}]}

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.file = self.root / "labels.json"
        self.library = LogLibrary(self.root, self.root)

    def test_labels_start_empty_and_survive_a_restart(self):
        empty = self.library.labels()
        self.assertEqual({"revision": "", "labels": {"competitions": [], "types": {}, "matches": []}}, empty)
        self.assertFalse(self.file.exists())
        saved = self.library.save_labels(empty["revision"], self.LABELS)
        self.assertEqual(self.LABELS, saved["labels"])
        self.assertEqual(saved, LogLibrary(self.root, self.root).labels())
        self.assertEqual(["labels.json"], [path.name for path in self.root.iterdir()])

    def test_an_unreadable_file_is_an_error_and_is_never_overwritten(self):
        for body in (b"{not json", b"\xff\xfe", b"[]", b'{"competitions": [], "types": {"a": "match"}, "matches": []}'):
            self.file.write_bytes(body)
            with self.assertRaisesRegex(ValueError, "labels.json"):
                self.library.labels()
            for revision in ("", "anything"):
                with self.assertRaisesRegex(ValueError, "labels.json"):
                    self.library.save_labels(revision, self.LABELS)
            self.assertEqual(body, self.file.read_bytes())

    def test_a_save_over_someone_elses_change_is_refused(self):
        self.library.save_labels("", self.LABELS)
        before = self.file.read_bytes()
        with self.assertRaisesRegex(ValueError, "changed"):
            self.library.save_labels("", {"competitions": [], "types": {}, "matches": []})
        self.assertEqual(before, self.file.read_bytes())

    def test_malformed_labels_are_refused(self):
        match = self.LABELS["matches"][0]
        for labels in (None, {}, {**self.LABELS, "types": {"a": []}}, {**self.LABELS, "matches": [{**match, "note": None}]},
                       {**self.LABELS, "matches": [match, match]}):
            with self.assertRaises(ValueError):
                self.library.save_labels("", labels)
        self.assertFalse(self.file.exists())

    def test_the_endpoint_saves_for_this_page_only(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler_for(self.library))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        connection = http.client.HTTPConnection("127.0.0.1", server.server_port)

        def request(method, body=None, headers={}):
            connection.request(method, "/api/labels", body=body, headers=headers)
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        try:
            body = json.dumps({"revision": "", "labels": self.LABELS})
            self.assertEqual(403, request("POST", body, {"Origin": "https://example.com"})[0])
            self.assertEqual(400, request("POST", b"{")[0])
            self.assertEqual(400, request("POST", b"[]")[0])
            self.assertFalse(self.file.exists())
            status, saved = request("POST", body, {"Origin": f"http://127.0.0.1:{server.server_port}"})
            self.assertEqual((200, self.LABELS), (status, saved["labels"]))
            self.assertEqual((200, saved), request("GET"))
            self.file.write_text("{")
            status, error = request("GET")
            self.assertEqual(400, status)
            self.assertIn("labels.json", error["error"])
        finally:
            connection.close()
            server.shutdown()
            server.server_close()
            thread.join()


class ShotsTest(unittest.TestCase):
    NAME = "Red-20261220-155245-314-1.wpilog"
    SHOTS = {NAME: [{"burst": 3, "balls": [{"result": "made", "leftSec": 6.76}, {"result": "missed", "note": "short"}]},
                    {"burst": 4, "balls": []}]}

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.file = self.root / "shots.json"
        (self.root / self.NAME).write_bytes(fixture())
        self.library = LogLibrary(self.root, self.root)
        self.ident = self.library.catalog()[0]["id"]

    def opened(self):
        run = self.library.overview(self.ident)
        return run["shots"], run["shotsError"]

    def test_a_run_opens_with_its_own_shots(self):
        self.assertEqual(([], None), self.opened())
        self.file.write_text(json.dumps({**self.SHOTS, "Other-20261220-160000-000-1.wpilog": []}))
        self.assertEqual((self.SHOTS[self.NAME], None), self.opened())

    def test_a_broken_file_is_reported_and_the_run_still_opens(self):
        for body in (b"{", b"\xff", b"[]", b'{"a": {}}',
                     *(json.dumps({"a": [shot]}).encode() for shot in (
                         None, {"burst": "3", "balls": []}, {"burst": 3}, {"burst": 3, "balls": [None]},
                         {"burst": 3, "balls": [{"result": "in"}]}, {"burst": 3, "balls": [{"result": "made", "note": 5}]},
                         {"burst": 3, "balls": [{"result": "made", "leftSec": "6.7"}]},
                         {"burst": 3, "balls": [{"result": "made", "leftSec": None}]})),
                     json.dumps({"a": [{"burst": 3, "balls": []}] * 2}).encode()):
            self.file.write_bytes(body)
            shots, error = self.opened()
            self.assertEqual([], shots, body)
            self.assertIn("shots.json", error or "", body)

    def test_the_page_can_load_the_shot_code(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler_for(self.library))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        connection = http.client.HTTPConnection("127.0.0.1", server.server_port)
        try:
            connection.request("GET", "/shots.mjs")
            self.assertEqual(200, connection.getresponse().status)
        finally:
            connection.close()
            server.shutdown()
            server.server_close()
            thread.join()


class ProblemTest(unittest.TestCase):
    def kinds(self, records, report=None):
        return [(p["kind"], p["severity"], p["startSec"], p["endSec"], p["detail"]) for p in problems(records, report or {})[0]]

    def test_battery_sag_merges_bursts_and_ignores_dead_readings(self):
        records = {"battery": seconds((0, 12.5), (1, 0.0), (2, 9.2), (3, 12.0), (6, 7.9), (6.5, 9.0), (7, 12.1),
                                      (20, 9.4), (21, 12.0))}
        self.assertEqual([("Battery sag", "fault", 2, 7, "min 7.90 V · 2.00 s under 9.5 V in 2 dips"),
                          ("Battery sag", "warn", 20, 21, "min 9.40 V · 1.00 s under 9.5 V")],
                         self.kinds(records))

    def test_loop_spikes_skip_the_startup_loops(self):
        records = {"loop/totalNanos": seconds((0, 9e6), (0.01, 90e6), (0.02, 9e6), (5, 64e6), (5.01, 9e6))}
        self.assertEqual([("Loop spike", "warn", 5, 5.01, "peak 64 ms")], self.kinds(records))
        records = {"loop/totalNanos": seconds((0, 9e6), (0.01, 9e6), (5, 64e6), (5.01, 70e6), (5.02, 9e6))}
        self.assertEqual([("Loop spike", "warn", 5, 5.02, "peak 70 ms · 2 slow loops")], self.kinds(records))

    def test_disconnects_count_only_after_a_connection(self):
        records = {"Limelight/connected": seconds((0, False), (1, True), (2, False), (4, True)),
                   "Pinpoint/connected": seconds((0, False), (9, False))}
        self.assertEqual([("Limelight disconnected", "fault", 2, 4, "for 2.00 s")], self.kinds(records))

    def test_pose_jumps_and_word_bounded_fault_events(self):
        records = {"pose": seconds((0, [0.0, 0.0, 0.0]), (0.01, [1.0, 0.0, 0.0]), (0.02, [float("nan"), 0.0, 0.0]),
                                   (0.03, [9.0, 0.0, 0.0]), (0.04, [13.0, 0.0, 0.0])),
                   "loop/totalNanos": seconds((0, 9e6)),
                   "events": seconds((1, "schedule default Drive: teleop drive"), (2, "LOCALIZER FAULT: Pinpoint status NOT_READY"),
                                     (3, "LOOP OVERRUN: 146 ms"))}
        self.assertEqual([("Pose jump", "warn", 0.04, 0.04, "4.0 in"),
                          ("Fault event", "fault", 2, 2, "LOCALIZER FAULT: Pinpoint status NOT_READY")], self.kinds(records))

    def test_a_pose_reset_as_the_op_mode_stops_is_not_a_jump(self):
        records = {"pose": seconds((0, [0.0, 0.0, 0.0]), (5, [10.0, 0.0, 0.0]), (9.995, [80.0, 0.0, 0.0])),
                   "events": seconds((10, "stop"))}
        self.assertEqual([("Pose jump", "warn", 5, 5, "10.0 in")], self.kinds(records))

    def test_failed_commands_and_cut_off_logs(self):
        report = {"commandFailures": [{"tSec": 3.5, "text": "#2 Lift up: timeout"}], "truncated": True}
        self.assertEqual([("Command failed", "fault", 3.5, 3.5, "#2 Lift up: timeout"),
                          ("Log ends early", "warn", 4, 4, "the last record was cut off")],
                         self.kinds({"battery": seconds((4, 12.0))}, report))


class StatusTest(unittest.TestCase):
    def spans(self, records):
        return [(a["subsystem"], a["status"], a["startSec"], a["endSec"]) for a in status(records)["spans"]]

    def test_driving_merges_short_stops_and_the_intake_runs_beside_it(self):
        records = {"velocity": seconds((0, [0.0, 0.0, 0.0]), (1, [20.0, 0.0, 0.0]), (2, [0.0, 0.0, 0.0]),
                                       (2.2, [0.0, 0.0, 1.0]), (3, [1.0, 0.0, 0.0]), (6, [0.0, 0.0, 0.0])),
                   "driveMode": seconds((0, "IDLE")),
                   "Intake/power": seconds((0, 0.0), (1.5, 1.0), (4, 0.0), (5, -1.0), (5.5, 0.0))}
        records["driveMode"] = seconds((0, "IDLE"), (4, "FOLLOWING"), (5, "IDLE"))
        self.assertEqual([("Drive", "Driving", 1, 3), ("Intake", "Intaking", 1.5, 4), ("Drive", "Following path", 4, 5),
                          ("Intake", "Ejecting", 5, 5.5)], self.spans(records))
        self.assertEqual(["Drive", "Intake"], status(records)["subsystems"])

    def test_teleop_drive_shows_only_pushes_past_the_coast(self):
        stopped, on = [0.0] * 4, [0.5] * 4
        records = {"driveMode": seconds((0, "TELEOP")),
                   "Drive/motors/power": seconds((0, on), (1, stopped), (1.5, stopped), (2, stopped), (3, stopped), (4, stopped)),
                   "velocity": seconds((0, [20.0, 0.0, 0.0]), (1, [15.0, 0.0, 0.0]), (1.5, [3.0, 0.0, 0.0]),
                                       (2, [0.0, 0.0, 0.0]), (3, [10.0, 0.0, 0.0]), (4, [0.0, 0.0, 0.0]))}
        self.assertEqual(["Drive"], status(records)["subsystems"])
        self.assertEqual([("Drive", "Pushed", 3, 4)], self.spans(records))

    def test_a_shot_spins_up_readies_and_fires_through_the_open_aperture(self):
        for aperture in ("Transfer/apertureOpen", "Transfer/blockerOpen"):
            self.assert_a_shot_fires_through(aperture)

    def assert_a_shot_fires_through(self, aperture):
        records = {"Shooter/targetRpm": seconds((0, 0.0), (1, 2400.0), (4, 0.0)),
                   "Shooter/atSpeed": seconds((0, False), (1.5, True)),
                   aperture: seconds((0, False), (2, True), (3.5, False)),
                   "Transfer/motorPower": seconds((0, 0.0), (0.5, 1.0), (0.7, 0.0), (2.2, 1.0), (3.5, 0.0))}
        self.assertEqual([("Feeder", "Feeding", 0.5, 0.7), ("Shooter", "Spinning up", 1, 1.5), ("Shooter", "Ready", 1.5, 2),
                          ("Shooter", "Shooting", 2, 3.5), ("Feeder", "Firing", 2.2, 3.5), ("Shooter", "Ready", 3.5, 4)],
                         self.spans(records))

    def test_the_turret_locks_on_target_and_seeks_on_the_stick(self):
        records = {"Turret/aimMode": seconds((0, "MANUAL"), (1, "CAMERA"), (3, "ODOMETRY"), (4, "REMEMBERED"), (6, "NONE")),
                   "Turret/onTarget": seconds((0, False), (2, True), (3.5, True), (5, False))}
        self.assertEqual([("Turret", "Seeking", 0, 1), ("Turret", "Camera aim", 1, 2), ("Turret", "Locked", 2, 3),
                          ("Turret", "Locked (odometry)", 3, 4), ("Turret", "Locked (remembered)", 4, 5), ("Turret", "Remembered aim", 5, 6)],
                         self.spans(records))

    def test_every_turret_status_has_a_color_on_the_page(self):
        page = (log_viewer.ASSETS / "app.js").read_text()
        colors = page[page.index("const STATUS_COLORS"):page.index("const statusColor")]
        for status in [*log_viewer.TURRET_STATUS.values(), *log_viewer.TURRET_LOCKED.values()]:
            self.assertRegex(colors, rf"\b{re.escape(status)}'?:")


class FeedWaitTest(unittest.TestCase):
    READY = {"velocity": seconds((0, [0.0, 0.0, 0.0])), "driveMode": seconds((0, "TELEOP")),
             "Shooter/atSpeed": seconds((0, True)), "Shooter/smoothedRpm": seconds((0, 2100.0)), "Shooter/targetRpm": seconds((0, 2100.0)),
             "Turret/onTarget": seconds((0, True)), "Turret/goalCentred": seconds((0, True)), "Turret/goalTxDeg": seconds((0, 1.0)),
             "Turret/aimMode": seconds((0, "CAMERA")), "Limelight/connected": seconds((0, True)), "TagFix/snapped": seconds((0, True)),
             "commands/events": seconds((0, "START #1 Drive teleop"), (1, "START #7 Burst"), (5, "FINISH #7 Burst")), "events": []}

    def rebuilt(self, channel, **changes):
        derived = feed_wait.analyze({**self.READY, **{name.replace("__", "/"): series for name, series in changes.items()}})
        return [(ts / 1e6, value) for ts, value in derived.get(f"Transfer/{channel}", (None, []))[1]]

    def waits(self, **changes):
        return self.rebuilt("waitingOn", **changes)

    def test_a_shot_names_what_holds_it_until_it_feeds(self):
        self.assertEqual([(1, "robot moving, turret"), (2, "turret"), (3, "")],
                         self.waits(velocity=seconds((0, [20.0, 0.0, 0.0]), (2, [0.0, 0.0, 0.0])),
                                    Turret__onTarget=seconds((0, False), (3.1, True)),
                                    events=seconds((3, "BURST 1 distance=33.0 rpm=2143"))))

    def test_a_shot_that_never_feeds_waits_until_it_ends(self):
        self.assertEqual([(1, "flywheel slow"), (2, "flywheel fast"), (5, "")],
                         self.waits(Shooter__atSpeed=seconds((0, False)), Shooter__smoothedRpm=seconds((0, 1500.0), (2, 2400.0))))
        self.assertEqual([(1, "no goal"), (2, "goal not centred"), (5, "")],
                         self.waits(Turret__goalCentred=seconds((0, False)), Turret__goalTxDeg=seconds((0, math.nan), (2, 9.0))))

    def test_an_override_waits_only_for_the_flywheel(self):
        override = seconds((0, "START #1 Drive teleop"), (1, "START #7 Burst override"), (5, "FINISH #7 Burst override"))
        off = {"velocity": seconds((0, [20.0, 0.0, 0.0])), "Turret__onTarget": seconds((0, False)), "Turret__goalCentred": seconds((0, False))}
        self.assertEqual([], self.waits(commands__events=override, **off))
        self.assertEqual([(1, "flywheel slow"), (5, "")],
                         self.waits(commands__events=override, Shooter__atSpeed=seconds((0, False)), Shooter__smoothedRpm=seconds((0, 9.0)), **off))

    def test_a_kingshot_names_what_would_stop_a_normal_shot_until_one_would_feed(self):
        kingshot = {"commands__events": seconds((0, "START #1 Drive teleop"), (1, "START #7 Burst override"), (5, "FINISH #7 Burst override")),
                    "events": seconds((1.2, "BURST 1 distance=33.0 aimError=9.00 source=camera override")),
                    "Turret__onTarget": seconds((0, False), (3, True), (4, False))}
        self.assertEqual([(1, "kingshot"), (5, "")], self.rebuilt("shot", **kingshot))
        self.assertEqual([(1, "turret"), (3, "")], self.rebuilt("skipping", **kingshot))
        self.assertEqual([], self.rebuilt("waitingOn", **kingshot))

    def test_the_dip_from_a_kingshots_own_balls_is_not_held_against_a_normal_shot(self):
        self.assertEqual([(1, "turret"), (3, "")], self.rebuilt(
            "skipping", Shooter__atSpeed=seconds((0, True), (1.5, False)), Turret__onTarget=seconds((0, False), (3, True)),
            commands__events=seconds((0, "START #1 Drive teleop"), (1, "START #7 Burst override"), (5, "FINISH #7 Burst override")),
            events=seconds((1.2, "BURST 1 distance=33.0 source=camera override"))))

    def test_looking_ready_before_it_feeds_is_not_feeding(self):
        # The sample a shot starts on is from before it asked for its own flywheel speed.
        shot = {"Shooter__atSpeed": seconds((0, True), (1.1, False), (2, True)), "Shooter__smoothedRpm": seconds((0, 1500.0)),
                "Turret__onTarget": seconds((0, True), (1.5, False), (3, True)),
                "commands__events": seconds((0, "START #1 Drive teleop"), (1, "START #7 Burst override"), (5, "FINISH #7 Burst override")),
                "events": seconds((2, "BURST 1 distance=33.0 source=camera override"))}
        self.assertEqual([(1, "flywheel slow"), (2, "")], self.rebuilt("waitingOn", **shot))
        self.assertEqual([(1, "flywheel slow"), (1.5, "flywheel slow, turret"), (2, "turret"), (3, "")], self.rebuilt("skipping", **shot))

    def test_a_normal_shot_skips_nothing(self):
        off = {"Turret__onTarget": seconds((0, False), (3, True)), "events": seconds((3, "BURST 1 distance=33.0 source=camera"))}
        self.assertEqual([(1, "normal"), (5, "")], self.rebuilt("shot", **off))
        self.assertEqual([], self.rebuilt("skipping", **off))

    def test_a_shot_forced_at_its_time_limit_names_what_it_skipped(self):
        forced = {"Turret__onTarget": seconds((0, False)), "events": seconds((3, "BURST 1 distance=33.0 source=camera forced"))}
        self.assertEqual([(1, "normal"), (3, "forced"), (5, "")], self.rebuilt("shot", **forced))
        self.assertEqual([(1, "turret"), (3, "")], self.rebuilt("waitingOn", **forced))
        self.assertEqual([(3, "turret"), (5, "")], self.rebuilt("skipping", **forced))

    def test_auto_shoots_on_the_move(self):
        # An auto's drive mode reads TELEOP between paths.
        shot = seconds((1, "START #7 Burst"), (5, "FINISH #7 Burst"))
        self.assertEqual([], self.waits(velocity=seconds((0, [20.0, 0.0, 0.0])), commands__events=shot))

    def test_without_the_camera_the_turret_must_aim_from_a_known_pose(self):
        off = {"Limelight__connected": seconds((0, False)), "Turret__goalCentred": seconds((0, False))}
        self.assertEqual([(1, "turret"), (2, "")], self.waits(
            Turret__aimMode=seconds((0, "HOLD"), (2, "ODOMETRY")), events=seconds((2, "BURST 1 distance=33.0 source=odometry")), **off))
        self.assertEqual([(1, "pose unknown"), (5, "")],
                         self.waits(Turret__aimMode=seconds((0, "ODOMETRY")), TagFix__snapped=seconds((0, False)), **off))

    def test_the_robots_own_reasons_are_never_replaced(self):
        self.assertEqual([], self.waits(Transfer__waitingOn=seconds((0, "")), Turret__onTarget=seconds((0, False))))

    def test_a_waiting_shot_is_not_shooting(self):
        records = {"Shooter/targetRpm": seconds((0, 2100.0), (4, 0.0)), "Shooter/atSpeed": seconds((0, True)),
                   "Transfer/blockerOpen": seconds((0, False), (1, True), (4, False)), "Transfer/motorPower": seconds((0, 0.0), (3, 1.0), (4, 0.0)),
                   "Transfer/waitingOn": seconds((1, "turret"), (3, ""))}
        spans = [(a["subsystem"], a["status"], a["startSec"], a["endSec"]) for a in status(records)["spans"]]
        self.assertEqual([("Shooter", "Ready", 0, 3), ("Feeder", "Waiting", 1, 3), ("Shooter", "Shooting", 3, 4), ("Feeder", "Firing", 3, 4)],
                         sorted(spans, key=lambda s: (s[2], s[0] != "Shooter")))


class HiveTest(unittest.TestCase):
    """RED's far CELL has tags 30-33 and its audience CELL 34-37; BLUE's are 38-41 (audience) and 42-45 (far)."""

    def tips(self, *frames, start=0):
        """`frames` are (seconds, {tag: its height}); returns {alliance: [(side, after, at)]} and the raised channels."""
        out = 60.0
        down = lambda height: (hive.LENS_HEIGHT_IN + out * math.sin(hive.PITCH_UP_RAD) - height) / math.cos(hive.PITCH_UP_RAD)
        channels, tips = hive.analyze({
            "events": seconds((start, "start")),
            "Limelight/tags/id": seconds(*((t, list(tags)) for t, tags in frames)),
            "Limelight/tags/yInches": seconds(*((t, [down(height) for height in tags.values()]) for t, tags in frames)),
            "Limelight/tags/zInches": seconds(*((t, [out] * len(tags)) for t, tags in frames))})
        return ({alliance: [(tip["side"], tip["afterSec"], tip["tSec"]) for tip in found] for alliance, found in tips.items()},
                {name: [(ts / 1e6, value) for ts, value in series] for name, (_, series) in channels.items()})

    @staticmethod
    def held(first, last, tags):
        return [(t, tags) for t in range(first, last + 1)]

    def test_a_tip_is_the_other_cell_reading_high(self):
        tips, channels = self.tips(*self.held(1, 5, {34: 48.5, 35: 49.0}), *self.held(7, 10, {30: 48.0}))
        self.assertEqual({"RED": [("FAR", 5, 7)]}, tips)
        self.assertEqual({"Hive/RED/raised": [(1, "AUDIENCE_RAISED"), (7, "FAR_RAISED")]}, channels)

    def test_a_lowered_cell_alone_tells_the_same(self):
        tips, _ = self.tips(*self.held(1, 5, {42: 48.0}), *self.held(6, 9, {42: 34.0}))
        self.assertEqual({"BLUE": [("AUDIENCE", 5, 6)]}, tips)

    def test_a_hive_seen_without_a_tip_is_no_tips_and_one_never_seen_is_absent(self):
        self.assertEqual({"RED": []}, self.tips(*self.held(1, 5, {30: 34.0, 34: 48.0}))[0])
        self.assertEqual(({}, {}), self.tips((1, {}), (2, {})))
        self.assertEqual(({}, {}), hive.analyze({}))

    def test_a_misread_frame_or_a_rocking_cell_is_not_a_tip(self):
        steady = {34: 48.0}
        self.assertEqual({"RED": []}, self.tips(*self.held(1, 9, steady), (10, {34: 36.0}), (11, {34: 36.0}), *self.held(12, 20, steady))[0])
        self.assertEqual({"RED": []}, self.tips(*self.held(1, 20, steady), *self.held(21, 24, {34: 43.0}), *self.held(25, 30, steady))[0])
        self.assertEqual({"RED": []}, self.tips(*self.held(1, 5, steady), *self.held(6, 9, {34: 48.0, 30: 48.0}))[0], "both can't be up")

    def test_a_tip_before_the_op_mode_starts_is_not_counted(self):
        tips, channels = self.tips(*self.held(1, 5, {34: 48.0}), *self.held(6, 12, {30: 48.0}), start=10)
        self.assertEqual({"RED": []}, tips)
        self.assertEqual("FAR_RAISED", channels["Hive/RED/raised"][-1][1])

    def test_heights_that_fit_neither_a_raised_nor_a_lowered_cell_give_nothing(self):
        self.assertEqual(({}, {}), self.tips(*self.held(1, 6, {34: 48.0}), *self.held(7, 10, {34: 58.0}), *self.held(11, 13, {34: 41.0})))


class RunSummaryTest(unittest.TestCase):
    def test_header_scan_finds_the_end_and_op_mode_start_without_decoding(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "Run.wpilog"
            path.write_bytes(fixture(truncated=True))
            self.assertEqual({"endSec": 2.000001, "startSec": 1.000002}, scan_run(path))
            path.write_bytes(b"not a log")
            self.assertEqual({"endSec": None, "startSec": None}, scan_run(path))

    def test_library_lists_run_length_and_flags_runs_that_never_started(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "Driven-20260916-120000-000-1.wpilog").write_bytes(fixture())
            (root / "Init-20260916-110000-000-1.wpilog").write_bytes(b"WPILOG\x00\x01\x00\x00\x00\x00")
            library = LogLibrary(root, root)
            library.catalog()
            for _ in range(200):
                if all(log["scanned"] for log in library.catalog()):
                    break
                threading.Event().wait(0.01)
            runs = {log["name"].split("-")[0]: log for log in library.catalog()}
            self.assertAlmostEqual(0.999999, runs["Driven"]["drivenSec"])
            self.assertTrue(runs["Driven"]["short"])
            self.assertIsNone(runs["Init"]["drivenSec"])
            self.assertTrue(runs["Init"]["short"])

    def test_viewer_keeps_log_time_and_shares_the_analyzers_start(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "Run-20260916-120000-000-1.wpilog").write_bytes(fixture())
            library = LogLibrary(root, root)
            run = library.overview(library.catalog()[0]["id"])
            self.assertEqual("log start", run["report"]["clock"])
            self.assertEqual(1.000002, run["startSec"])
            self.assertEqual(1.000002, run["report"]["events"][0]["tSec"])
