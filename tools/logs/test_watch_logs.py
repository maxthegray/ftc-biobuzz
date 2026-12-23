import os
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, os.path.dirname(__file__))
import watch_logs

PACK = {"double": lambda v: struct.pack("<d", v), "string": lambda v: v.encode(),
        "double[]": lambda v: struct.pack(f"<{len(v)}d", *v)}


def wpilog(channels):
    """channels: {name: (type, [(seconds, value), ...])}"""
    def record(entry, seconds, payload):
        return b"\x7f" + struct.pack("<IIQ", entry, len(payload), round(seconds * 1e6)) + payload

    text = lambda s: struct.pack("<I", len(s)) + s.encode()
    data = b"WPILOG" + struct.pack("<HI", 0x0100, 0)
    for entry, (name, (kind, _)) in enumerate(channels.items(), 1):
        data += record(0, 0, b"\x00" + struct.pack("<I", entry) + text(name) + text(kind) + text(""))
    for entry, (kind, samples) in enumerate(channels.values(), 1):
        for seconds, value in samples:
            data += record(entry, seconds, PACK[kind](value))
    return data


class EndedTest(unittest.TestCase):
    def test_a_run_is_reported_once_after_it_stops_growing(self):
        self.assertEqual([], watch_logs.ended({"a": 10}, before={}, done={}))
        self.assertEqual([], watch_logs.ended({"a": 20}, before={"a": 10}, done={}))
        self.assertEqual(["a"], watch_logs.ended({"a": 20}, before={"a": 20}, done={}))
        self.assertEqual([], watch_logs.ended({"a": 20}, before={"a": 20}, done={"a": 20}))

    def test_a_run_already_going_at_the_start_is_reported_when_it_ends(self):
        at_start = {"old": 5, "going": 10}
        self.assertEqual(["going"], watch_logs.ended({"old": 5, "going": 30}, {"old": 5, "going": 30}, at_start))


class HubLogsTest(unittest.TestCase):
    def listing(self, stdout):
        result = None if stdout is None else subprocess.CompletedProcess([], 0, stdout, "")
        with mock.patch.object(watch_logs, "adb", return_value=result):
            return watch_logs.hub_logs()

    def test_reads_sizes_from_ls(self):
        self.assertEqual({"RedTeleOp-1.wpilog": 1234, "RedAuto-2.wpilog": 0}, self.listing(
            "-rw-rw---- 1 root sdcard_rw 1234 2026-12-20 14:01 /sdcard/FIRST/logs/RedTeleOp-1.wpilog\r\n"
            "-rw-rw---- root sdcard_rw 0 2026-12-20 14:03 /sdcard/FIRST/logs/RedAuto-2.wpilog\r\nend\r\n"))

    def test_no_logs_is_not_the_same_as_no_hub(self):
        self.assertEqual({}, self.listing("end\n"))
        self.assertIsNone(self.listing(""))
        self.assertIsNone(self.listing(None))

    def test_an_unknown_listing_is_an_error_not_an_empty_hub(self):
        with self.assertRaises(ValueError):
            self.listing("something else\nend\n")


class PullTest(unittest.TestCase):
    def pull(self, returncode):
        def adb(_, source, target, timeout):
            Path(target).write_bytes(b"log")
            return subprocess.CompletedProcess([], returncode, "", "")

        with tempfile.TemporaryDirectory() as directory, \
                mock.patch.object(watch_logs, "DEST", Path(directory) / "robot-logs"), \
                mock.patch.object(watch_logs, "adb", adb):
            path = watch_logs.pull("a.wpilog")
            return path and path.name, sorted(p.name for p in watch_logs.DEST.iterdir())

    def test_a_finished_pull_has_its_real_name(self):
        self.assertEqual(("a.wpilog", ["a.wpilog"]), self.pull(0))

    def test_a_failed_pull_leaves_nothing_for_black_box_to_open(self):
        self.assertEqual((None, []), self.pull(1))


class SummaryTest(unittest.TestCase):
    def summary(self, data):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "RedTeleOp-20261220-140102-123-99.wpilog"
            path.write_bytes(data)
            return watch_logs.summary(path)

    def test_a_run_with_problems(self):
        text = self.summary(wpilog({
            "events": ("string", [(0, "init RedTeleOp"), (2, "start"), (114, "stop")]),
            "battery": ("double", [(0, 12.9), (12, 9.2), (13, 12.0), (114, 11.8)]),
            "pose": ("double[]", [(2, [0, 0, 0]), (43, [0, 0, 0]), (43.1, [5, 0, 0]), (60, [5, 0, 0]), (60.1, [9, 0, 0])]),
        }))
        self.assertEqual("RedTeleOp · 1:52", text.splitlines()[0])
        self.assertIn("battery 12.9 V at init, 9.2 V lowest, 11.8 V at the end", text)
        self.assertIn("! Battery sag at 10.0 s: min 9.20 V", text)
        self.assertIn("! Pose jump x2, first at 41.1 s: 5.0 in", text)
        self.assertNotIn("No stop", text)

    def test_a_run_that_never_started(self):
        text = self.summary(wpilog({"events": ("string", [(0, "init RedTeleOp"), (3, "stop")]),
                                    "battery": ("double", [(0, 12.9), (3, 12.8)])}))
        self.assertEqual("RedTeleOp · never started", text)

    def test_a_run_cut_off_by_lost_power(self):
        text = self.summary(wpilog({"events": ("string", [(0, "init RedTeleOp"), (1, "start")]),
                                    "battery": ("double", [(1, 12.9), (31, 12.8)])}))
        self.assertIn("✗ No stop recorded: lost power, or the app closed", text)

    def test_an_empty_log(self):
        self.assertEqual("RedTeleOp · the log is empty or damaged", self.summary(b""))
        self.assertEqual("RedTeleOp · the log is empty or damaged", self.summary(wpilog({})))


if __name__ == "__main__":
    unittest.main()
