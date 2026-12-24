import contextlib
import io
import json
import os
import struct
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(__file__))
import analyze_wpilog


class AnalyzeWpiLogTest(unittest.TestCase):
    def test_default_path_uses_run_timestamp_instead_of_pull_order(self):
        with tempfile.TemporaryDirectory() as directory:
            older = os.path.join(
                directory,
                "FrameworkSmokeTestTeleOp-20260803-141807-927-1.wpilog",
            )
            newer = os.path.join(
                directory,
                "FrameworkSmokeTestTeleOp-20260803-142223-270-2.wpilog",
            )
            open(older, "wb").close()
            open(newer, "wb").close()
            os.utime(older, (200, 200))
            os.utime(newer, (100, 100))

            with mock.patch.object(analyze_wpilog.glob, "glob", return_value=[older, newer]):
                resolved = analyze_wpilog.resolve_paths([])

        self.assertEqual([newer], resolved)

    def test_default_path_falls_back_to_mtime_for_unrecognized_names(self):
        with tempfile.TemporaryDirectory() as directory:
            older = os.path.join(directory, "older.wpilog")
            newer = os.path.join(directory, "newer.wpilog")
            open(older, "wb").close()
            open(newer, "wb").close()
            os.utime(older, (100, 100))
            os.utime(newer, (200, 200))

            with mock.patch.object(analyze_wpilog.glob, "glob", return_value=[older, newer]):
                resolved = analyze_wpilog.resolve_paths([])

        self.assertEqual([newer], resolved)

    def test_default_path_ignores_a_stamp_from_the_future(self):
        with tempfile.TemporaryDirectory() as directory:
            wrong_clock = os.path.join(directory, "RedTeleOp-29990616-152425-609-1.wpilog")
            newer = os.path.join(directory, "BlueTeleOp-20261219-154254-030-2.wpilog")
            open(wrong_clock, "wb").close()
            open(newer, "wb").close()
            os.utime(wrong_clock, (100, 100))

            with mock.patch.object(analyze_wpilog.glob, "glob", return_value=[wrong_clock, newer]):
                resolved = analyze_wpilog.resolve_paths([])

        self.assertEqual([newer], resolved)

    def test_truncated_final_record_is_reported_without_crashing(self):
        data = b"WPILOG" + struct.pack("<H", 0x0100) + struct.pack("<I", 0)
        name = b"battery"
        type_name = b"double"
        start = (
            b"\x00"
            + struct.pack("<I", 1)
            + struct.pack("<I", len(name))
            + name
            + struct.pack("<I", len(type_name))
            + type_name
            + struct.pack("<I", 0)
        )
        data += bytes((0, 0, len(start), 0)) + start
        payload = struct.pack("<d", 12.5)
        data += bytes((0, 1, len(payload), 1)) + payload
        data += b"\x00\x01"
        with tempfile.NamedTemporaryFile(delete=False) as log:
            log.write(data)
            path = log.name
        try:
            records, channel_types, truncated = analyze_wpilog.parse_wpilog(path)
        finally:
            os.unlink(path)

        self.assertEqual([(1, 12.5)], records["battery"])
        self.assertEqual("double", channel_types["battery"])
        self.assertTrue(truncated)

    def test_fault_summary_includes_localizer_and_telemetry_faults(self):
        records = {
            "events": [
                (1, "LOCALIZER FAULT: frozen pose"),
                (2, "TELEMETRY FAULT: dashboard"),
                (3, "ordinary marker"),
            ],
        }

        report = analyze_wpilog.build_report(records, {"events": "string"}, "test.wpilog")

        self.assertEqual(
            ["LOCALIZER FAULT: frozen pose", "TELEMETRY FAULT: dashboard"],
            [fault["text"] for fault in report["faults"]],
        )

    def test_pose_corrections_are_the_tag_fix_writes(self):
        fixed = {"events": [(1, "start")], "TagFix/writes": [(1, 0), (2, 1), (3, 2)]}
        never = {"events": [(1, "start")]}
        counts = [analyze_wpilog.to_json_dict(analyze_wpilog.build_report(records, {}, "test.wpilog"))["poseCorrections"]
                  for records in (fixed, never)]

        self.assertEqual([2, 0], counts)

    def test_loop_maxima_prefer_recorder_window_peaks(self):
        records = {
            "loop/totalNanos": [(1, 10), (2, 20)],
            "loop/windowMaxTotalNanos": [(1, 100), (2, 200)],
            "loop/controlNanos": [(1, 3), (2, 4)],
            "loop/windowMax/controlNanos": [(1, 30), (2, 40)],
        }

        report = analyze_wpilog.build_report(records, {}, "test.wpilog")

        self.assertEqual(200, report["loop"]["maxNs"])
        self.assertEqual(40, report["loop"]["phases"][0]["maxNs"])
        self.assertEqual(3.5, report["loop"]["phases"][0]["meanNs"])

        del records["loop/controlNanos"]  # newer logs have only the peaks
        phase = analyze_wpilog.build_report(records, {}, "test.wpilog")["loop"]["phases"][0]
        self.assertEqual(("control", 40, 35), (phase["label"], phase["maxNs"], phase["meanNs"]))

    def test_subsystem_timing_is_reported_costliest_first(self):
        records = {
            "loop/totalNanos": [(1, 10_000_000)],
            "Drive/loop/periodicNanos": [(1, 1_000_000), (2, 3_000_000)],
            "Drive/loop/writeHardwareNanos": [(1, 4_000_000), (2, 4_000_000)],
            "Shooter/loop/writeHardwareNanos": [(1, 9_000_000)],
            "loop/hubPowerNanos": [(1, 0), (2, 2_000_000)],
        }

        subsystems = analyze_wpilog.build_report(records, {}, "test.wpilog")["loop"]["subsystems"]

        self.assertEqual(["Shooter", "Drive", "(hub power)"], list(subsystems))
        self.assertEqual({"meanMs": 2.0, "maxMs": 3.0}, subsystems["Drive"]["periodic"])
        self.assertEqual({"meanMs": 1.0, "maxMs": 2.0}, subsystems["(hub power)"]["periodic"])

    def test_each_hubs_bulk_read_and_the_pinpoint_read_get_their_own_rows(self):
        records = {
            "loop/totalNanos": [(1, 10_000_000)],
            "Drive/loop/writeHardwareNanos": [(1, 6_000_000)],
            "Drive/loop/pinpointNanos": [(1, 4_000_000), (2, 5_000_000)],
            "loop/bulkRead/controlNanos": [(1, 2_000_000)],
            "loop/bulkRead/expansion2Nanos": [(1, 3_000_000)],
        }

        subsystems = analyze_wpilog.build_report(records, {}, "test.wpilog")["loop"]["subsystems"]

        self.assertEqual(["Drive", "(pinpoint, in Drive)", "(bulk read expansion2)", "(bulk read control)"],
                         list(subsystems))
        self.assertEqual({"writeHardware": {"meanMs": 4.5, "maxMs": 5.0}}, subsystems["(pinpoint, in Drive)"])
        self.assertEqual({"periodic": {"meanMs": 3.0, "maxMs": 3.0}}, subsystems["(bulk read expansion2)"])

    def test_logs_without_command_history_say_so_instead_of_reporting_no_commands(self):
        records = {
            "events": [(1, "COMMAND FAULT: IllegalStateException: boom (commands cleared, subsystems halted)")],
            "driveMode": [(1, "TELEOP"), (2, "ROBOT_CENTRIC_FALLBACK")],
        }

        report = analyze_wpilog.build_report(records, {}, "test.wpilog")
        bundle = analyze_wpilog.to_json_dict(report)

        self.assertFalse(bundle["commandHistoryRecorded"])
        self.assertNotIn("commands", bundle)
        self.assertEqual(1, len(bundle["faults"]))
        self.assertIn("ROBOT_CENTRIC_FALLBACK", bundle["driveModeTimeSec"])

    def test_pre_ivy_logs_keep_their_command_set_transitions(self):
        records = {"commands/running": [(1, "teleop drive"), (2, "follow\nmarker")]}

        bundle = analyze_wpilog.to_json_dict(analyze_wpilog.build_report(records, {}, "old.wpilog"))

        self.assertTrue(bundle["commandHistoryRecorded"])
        self.assertEqual("all scheduled", bundle["commandHistoryCoverage"])
        self.assertEqual(["follow", "marker"], bundle["commands"][1]["running"])
        self.assertNotIn("commandExecutions", bundle)

    def test_migration_logs_report_no_coverage(self):
        records = {"events": [(1, "init TeleOp")]}

        bundle = analyze_wpilog.to_json_dict(analyze_wpilog.build_report(records, {"events": "string"}, "mid.wpilog"))

        self.assertEqual("none", bundle["commandHistoryCoverage"])
        self.assertFalse(bundle["commandHistoryRecorded"])
        self.assertNotIn("commandHistoryIntact", bundle)

    def test_instrumented_logs_rebuild_executions_and_never_claim_all_commands(self):
        records = {
            "commands/events": [
                (1_000_000, "START #1 Driver sticks"),
                (2_000_000, "INTERRUPT #1 Driver sticks"),
                (2_000_001, "START #2 Route"),
                (2_000_002, "START #3 Follow line"),
                (2_500_000, "SUSPEND #2 Route"),
                (2_600_000, "RESUME #2 Route"),
                (3_000_000, "FAIL #3 Follow line in execute: IllegalStateException: boom: detail"),
                (3_000_001, "FAIL #2 Route in execute: IllegalStateException: boom: detail (from #3)"),
                (3_000_002, "FAIL #- Later step in end: IllegalStateException: late"),
                (4_000_000, "START #4 Same name"),
                (4_000_001, "START #5 Same name"),
                (5_000_000, "ABORT #4 Same name: op-mode stop"),
            ],
            "commands/active": [(0, ""), (1_000_000, "#1 Driver sticks"), (4_000_001, "#4 Same name\n#5 Same name")],
            "commands/lost": [(0, 0)],
        }
        types = {"commands/events": "string", "commands/active": "string", "commands/lost": "int64"}

        bundle = analyze_wpilog.to_json_dict(analyze_wpilog.build_report(records, types, "new.wpilog"))

        self.assertEqual("instrumented", bundle["commandHistoryCoverage"])
        self.assertTrue(bundle["commandHistoryIntact"])
        runs = {run["id"]: run for run in bundle["commandExecutions"]}
        self.assertEqual(("INTERRUPT", 1.0, 2.0), (runs[1]["outcome"], runs[1]["startSec"], runs[1]["endSec"]))
        self.assertEqual("in execute: IllegalStateException: boom: detail (from #3)", runs[2]["detail"])
        self.assertEqual(1, runs[2]["suspensions"])
        self.assertEqual("op-mode stop", runs[4]["detail"])
        self.assertEqual(("OPEN", None), (runs[5]["outcome"], runs[5]["endSec"]))
        self.assertEqual("Same name", runs[5]["name"])
        self.assertEqual(3, len(bundle["commandFailures"]))
        self.assertEqual(["#4 Same name", "#5 Same name"], bundle["commandActive"][-1]["active"])

    def test_lost_records_mark_instrumented_history_incomplete(self):
        records = {
            "commands/events": [(1, "START #1 A"), (5, "HISTORY INCOMPLETE: 12 command records lost")],
            "commands/lost": [(0, 0), (5, 12)],
        }

        bundle = analyze_wpilog.to_json_dict(analyze_wpilog.build_report(records, {}, "lossy.wpilog"))

        self.assertFalse(bundle["commandHistoryIntact"])
        self.assertEqual(12, bundle["commandHistoryLostRecords"])
        self.assertEqual(1, len(bundle["commandExecutions"]))

    def test_instrumented_log_without_any_traced_command_still_reports_coverage(self):
        records = {"events": [(1, "init TeleOp")], "commands/active": [(0, "")], "commands/lost": [(0, 0)]}
        types = {"events": "string", "commands/events": "string", "commands/active": "string", "commands/lost": "int64"}

        bundle = analyze_wpilog.to_json_dict(analyze_wpilog.build_report(records, types, "idle.wpilog"))

        self.assertEqual("instrumented", bundle["commandHistoryCoverage"])
        self.assertEqual([], bundle["commandExecutions"])

    def test_times_count_from_op_mode_start_like_blackbox(self):
        records = {"events": [(500_000, "init TeleOp"), (2_000_000, "start"), (5_500_000, "LOCALIZER FAULT: x")],
                   "battery": [(1_000_000, 12.5), (6_000_000, 12.0)],
                   "commands/events": [(3_000_000, "START #1 Drive"), (4_000_000, "FINISH #1 Drive")]}
        types = {"events": "string", "battery": "double", "commands/events": "string"}
        report = analyze_wpilog.build_report(records, types, "run.wpilog")

        bundle = analyze_wpilog.to_json_dict(report)
        self.assertEqual(("op-mode start", 2.0), (bundle["clock"], bundle["opModeStartLogSec"]))
        self.assertEqual([-1.5, 0.0, 3.5], [event["tSec"] for event in bundle["events"]])
        self.assertEqual([3.5], [fault["tSec"] for fault in bundle["faults"]])
        self.assertEqual((1.0, 2.0), (bundle["commandExecutions"][0]["startSec"], bundle["commandExecutions"][0]["endSec"]))
        battery = next(ch for ch in bundle["channels"] if ch["name"] == "battery")
        self.assertEqual((-1.0, 4.0), (battery["tFirstSec"], battery["tLastSec"]))
        self.assertEqual([[-1.0, 12.5], [4.0, 12.0]],
                         analyze_wpilog.dump_channels(records, ["battery"], analyze_wpilog.clock_zero(report))["battery"])
        self.assertEqual("log start", analyze_wpilog.to_json_dict(report, from_start=False)["clock"])
        self.assertEqual(5.5, analyze_wpilog.to_json_dict(report, from_start=False)["events"][2]["tSec"])

    def test_log_that_never_started_counts_from_log_start(self):
        report = analyze_wpilog.build_report({"events": [(500_000, "init TeleOp")]}, {"events": "string"}, "init.wpilog")
        bundle = analyze_wpilog.to_json_dict(report)
        self.assertEqual(("log start", None, 0.5), (bundle["clock"], bundle["opModeStartLogSec"], bundle["events"][0]["tSec"]))


class QueryTest(unittest.TestCase):
    TYPES = {"events": "string", "battery": "double", "ready": "boolean", "mode": "string",
             "pose": "double[]", "error": "double"}

    def records(self):
        s = 1_000_000
        return {
            "events": [(2 * s, "start")],
            "battery": [(2 * s, 12.0), (3 * s, 10.0), (3 * s + 500_000, 10.5), (4 * s, 12.0), (5 * s, 9.0),
                        (5 * s + 500_000, 12.0)],
            "ready": [(2 * s, True), (3 * s, True), (3 * s + 500_000, False), (4 * s + 500_000, False), (5 * s, True)],
            "mode": [(2 * s, "TELEOP"), (8 * s, "IDLE")],
            "pose": [(2 * s, [1.0, 2.0]), (3 * s, [3.0]), (4 * s, [5.0, 6.0])],
            "error": [(2 * s, 1.0), (3 * s, float("nan")), (4 * s, 3.0)],
        }

    def query(self, **kwargs):
        return analyze_wpilog.query(self.records(), self.TYPES, zero=2.0, **kwargs)

    def periods(self, *conditions, **kwargs):
        return self.query(where=list(conditions), **kwargs)["where"]["periods"]

    def test_where_reports_periods_count_and_total_on_the_op_mode_clock(self):
        self.assertEqual({"conditions": ["battery<11"], "count": 2, "totalSec": 1.5,
                          "periods": [[1.0, 2.0], [3.0, 3.5]]},
                         self.query(where=["battery<11"])["where"])

    def test_where_needs_every_condition_at_once(self):
        self.assertEqual([[1.5, 2.0]], self.periods("battery<11", "ready=false"))

    def test_where_compares_booleans_strings_and_array_elements(self):
        self.assertEqual([[0.0, 6.0]], self.periods("mode=TELEOP"))
        self.assertEqual([[0.0, 1.5], [3.0, 4.0]], self.periods("ready = true", "battery>=9"))
        self.assertEqual([[2.0, 3.0]], self.periods("pose[1]>=6"))

    def test_a_number_that_stops_being_logged_is_not_held_forever(self):
        self.assertEqual([[2.0, 3.0]], self.periods("error>2"))

    def test_current_channels_are_sampled_slowly_and_hold_longer(self):
        records = {"a/currentAmps": [(0, 5.0), (2_200_000, 5.0), (9_000_000, 0.0)]}
        answer = analyze_wpilog.query(records, {"a/currentAmps": "double"}, where=["a/currentAmps>1"])
        self.assertEqual([[0.0, 4.7]], answer["where"]["periods"])

    def test_nan_never_matches(self):
        self.assertEqual([[0.0, 1.0], [2.0, 3.0]], self.periods("error!=2"))

    def test_window_clips_periods(self):
        self.assertEqual([[1.5, 2.0], [3.0, 3.2]], self.periods("battery<11", t_from=1.5, t_to=3.2))

    def test_window_limits_series_and_keeps_the_string_already_in_force(self):
        series = self.query(channels=["battery", "mode", "pose[0]"], t_from=1.0, t_to=2.0)["series"]
        self.assertEqual([[1.0, 10.0], [1.5, 10.5], [2.0, 12.0]], series["battery"])
        self.assertEqual([[0.0, "TELEOP"]], series["mode"])
        self.assertEqual([[1.0, 3.0], [2.0, 5.0]], series["pose[0]"])
        self.assertEqual([[0.0, 12.0]], self.query(channels=["battery"], t_to=0.0)["series"]["battery"])

    def test_stats_ignore_nan_and_count_it(self):
        stats = self.query(channels=["error", "pose[1]"], stats=True)["stats"]
        self.assertEqual({"count": 3, "nan": 1, "min": 1.0, "mean": 2.0, "median": 2.0, "max": 3.0}, stats["error"])
        self.assertEqual({"count": 2, "nan": 0, "min": 2.0, "mean": 4.0, "median": 4.0, "max": 6.0}, stats["pose[1]"])
        empty = self.query(channels=["error"], stats=True, t_from=1.0, t_to=1.0)["stats"]["error"]
        self.assertEqual({"count": 1, "nan": 1, "min": None, "mean": None, "median": None, "max": None}, empty)

    def test_double_equals_means_equals(self):
        self.assertEqual([[0.0, 6.0]], self.periods("mode==TELEOP"))

    def test_a_channel_with_no_samples_is_not_called_missing(self):
        types = {**self.TYPES, "follow/x": "double"}
        with self.assertRaisesRegex(ValueError, "no readable samples"):
            analyze_wpilog.query(self.records(), types, where=["follow/x>1"], zero=2.0)

    def test_a_window_outside_the_run_is_an_error_naming_the_run(self):
        for window in ({"t_from": 100.0}, {"t_to": -100.0}, {"t_from": 3.0, "t_to": 2.0}):
            with self.subTest(**window), self.assertRaisesRegex(ValueError, "0.0 to 6.0"):
                self.query(channels=["battery"], **window)

    def test_mistakes_are_errors_instead_of_empty_answers(self):
        for kwargs in ({"channels": ["batery"]}, {"where": ["batery<11"]}, {"where": ["battery"]},
                       {"where": ["battery<low"]}, {"where": ["ready<1"]}, {"where": ["pose>1"]},
                       {"channels": ["mode"], "stats": True}, {"channels": ["pose"], "stats": True},
                       {"channels": ["battery[0]"]}):
            with self.subTest(**kwargs), self.assertRaises(ValueError):
                self.query(**kwargs)


class QueryCommandLineTest(unittest.TestCase):
    def run_main(self, *args):
        records = ({"battery": [(1_000_000, 10.0), (1_500_000, 12.0)]}, {"battery": "double"}, False)
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(analyze_wpilog, "parse_wpilog", return_value=records), \
                mock.patch.object(sys, "argv", ["analyze_wpilog.py", "run.wpilog", *args]), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            try:
                code = analyze_wpilog.main()
            except SystemExit as exit_:
                code = exit_.code
        return code, out.getvalue(), err.getvalue()

    def test_a_query_prints_only_its_answer_on_one_line(self):
        code, out, _ = self.run_main("--where", "battery<11")
        self.assertEqual((0, 1), (code, len(out.splitlines())))
        self.assertEqual(["file", "clock", "truncated", "where"], list(json.loads(out)))

    def test_from_zero_is_a_window(self):
        _, out, _ = self.run_main("--channel", "battery", "--from", "0")
        self.assertEqual(["file", "clock", "truncated", "series"], list(json.loads(out)))

    def test_bad_queries_exit_nonzero_with_the_reason(self):
        for args, reason in ((["--where", "nope<1"], "nope"), (["--stats"], "--channel"),
                             (["--from", "1"], "--channel")):
            with self.subTest(args=args):
                code, out, err = self.run_main(*args)
                self.assertNotEqual(0, code)
                self.assertEqual("", out)
                self.assertIn(reason, err)


if __name__ == "__main__":
    unittest.main()
