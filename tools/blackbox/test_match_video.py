import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import match_video as mv


def match(level, number, start, alliance="Red", series=0):
    return {"name": mv.match_name(level, number, series), "start": start, "alliance": alliance}


def run(name, start):
    return {"name": name, "start": start}


QUAL_2, QUAL_9, QUAL_27 = (match("Quals", 2, 20_000, "Blue"), match("Quals", 9, 23_000), match("Quals", 27, 31_000, "Blue"))
AUTO_2, TELE_2 = run("BlueAuto-20261220-112620-1-1.wpilog", 2_000.4), run("BlueTeleOp-20261220-113002-1-1.wpilog", 2_038)
AUTO_9, TELE_9, RESTART_9 = (run("RedAuto-20261220-120903-1-1.wpilog", 5_000), run("RedTeleOp-20261220-121431-1-1.wpilog", 5_037),
                             run("RedTeleOp-20261220-121624-1-1.wpilog", 5_150))
PIT = run("RedTeleOp-20261220-114446-1-1.wpilog", 3_100)
RUNS = [AUTO_2, TELE_2, PIT, AUTO_9, TELE_9, RESTART_9]


class NamingTest(unittest.TestCase):
    def test_matches_are_named_as_announced(self):
        self.assertEqual([mv.match_name("Quals", 9, 0), mv.match_name("DoubleElim", 23001, 3), mv.match_name("Finals", 2, 1)],
                         ["Qual 9", "Playoff 3", "Finals 1"])

    def test_runs_go_to_the_match_they_started_in_however_far_off_the_hub_clock_is(self):
        self.assertEqual(mv.pair([QUAL_2, QUAL_9, QUAL_27], RUNS),
                         {"Qual 2": [AUTO_2["name"], TELE_2["name"]],
                          "Qual 9": [AUTO_9["name"], TELE_9["name"], RESTART_9["name"]], "Qual 27": []})

    def test_a_clock_only_one_auto_agrees_on_is_not_guessed(self):
        with self.assertRaisesRegex(ValueError, "--offset"):
            mv.pair([QUAL_9, QUAL_27], [AUTO_9, TELE_9])
        self.assertEqual(mv.pair([QUAL_9, QUAL_27], [AUTO_9, TELE_9], offset=18_000)["Qual 9"], [AUTO_9["name"], TELE_9["name"]])

    def test_naming_adds_the_day_and_the_matches(self):
        labels, notes = mv.name_matches({"competitions": [], "types": {TELE_2["name"]: "practice"}, "matches": []},
                                        [QUAL_2, QUAL_27], {"Qual 2": [AUTO_2["name"], TELE_2["name"]], "Qual 27": []})
        self.assertEqual(labels, {"competitions": ["2026-12-20"], "types": {}, "matches": [
            {"day": "2026-12-20", "name": "Qual 2", "alliance": "Blue", "note": "", "runs": [AUTO_2["name"], TELE_2["name"]]}]})
        self.assertEqual(notes, [])

    def test_a_suggested_name_is_replaced_and_one_typed_by_hand_is_kept(self):
        def labelled(name):
            return {"competitions": ["2026-12-20"], "types": {}, "matches": [
                {"day": "2026-12-20", "name": name, "alliance": "Blue", "note": "arm stuck", "runs": [AUTO_2["name"]]}]}
        found = {"Qual 2": [AUTO_2["name"], TELE_2["name"]]}
        labels, notes = mv.name_matches(labelled("Match 1"), [QUAL_2], found)
        self.assertEqual([(m["name"], m["note"], m["runs"]) for m in labels["matches"]],
                         [("Qual 2", "arm stuck", [AUTO_2["name"], TELE_2["name"]])])
        self.assertEqual(notes, [])
        labels, notes = mv.name_matches(labelled("our first one"), [QUAL_2], found)
        self.assertEqual(labels, labelled("our first one"))
        self.assertIn("our first one", notes[0])


def records(rpm, feed=(9.9, 11.0)):
    def us(seconds):
        return round((seconds + 5) * 1e6)
    return {"events": [(us(0), "start"), (us(9.8), "BURST 3 distance=35.8"), (us(20), "BURST 4 distance=30")],
            "Transfer/motorPower": [(us(0), 0.0), (us(feed[0]), 1.0), (us(feed[1]), 0.0)],
            "Transfer/blockerOpen": [(us(0), False), (us(feed[0] - .1), True)],
            "Shooter/rpm": [(us(t), value) for t, value in rpm]}


# A ball's dip at 10.10 s and one stray reading at 10.50 s.
RPM = [(9.5 + i * .02, 2100 if i in (30, 31, 32, 50) else 2143) for i in range(90)]


class BurstTest(unittest.TestCase):
    def test_a_burst_has_its_feed_and_the_launches_the_flywheel_shows(self):
        first, second = mv.bursts(records(RPM))
        self.assertEqual((first["burst"], first["at"], first["feeds"]), (3, 9.8, [(9.9, 11.0)]))
        self.assertEqual(first["launches"], [9.99])
        self.assertEqual((second["burst"], second["feeds"], second["launches"]), (4, [], []))

    def test_marks_that_cannot_be_are_refused(self):
        bursts = mv.bursts(records(RPM))
        def ball(left):
            return {"result": "made", "leftSec": left}
        self.assertEqual(mv.check_marks([{"burst": 3, "balls": [ball(9.99)]}], bursts), [])
        for rows, why in (([{"burst": 7, "balls": []}], "no burst 7"), ([{"burst": 3, "balls": [ball(11.4)]}], "11.4"),
                          ([{"burst": 3, "balls": [ball(10.4), ball(10.0)]}], "order")):
            with self.assertRaisesRegex(ValueError, why):
                mv.check_marks(rows, bursts)

    def test_a_burst_that_fed_and_was_left_out_is_pointed_out(self):
        self.assertIn("burst 3", mv.check_marks([], mv.bursts(records(RPM)))[0])

    def test_marking_one_log_leaves_the_others_as_they_were(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "shots.json"
            mv.save_marks(path, "a.wpilog", [{"burst": 1, "balls": []}])
            mv.save_marks(path, "b.wpilog", [{"burst": 2, "balls": [{"result": "missed", "note": "short"}]}])
            mv.save_marks(path, "a.wpilog", [{"burst": 1, "balls": [{"result": "made"}]}])
            self.assertEqual(json.loads(path.read_text()), {
                "a.wpilog": [{"burst": 1, "balls": [{"result": "made"}]}],
                "b.wpilog": [{"burst": 2, "balls": [{"result": "missed", "note": "short"}]}]})
            path.write_text("{oops")
            with self.assertRaises(ValueError):
                mv.save_marks(path, "a.wpilog", [])
            self.assertEqual(path.read_text(), "{oops")


if __name__ == "__main__":
    unittest.main()
