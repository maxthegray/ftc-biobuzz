import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from shots import bursts

FIRED = "SHOT FIRED burst={} distance={} rpm=3100 hood=0.150 feedTps=2000 openMs=4000 feedMs=1000 onTarget={}"


class ShotsTest(unittest.TestCase):
    def test_each_burst_gets_its_settings_marks_and_flywheel_dip(self):
        records = {
            "events": [(0, "start"), (1_000_000, FIRED.format(1, "62.0", "true")),
                       (6_000_000, "SHOT MADE burst=1 ball=1"), (6_100_000, "SHOT MISSED burst=1 ball=2"),
                       (6_200_000, "SHOT NOTE burst=1"), (6_300_000, "SHOT NOTE burst=7"),
                       (9_000_000, FIRED.format(2, "NaN", "false"))],
            "Transfer/targetTps": [(1_000_000, 0.0), (2_000_000, 2000.0), (2_500_000, 2000.0),
                                   (3_000_000, 0.0), (9_500_000, 0.0)],
            "Shooter/rpm": [(1_000_000, 5.0), (2_000_000, 3085.0), (2_500_000, 2790.0),
                            (3_000_000, 1200.0), (9_500_000, 0.0)],
        }
        first, second = bursts(records)
        self.assertEqual((62.0, 3100.0, 0.15, "OX", True),
                         (first["distanceIn"], first["rpm"], first["hood"], first["balls"], first["onTarget"]))
        self.assertEqual((1, 0), (first["notes"], second["notes"]))
        # The flywheel coasting down after the feeder stops isn't the dip.
        self.assertEqual((2.0, 3085.0, 2790.0), (first["feedSec"], first["feedRpm"], first["lowestRpm"]))
        self.assertEqual((None, "", False, None, None),
                         (second["distanceIn"], second["balls"], second["onTarget"], second["feedRpm"], second["lowestRpm"]))

    def test_other_logs_have_no_bursts(self):
        self.assertEqual([], bursts({"events": [(0, "start")]}))


if __name__ == "__main__":
    unittest.main()
