#!/usr/bin/env python3
"""Unit checks for tools/retest_stage3.py. No hand and no camera needed.

Run from the repo root:
  python tools/test_retest_stage3.py
"""

import sys
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))

import retest_stage3 as retest  # noqa: E402

RANGE_TEXT = """Stage 3 range check | port: DRY RUN
Each finger will close, hold, then open slowly.
  thumb close  20% target: 20 11 18 18 0 0 0 0 0 0 0 0 0 0 0 0
  thumb open  100% target: 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0
Hand set to open pose.

Finger range check summary (command values in degrees):
  finger   open                 closed
  thumb    0 0 0 0              100 55 90 90
  index    0 0 0                90 90 90
  middle   0 0 0                90 90 90
  ring     0 0 0                90 90 90
  pinky    0 0 0                90 90 90
Write down the command value where each finger stops moving.
Use those numbers to set --finger-gains and --finger-open-trim.
"""

FILTERED_TEXT = """Stage 3 | port: COM3 | camera: 0
stage=3 hand=Left target=[10 6 8 9 24 20 14 22 18 12 20 16 11 18 15 10]
stage=3 hand=Left target=[12 7 9 10 30 24 18 28 22 15 25 20 14 22 18 12]
Stopped. Hand set to open pose.
jitter_stats tracked=780 total=802
Jitter score per finger (degrees, lower is better):
jitter finger=thumb score=0.42
jitter finger=index score=0.28
jitter finger=middle score=0.31
jitter finger=ring score=0.35
jitter finger=pinky score=1.40
"""

UNFILTERED_TEXT = """Stage 3 | port: COM3 | camera: 0
stage=3 hand=Left target=[13 9 12 13 35 28 20 32 25 18 30 23 16 26 21 14]
stage=3 hand=Left target=[8 5 7 8 22 19 13 20 17 11 19 15 10 17 14 9]
Stopped. Hand set to open pose.
jitter_stats tracked=776 total=800
Jitter score per finger (degrees, lower is better):
jitter finger=thumb score=2.10
jitter finger=index score=3.40
jitter finger=middle score=2.80
jitter finger=ring score=2.95
jitter finger=pinky score=3.20
"""

NO_HAND_TEXT = """Stage 3 | port: DRY RUN | camera: 0
stage=3 hand=None target=[0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0]
Stopped.
jitter_stats tracked=0 total=20
jitter finger=thumb score=0.00
"""


def make_runs(range_text=RANGE_TEXT, filtered=FILTERED_TEXT, unfiltered=UNFILTERED_TEXT):
    return {
        "range_check": {
            "title": "Run 1",
            "command": "python teleop.py --range-check",
            "exit_code": 0,
            "seconds": 1.0,
            "output": range_text,
        },
        "filtered": {
            "title": "Run 2",
            "command": "python teleop.py --filter one-euro",
            "exit_code": 0,
            "seconds": 1.0,
            "output": filtered,
        },
        "unfiltered": {
            "title": "Run 3",
            "command": "python teleop.py --filter off",
            "exit_code": 0,
            "seconds": 1.0,
            "output": unfiltered,
        },
    }


class ParseRangeTests(unittest.TestCase):
    def test_parses_all_fingers(self):
        parsed = retest.parse_range_summary(RANGE_TEXT)
        self.assertEqual(
            set(parsed), {"thumb", "index", "middle", "ring", "pinky"}
        )
        self.assertEqual(parsed["thumb"]["open"], [0, 0, 0, 0])
        self.assertEqual(parsed["thumb"]["closed"], [100, 55, 90, 90])
        self.assertEqual(parsed["index"]["closed"], [90, 90, 90])
        self.assertEqual(parsed["pinky"]["open"], [0, 0, 0])

    def test_ignores_other_lines(self):
        parsed = retest.parse_range_summary("stage=3 hand=None target=[1 2]\n")
        self.assertEqual(parsed, {})

    def test_handles_decimal_values(self):
        text = "  index    0.0 0 0    90.0 89.5 90\n"
        parsed = retest.parse_range_summary(text)
        self.assertEqual(parsed["index"]["closed"], [90.0, 89.5, 90.0])


class ParseStatsTests(unittest.TestCase):
    def test_parses_jitter_lines(self):
        stats = retest.parse_jitter_stats(FILTERED_TEXT)
        self.assertEqual(stats["tracked"], 780)
        self.assertEqual(stats["total"], 802)
        self.assertAlmostEqual(stats["scores"]["pinky"], 1.40)
        self.assertEqual(len(stats["scores"]), 5)

    def test_parses_target_lines(self):
        samples = retest.parse_target_samples(FILTERED_TEXT)
        self.assertEqual(len(samples), 2)
        self.assertEqual(samples[0][0], "Left")
        self.assertEqual(len(samples[0][1]), 16)

    def test_peak_per_finger(self):
        samples = retest.parse_target_samples(FILTERED_TEXT)
        peaks = retest.peak_targets_per_finger(samples)
        self.assertEqual(peaks["thumb"], 12)
        self.assertEqual(peaks["index"], 30)
        self.assertEqual(peaks["pinky"], 22)


class AnswerTests(unittest.TestCase):
    def test_reports_jitter_finger_and_difference(self):
        answers = "\n".join(retest.build_answers(make_runs()))
        self.assertIn("hit limit: yes", answers)
        self.assertIn("Fingers that still jitter: pinky.", answers)
        self.assertIn("Mean jitter score: filter on", answers)
        self.assertIn("The filter lowers jitter by", answers)
        self.assertIn("Peak target per finger", answers)

    def test_reports_no_jitter_fingers(self):
        filtered = FILTERED_TEXT.replace("score=1.40", "score=0.40")
        answers = "\n".join(
            retest.build_answers(make_runs(filtered=filtered))
        )
        self.assertIn("Fingers that still jitter: none.", answers)

    def test_reports_limit_miss(self):
        range_text = RANGE_TEXT.replace(
            "index    0 0 0                90 90 90",
            "index    0 0 0                80 90 90",
        )
        answers = "\n".join(retest.build_answers(make_runs(range_text=range_text)))
        self.assertIn(
            "index: closed command 80, 90, 90 | upper limit 90, 90, 90"
            " | hit limit: no",
            answers,
        )

    def test_reports_missing_hand(self):
        runs = make_runs(filtered=NO_HAND_TEXT, unfiltered=NO_HAND_TEXT)
        answers = "\n".join(retest.build_answers(runs))
        self.assertIn(
            "No hand was tracked in the filtered run. Cannot answer.", answers
        )
        self.assertIn(
            "No hand was tracked in the unfiltered run. Cannot compare.", answers
        )

    def test_report_is_plain_ascii_without_dashes(self):
        runs = make_runs()
        report = retest.build_report(
            runs,
            retest.build_answers(runs),
            generated_at="2026-01-01 09:00:00",
            port="COM3",
            gains_text=retest.DEFAULT_GAINS,
            open_trim=retest.DEFAULT_OPEN_TRIM,
            run_seconds=20.0,
        )
        report.encode("ascii")
        self.assertNotIn("\u2014", report)
        self.assertNotIn("\u2013", report)
        self.assertIn("Gains (thumb,index,middle,ring,pinky): 1.0,1.5,1.4,1.2,1.3", report)
        self.assertIn("Finger stop values from the range check", report)


class SampleTests(unittest.TestCase):
    def test_sample_is_marked(self):
        text = retest.build_sample_report()
        self.assertTrue(
            text.startswith("*** SAMPLE REPORT: FAKE DATA, NOT FROM A REAL HAND ***")
        )
        self.assertIn("All numbers in this file are fake.", text)
        self.assertIn("Fingers that still jitter: none.", text)
        self.assertNotIn("\u2014", text)


class CommandTests(unittest.TestCase):
    def test_commands_include_gains_trim_and_filter_off(self):
        class Args:
            port = "COM9"
            gains = "1.0,1.5,1.4,1.2,1.3"
            open_trim = 0.08
            run_seconds = 3.0
            range_check_time = 0.5
            dry_run = True
            no_show = True

        commands = retest.build_commands(Args())
        range_cmd = commands["range_check"]["display"]
        on_cmd = commands["filtered"]["display"]
        off_cmd = commands["unfiltered"]["display"]
        self.assertIn("--range-check", range_cmd)
        self.assertIn("--dry-run", range_cmd)
        self.assertIn("--finger-gains 1.0,1.5,1.4,1.2,1.3", on_cmd)
        self.assertIn("--finger-open-trim 0.08", on_cmd)
        self.assertIn("--filter one-euro", on_cmd)
        self.assertIn("--filter off", off_cmd)
        self.assertIn("--duration 3", on_cmd)
        self.assertIn("--port COM9", on_cmd)

    def test_bad_gains_rejected(self):
        with self.assertRaises(ValueError):
            retest.parse_gains("1.0,1.5")
        with self.assertRaises(ValueError):
            retest.parse_gains("1.0,0,1,1,1")
        with self.assertRaises(ValueError):
            retest.parse_gains("a,b,c,d,e")


if __name__ == "__main__":
    unittest.main(verbosity=2)
