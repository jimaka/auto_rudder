"""Straight-trim statistics from simulated, overlapping pose histories."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros1_trial_ui"))

from trial_plan import CORE_TOPICS
from trim_statistics import TrimStatistics


def sample(t, rate=0.01, yaw=0.0):
    return t, {"r_radps": math.radians(rate), "yaw_rad": math.radians(yaw)}


def snapshot(history, age=0.0):
    return {"topics": {CORE_TOPICS[0]: {"age_s": age}},
            "history": history, "latest": history[-1][1] if history else {}}


class TrimStatisticsTest(unittest.TestCase):
    def setUp(self):
        self.stats = TrimStatistics()

    def test_start_excludes_old_history_and_reset_pauses(self):
        data = snapshot([sample(4, yaw=20), sample(4.5, yaw=30), sample(5, yaw=32)])
        self.assertFalse(self.stats.active)
        self.stats.start(4.25)
        self.assertTrue(self.stats.active)
        self.assertTrue(self.stats.status)
        self.stats.update(data, 0.5)
        self.assertEqual(self.stats.elapsed_s, 0.5)
        self.assertAlmostEqual(self.stats.heading_delta_deg, 2)
        self.stats.start(5)
        self.stats.update(data, 0.5)
        self.assertEqual(self.stats.heading_delta_deg, 0)
        self.stats.reset()
        self.stats.update(data, 0.5)
        self.assertFalse(self.stats.active)
        self.assertEqual(self.stats.elapsed_s, 0)
        self.assertIsNone(self.stats.heading_delta_deg)

    def test_small_signed_rates_and_full_windows_beyond_snapshot_cache(self):
        self.stats.start(0)
        history = []
        for i in range(481):
            t = i / 4
            history = history[-4:] + [sample(t, rate=-0.01, yaw=0.01 * t)]
            self.stats.update(snapshot(history), 0.5)
            if t < 30:
                self.assertIsNone(self.stats.mean_30_degps)
            else:
                self.assertAlmostEqual(self.stats.mean_30_degps, -0.01)
            if t < 60:
                self.assertIsNone(self.stats.mean_60_degps)
            else:
                self.assertAlmostEqual(self.stats.mean_60_degps, -0.01)
        self.assertAlmostEqual(self.stats.heading_delta_deg, 1.2)
        self.assertEqual(self.stats.elapsed_s, 120)

    def test_irregular_spacing_and_interpolated_window_boundaries(self):
        self.stats.start(0)
        # Both cutoffs (6.125 and 36.125 s) fall inside a sampling interval.
        times = [i / 2 for i in range(133)] + [66.125]
        times.extend([61.1, 61.2, 61.3, 61.4])
        data = snapshot([sample(t, rate=(t - 36.125) / 1000) for t in sorted(times)])
        self.stats.update(data, 0.5)
        self.assertAlmostEqual(self.stats.mean_30_degps, 0.015)
        self.assertAlmostEqual(self.stats.mean_60_degps, 0.0)

    def test_unwrap_signed_heading_and_ignore_duplicates_without_mutation(self):
        for sign in (1, -1):
            self.stats.start(0)
            angles = [179, -179, -90, 0, 90, 179, -179]
            history = [sample(i / 4, yaw=sign * yaw) for i, yaw in enumerate(angles)]
            history.insert(2, history[1])
            data = snapshot(history)
            original = copy.deepcopy(data)
            self.stats.update(data, 0.5)
            self.stats.update(data, 0.5)
            self.assertEqual(data, original)
            self.assertAlmostEqual(self.stats.heading_delta_deg, sign * 362)

    def test_long_gap_discards_completed_windows_and_restarts(self):
        self.stats.start(0)
        history = [sample(i / 2, yaw=i / 10) for i in range(121)]
        self.stats.update(snapshot(history), 0.5)
        self.assertAlmostEqual(self.stats.mean_60_degps, 0.01)
        history.extend([sample(61, yaw=80), sample(61.5, yaw=78)])
        self.stats.update(snapshot(history), 0.5)
        self.assertTrue(self.stats.active)
        self.assertTrue(self.stats.status)
        self.assertEqual(self.stats.elapsed_s, 0.5)
        self.assertAlmostEqual(self.stats.heading_delta_deg, -2)
        self.assertIsNone(self.stats.mean_30_degps)
        self.assertIsNone(self.stats.mean_60_degps)
        history.extend(sample(62 + i / 2) for i in range(59))
        self.stats.update(snapshot(history), 0.5)
        self.assertAlmostEqual(self.stats.mean_30_degps, 0.01)
        self.assertEqual(self.stats.status, "")

    def test_stale_or_missing_pose_cannot_replay_cached_samples(self):
        history = [sample(0), sample(0.25, yaw=10)]
        for age in (None, -1, float("nan"), 0.51):
            with self.subTest(age=age):
                self.stats.start(0)
                self.stats.update(snapshot(history), 0.5)
                self.stats.update(snapshot(history, age), 0.5)
                self.assertIsNone(self.stats.heading_delta_deg)
                self.assertTrue(self.stats.status)
                self.stats.update(snapshot(history + [sample(0.5, yaw=60)]), 0.5)
                self.assertEqual(self.stats.heading_delta_deg, 0)
                self.assertEqual(self.stats.elapsed_s, 0)

    def test_invalid_samples_break_continuity_including_latest_between_samples(self):
        for fields in ({"r_radps": 0}, {"yaw_rad": 0, "r_radps": float("nan")}):
            with self.subTest(fields=fields):
                self.stats.start(0)
                history = [sample(0), (0.25, fields), sample(0.5, yaw=80)]
                self.stats.update(snapshot(history), 0.5)
                self.assertEqual(self.stats.heading_delta_deg, 0)
                self.assertTrue(self.stats.status)
                self.stats.update(dict(snapshot(history), latest=fields), 0.5)
                self.assertIsNone(self.stats.heading_delta_deg)
                self.stats.update(snapshot(history + [sample(0.75, yaw=30)]), 0.5)
                self.assertEqual(self.stats.heading_delta_deg, 0)


if __name__ == "__main__":
    unittest.main()
