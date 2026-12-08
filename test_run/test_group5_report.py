"""Tests for the Monte Carlo campaign report without simulator dependencies."""

import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from method_comparison.simulation_groups.g5_mc_and_none import report


def write_seed(path, seed, runs, elapsed):
    (path / f"seed_{seed}.jsonl").write_text(
        "".join(json.dumps(run) + "\n" for run in runs), encoding="utf-8"
    )
    (path / f"campaign_profile_seed_{seed}.json").write_text(json.dumps({
        "group": report.GROUP, "seed": seed, "task": "campaign",
        "status": "completed", "elapsed_seconds": elapsed,
        "completed_simulations": len(runs), "profiling_enabled": True,
    }), encoding="utf-8")


class Group5ReportTests(unittest.TestCase):
    def test_summary_classifies_score_boundary_and_pools_different_budgets(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            write_seed(path, 2, [
                {"score": -math.log1p(500 - 100), "failure": None},
                {"score": -math.log1p(450 - 100), "failure": None},
                {"score": 0, "failure": "collision"},
            ], 30)
            write_seed(path, 5, [{"score": 0, "failure": "navigation_failure"}], 20)
            with patch.object(report, "RESULTS_DIR", path), patch.dict(
                report.HARDCODED_PARAMETERS, {"partition_min_distance": 450}
            ), patch.object(report, "SIMULATION_CONFIG", {
                "ships": [{"fmu_params": {"COLAV": {"collision_zone_radius": 100}}}]
            }):
                report.main()
            text = (path / report.REPORT_NAME).read_text(encoding="utf-8")
            self.assertIn("Critical cases: **3 / 4 (75.00%)**", text)
            self.assertIn("Safe cases: **1 / 4 (25.00%)**", text)
            self.assertIn("| 2 | 3 | 1 | 2 | 66.67 | 1 | 0 |", text)
            self.assertIn("| 5 | 1 | 0 | 1 | 100.00 | 0 | 1 |", text)
            self.assertIn("Pooled campaign time per simulation: **12.50 s**", text)
            self.assertIn("Pooled campaign time per critical case: **16.67 s**", text)
            self.assertIn("grounding check", text)

    def test_incomplete_or_inconsistent_profile_preserves_existing_report(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            write_seed(path, 0, [{"score": 0, "failure": None}], 10)
            output = path / report.REPORT_NAME
            output.write_text("previous report", encoding="utf-8")
            profile_path = path / "campaign_profile_seed_0.json"
            original = json.loads(profile_path.read_text(encoding="utf-8"))
            for change in ({"status": "failed"}, {"completed_simulations": 2},
                           {"elapsed_seconds": float("nan")}):
                profile_path.write_text(json.dumps({**original, **change}), encoding="utf-8")
                with patch.object(report, "RESULTS_DIR", path):
                    with self.assertRaises(ValueError):
                        report.main()
                self.assertEqual(output.read_text(encoding="utf-8"), "previous report")
            profile_path.unlink()
            with self.assertRaises(FileNotFoundError):
                report.build_report(path, 450, 100)

    def test_rejects_invalid_scores_and_failure_labels(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            for score, failure in ((float("nan"), None), (1, None), (True, None),
                                   (0, "unknown"), (-1, "collision")):
                with self.subTest(score=score, failure=failure):
                    write_seed(path, 0, [{"score": score, "failure": failure}], 1)
                    with self.assertRaisesRegex(ValueError, "Invalid score or failure"):
                        report.build_report(path, 450, 100)

    def test_empty_single_seed_and_zero_critical_cases(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            with self.assertRaisesRegex(ValueError, "No Group 5 campaign results"):
                report.build_report(path, 450, 100)
            write_seed(path, 0, [], 0)
            with self.assertRaisesRegex(ValueError, "count does not match"):
                report.build_report(path, 450, 100)
            write_seed(path, 0, [{"score": -10, "failure": None}], 2)
            text = report.build_report(path, 450, 100)
            self.assertIn("one seed; SD unavailable", text)
            self.assertIn("unavailable (no critical cases)", text)
            with self.assertRaises(ValueError):
                report.build_report(path, 100, 100)


if __name__ == "__main__":
    unittest.main()
