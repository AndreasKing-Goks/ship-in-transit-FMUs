"""Tests for the Group 1 results report."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from method_comparison.simulation_groups.g1_sobol_bo_and_none import report


def write_seed(directory, seed, cases, elapsed):
    history, candidates, runs = [], [], []
    counts = {}
    for index, (distance, std, collision) in enumerate(cases):
        parameters = {"speed": index}
        case = {"encounters": {"id": index}, "spawn_requests": {"id": index}}
        metrics = {
            "min_dist": distance, "own_ship_collision": collision,
            "own_ship_grounding": False, "own_ship_navigation_failure": False,
        }
        category = (
            f"observed_{'safe' if distance > 450 and not collision else 'critical'}_"
            f"{'low' if std <= 0.5 else 'high'}_uncertainty"
        )
        history.append({"trial_index": index, "trial_status": "COMPLETED",
                        "parameters": parameters, "metrics": metrics})
        candidates.append({
            "trial_index": index, "parameters": parameters,
            "observed_min_distance_m": distance,
            "observed_own_ship_failure": collision, "objective_std": std,
            "case": case, "category": category,
        })
        runs.append({**case, "failure": "collision" if collision else None})
        counts[category] = counts.get(category, 0) + 1
    history.append({"trial_status": "FAILED", "metrics": {}})
    metadata = {
        "seed": seed, "source": "completed_group1_scenarios",
        "evaluated_trials": len(cases), "uncertainty_std_threshold": 0.5,
        "min_distance_m": 450, "uncertainty_percentile": 80,
        "category_counts": counts,
    }

    def save(name, value):
        (directory / name).write_text(json.dumps(value), encoding="utf-8")

    save(f"ax_results_seed_{seed}.json", {"history": history})
    save(f"gp_observed_partition_seed_{seed}.json",
         {"metadata": metadata, "candidates": candidates})
    save(f"campaign_profile_seed_{seed}.json", {
        "group": report.GROUP, "seed": seed, "task": "campaign",
        "status": "completed", "elapsed_seconds": elapsed,
        "completed_simulations": len(cases), "profiling_enabled": False,
    })
    save(f"partition_profile_seed_{seed}.json", {
        "group": report.GROUP, "seed": seed, "task": "partition",
        "status": "completed", "elapsed_seconds": 2, "profiling_enabled": True,
    })
    (directory / f"seed_{seed}.jsonl").write_text(
        "".join(json.dumps(run) + "\n" for run in runs), encoding="utf-8"
    )


class Group1ReportTests(unittest.TestCase):
    def test_summary_handles_different_budgets_and_failed_attempts(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            write_seed(path, 1, [(600, 0.9, False), (450, 0.2, True)], 20)
            write_seed(path, 4, [(200, 0.8, False)], 10)
            with patch.object(report, "RESULTS_DIR", path):
                report.main()
            text = (path / report.REPORT_NAME).read_text(encoding="utf-8")
            self.assertIn("Completed simulations: **3**", text)
            self.assertIn("Critical cases: **2 / 3 (66.67%)**", text)
            self.assertIn("Safe cases: **1 / 3 (33.33%)**", text)
            self.assertIn("collision failures: **1 / 3 (33.33%)**", text)
            self.assertIn("trial attempts: **2**", text)
            self.assertIn("| 1 | 2 | 0 | 1 | 1 | 0 | 450.00 | 80.0 | 0.500 |", text)
            self.assertIn("| 4 | 1 | 0 | 0 | 0 | 1 | 450.00 | 80.0 | 0.500 |", text)
            self.assertIn("Pooled campaign time per simulation: **10.00 s**", text)
            self.assertIn("Pooled campaign time per critical case: **15.00 s**", text)

    def test_missing_or_inconsistent_inputs_do_not_overwrite_report(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            write_seed(path, 0, [(600, 0.9, False)], 10)
            output = path / report.REPORT_NAME
            output.write_text("previous report", encoding="utf-8")
            partition_path = path / "gp_observed_partition_seed_0.json"
            partition = json.loads(partition_path.read_text(encoding="utf-8"))
            partition["candidates"][0]["category"] = "observed_critical_high_uncertainty"
            partition_path.write_text(json.dumps(partition), encoding="utf-8")
            with patch.object(report, "RESULTS_DIR", path):
                with self.assertRaisesRegex(ValueError, "does not match trial"):
                    report.main()
                self.assertEqual(output.read_text(encoding="utf-8"), "previous report")
                partition_path.unlink()
                with self.assertRaises(FileNotFoundError):
                    report.main()
                self.assertEqual(output.read_text(encoding="utf-8"), "previous report")

    def test_single_seed_without_critical_cases(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            write_seed(path, 2, [(600, 0.9, False)], 5)
            text = report.build_report(path)
            self.assertIn("one seed; SD unavailable", text)
            self.assertIn("unavailable (no critical cases)", text)

    def test_no_campaigns_fails(self):
        with tempfile.TemporaryDirectory() as temp:
            with self.assertRaisesRegex(ValueError, "No Group 1 campaign results"):
                report.build_report(Path(temp))


if __name__ == "__main__":
    unittest.main()
