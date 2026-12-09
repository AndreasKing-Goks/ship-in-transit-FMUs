"""Tests for observed-safe scenarios and matched random budgets."""

from contextlib import nullcontext, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from method_comparison.simulation_groups.g2_gp_and_ast import run_gp_ast
from method_comparison.simulation_groups.g3_random_and_ast import run_random_ast
from method_comparison.simulation_groups.g4_gp_and_random import run_gp_random
from method_comparison.utils import results


class GpScenarioTests(unittest.TestCase):
    def test_loads_both_safe_classes_and_rejects_old_partition(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "g1_sobol_bo_and_none"
            path.mkdir()
            partition_path = path / "gp_observed_partition_seed_0.json"
            partition = {
                "metadata": {"seed": 0, "source": "completed_group1_scenarios"},
                "candidates": [
                    {"category": category, "case": {"id": index}}
                    for index, category in enumerate([
                        "observed_safe_low_uncertainty",
                        "observed_critical_low_uncertainty",
                        "observed_safe_high_uncertainty",
                    ])
                ],
            }
            partition_path.write_text(json.dumps(partition), encoding="utf-8")
            with patch.object(results, "RESULTS_DIR", Path(directory)):
                self.assertEqual(results.load_safe_partition_cases(0), [{"id": 0}, {"id": 2}])
                partition["metadata"]["source"] = "sobol"
                partition_path.write_text(json.dumps(partition), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "Invalid observed partition"):
                    results.load_safe_partition_cases(0)

    def test_both_groups_run_the_same_saved_cases_once(self):
        cases = [
            {"encounters": {"id": 1}, "spawn_requests": {"id": 1}},
            {"encounters": {"id": 2}, "spawn_requests": {"id": 2}},
        ]
        for module in (run_gp_ast, run_gp_random):
            with self.subTest(group=module.GROUP), \
                    patch.object(module, "SEEDS", [0]), \
                    patch.object(module, "load_safe_partition_cases", return_value=cases), \
                    patch.object(module, "load_runs", return_value=[]), \
                    patch.object(module, "profile_campaign", return_value=nullcontext()), \
                    patch.object(module, "run_case", return_value=("sim", [])) as run, \
                    patch.object(module, "score_run", return_value=(0.0, None)), \
                    patch.object(module, "save_run") as save, \
                    redirect_stdout(io.StringIO()):
                module.main()
                self.assertEqual([call.args[0] for call in run.call_args_list], cases)
                self.assertEqual(save.call_count, 2)

    def test_group3_samples_new_cases_matching_each_safe_count(self):
        cases_by_seed = {0: [{"id": "safe1"}, {"id": "safe2"}], 1: [{"id": "safe3"}], 2: []}
        random_cases = [{"id": "random1"}, {"id": "random2"}, {"id": "random3"}]
        with patch.object(run_random_ast, "SEEDS", [0, 1, 2]), \
                patch.object(run_random_ast, "load_safe_partition_cases",
                             side_effect=lambda seed: cases_by_seed[seed]), \
                patch.object(run_random_ast, "load_runs", return_value=[]), \
                patch.object(run_random_ast, "profile_campaign", return_value=nullcontext()), \
                patch.object(run_random_ast, "sample_case", side_effect=random_cases) as sample, \
                patch.object(run_random_ast, "run_case", return_value=("sim", [])) as run, \
                patch.object(run_random_ast, "score_run", return_value=(0.0, None)), \
                patch.object(run_random_ast, "save_run") as save, \
                redirect_stdout(io.StringIO()):
            run_random_ast.main()

        self.assertEqual(sample.call_count, 3)
        self.assertEqual([call.args[0] for call in run.call_args_list], random_cases)
        self.assertTrue(all(call.kwargs["policy"] is run_random_ast.ast_policy
                            for call in run.call_args_list))
        self.assertEqual([call.args[1] for call in save.call_args_list], [0, 0, 1])

    def test_missing_partition_stops_before_running(self):
        for module in (run_gp_ast, run_random_ast, run_gp_random):
            with self.subTest(group=module.GROUP), \
                    patch.object(module, "SEEDS", [0, 1]), \
                    patch.object(module, "load_safe_partition_cases",
                                 side_effect=[[], FileNotFoundError("missing seed 1")]), \
                    patch.object(module, "run_case") as run:
                with self.assertRaisesRegex(FileNotFoundError, "missing seed 1"):
                    module.main()
                run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
