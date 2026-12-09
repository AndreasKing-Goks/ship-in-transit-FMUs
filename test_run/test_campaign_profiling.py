"""Tests for per-seed profiling without running simulations."""

import ast
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import pstats
import random
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from method_comparison.utils import profiling

ROOT = Path(__file__).resolve().parents[1]


class ProfilingTests(unittest.TestCase):
    def test_summary_is_written_on_failure_and_exception_propagates(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            with patch.object(profiling, "ROOT", Path(temp_dir)), patch.dict(
                profiling.HARDCODED_PARAMETERS, {"profiling_enabled": False}
            ), redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError, "simulation failed"):
                    with profiling.profile_campaign("group", 3, {"runs": 2}):
                        raise RuntimeError("simulation failed")
                path = Path(temp_dir) / "method_comparison" / "results" / "group"
                summary = json.loads((path / "campaign_profile_seed_3.json").read_text())
                self.assertEqual(summary["status"], "failed")
                self.assertEqual(summary["completed_simulations"], 2)
                self.assertGreaterEqual(summary["elapsed_seconds"], 0)
                self.assertEqual(summary["seconds_per_simulation"], summary["elapsed_seconds"] / 2)
                self.assertFalse((path / "campaign_profile_seed_3.prof").exists())

    def test_enabled_profiler_writes_readable_stats_and_summary(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            with patch.object(profiling, "ROOT", Path(temp_dir)), patch.dict(
                profiling.HARDCODED_PARAMETERS, {"profiling_enabled": True}
            ), redirect_stdout(io.StringIO()):
                with profiling.profile_campaign("group", 4, name="partition"):
                    sum(range(100))
                path = Path(temp_dir) / "method_comparison" / "results" / "group"
                summary = json.loads((path / "partition_profile_seed_4.json").read_text())
                self.assertEqual(summary["status"], "completed")
                self.assertIsNone(summary["completed_simulations"])
                self.assertIsNone(summary["seconds_per_simulation"])
                self.assertGreater(pstats.Stats(str(path / "partition_profile_seed_4.prof")).total_calls, 0)
                self.assertIn("function calls", (path / "partition_profile_seed_4.txt").read_text())

    def test_group_runners_record_completed_simulations(self):
        groups = {
            "g1_sobol_bo_and_none": "run_sobol_bo.py",
            "g2_gp_and_ast": "run_gp_ast.py",
            "g3_random_and_ast": "run_random_ast.py",
            "g4_gp_and_random": "run_gp_random.py",
            "g5_mc_and_none": "run_mc.py",
        }
        with tempfile.TemporaryDirectory() as temp_dir:
            temp_root = Path(temp_dir)
            with patch.object(profiling, "ROOT", temp_root), patch.dict(
                profiling.HARDCODED_PARAMETERS, {"profiling_enabled": False}
            ), redirect_stdout(io.StringIO()):
                for group, filename in groups.items():
                    with self.subTest(group=group):
                        path = ROOT / "method_comparison" / "simulation_groups" / group / filename
                        tree = ast.parse(path.read_text(encoding="utf-8"))
                        body = tree.body
                        if group in {"g2_gp_and_ast", "g3_random_and_ast", "g4_gp_and_random"}:
                            body = next(node for node in body
                                        if isinstance(node, ast.FunctionDef) and node.name == "main").body
                        loop = next(node for node in body if isinstance(node, ast.For))
                        state = temp_root / group

                        def optimize(**kwargs):
                            kwargs["phase_timings"].update({"Sobol": 1.0, "BoTorch": 2.0})
                            kwargs["evaluate_fn"]({})
                            kwargs["evaluate_fn"]({})
                            return SimpleNamespace(
                                fit_model=lambda: None, save_to_json_file=lambda **kw: None
                            ), {}, []

                        namespace = {
                            "SEEDS": [0], "BUDGET": 2, "NUM_SOBOL_TRIALS": 1,
                            "GROUP": group, "BO_RESULTS_DIR": state,
                            "PARAMETER_SPACE": [], "profile_campaign": profiling.profile_campaign,
                            "random": random, "time": time,
                            "load_runs": lambda *args: [],
                            "_evaluate_trial": lambda params, seed, progress: progress.update(
                                runs=progress["runs"] + 1
                            ),
                            "run_ax_optimization": optimize, "save_results": lambda *args: None,
                            "sample_case": lambda rng: {}, "pick_encounters": lambda rng: {},
                            "cases_by_seed": {0: [{}, {}]},
                            "build_case": lambda encounters: {}, "CaseNotGenerated": ValueError,
                            "make_random_policy": lambda rng: None, "ast_policy": None,
                            "run_case": lambda *args, **kwargs: (None, []),
                            "score_run": lambda sim: (0.0, None),
                            "save_run": lambda *args: None,
                        }
                        exec(compile(ast.Module(body=[loop], type_ignores=[]), str(path), "exec"), namespace)
                        summary_path = (temp_root / "method_comparison" / "results" / group
                                        / "campaign_profile_seed_0.json")
                        summary = json.loads(summary_path.read_text())
                        self.assertEqual(summary["completed_simulations"], 2)
                        self.assertEqual(summary["status"], "completed")
                        if group.startswith("g1"):
                            self.assertEqual(summary["phase_seconds"], {"Sobol": 1.0, "BoTorch": 2.0})


if __name__ == "__main__":
    unittest.main()
