"""Focused source-function tests without FMU or Ax runtime dependencies."""

import argparse
import ast
from collections import defaultdict
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]


def load_functions(path, namespace):
    # Importing bo_core would load the native simulator and the full Ax stack.
    tree = ast.parse(path.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef)]
    exec(compile(tree, str(path), "exec"), namespace)
    return namespace


DESIGNS = {}
exec(compile((ROOT / "EBASTv2_core" / "reward_designs.py").read_text(encoding="utf-8"),
             "reward_designs.py", "exec"), DESIGNS)
CORE = load_functions(ROOT / "orchestrator" / "bo_core.py", {
    "np": np, "json": json, "time": time,
    "RewardDesign7": DESIGNS["RewardDesign7"],
})


def flags(count=1):
    return {ship: {
        "collision": {"status": [False], "colliders": [None]},
        "grounding": [False], "navigation_failure": [False],
        "reaches_end_waypoint": [False], "outside_horizon": [False],
    } for ship in ["OS0"] + [f"TS{k}" for k in range(1, count + 1)]}


def set_event(info, ship, event, colliders=None):
    if event == "collision":
        info[ship][event] = {"status": [True], "colliders": [colliders or ["OTHER"]]}
    else:
        info[ship][event] = [True]


class Trial:
    def __init__(self, distances=((1000.0, 1000.0),), event=None, skip_map=False):
        self.stop_info = flags(len(distances))
        if event:
            set_event(self.stop_info, *event)
        self.ship_configs = [{"id": ship, "spawn": {"start_time": 0.0}}
                             for ship in self.stop_info]
        self.ship_configs[0]["fmu_params"] = {"COLAV": {"collision_zone_radius": 100.0}}
        self.skip_map_evaluation = skip_map
        self.time = self.stopTime = 15_000_000_000
        self.times = np.array([5.0, 15.0])
        self.positions = {"OS0": np.zeros(2)}
        self.positions.update({f"TS{k}": np.asarray(values, dtype=float)
                               for k, values in enumerate(distances, 1)})

    def get_ship_timeseries(self, ship, variable):
        assert variable in ("north", "east"), "COLAV distance must not be used"
        values = self.positions[ship] if variable == "north" else np.zeros(2)
        return self.times, np.arange(2), values

    def ship_slave(self, ship, block):
        return f"{ship}__{block}"

    def GetLastValue(self, slaveName, slaveVar):
        ship = slaveName.split("__")[0]
        return self.positions[ship][-1] if slaveVar == "north" else 0.0


class MetricsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        designs = subprocess.check_output(
            ["git", "show", "3ce5ac7:EBASTv2_core/reward_designs.py"], cwd=ROOT,
            text=True, encoding="utf-8",
        )
        reward = subprocess.check_output(
            ["git", "show", "3ce5ac7:EBASTv2_core/reward_function.py"], cwd=ROOT,
            text=True, encoding="utf-8",
        )
        cls.ast_reward = {}
        exec(compile(designs, "ast_reward_designs.py", "exec"), cls.ast_reward)
        tree = ast.parse(reward)
        tree.body = [node for node in tree.body if not (
            isinstance(node, ast.ImportFrom) and node.module == "EBASTv2_core.reward_designs")]
        exec(compile(tree, "ast_reward_function.py", "exec"), cls.ast_reward)

    def evaluate(self, trial):
        return CORE["compute_trial_metrics"](trial, len(trial.ship_configs) - 1)

    def test_curve_matches_latest_ast(self):
        for distance in (0.0, 99.0, 100.0, 101.0, 1000.0, 5000.0):
            result = self.evaluate(Trial(((distance, distance),)))
            self.assertAlmostEqual(result["minimum_distance_reward"],
                                   self.ast_reward["nearest_distance_reward_func"](distance))

    def test_objective_uses_and_records_configured_collision_radius(self):
        trial = Trial(((250.0, 1000.0),))
        trial.ship_configs[0]["fmu_params"]["COLAV"]["collision_zone_radius"] = 200.0
        result = self.evaluate(trial)
        self.assertAlmostEqual(result["objective"], np.log(51.0))
        self.assertAlmostEqual(result["final_distance_reward"], -np.log(801.0))
        self.assertEqual(result["collision_radius_m"], 200.0)

    def test_invalid_collision_radius_raises(self):
        for radius in (0.0, -1.0, np.nan, np.inf):
            trial = Trial()
            trial.ship_configs[0]["fmu_params"]["COLAV"]["collision_zone_radius"] = radius
            with self.subTest(radius=radius), self.assertRaisesRegex(ValueError, "collision radius"):
                self.evaluate(trial)

    def test_terminal_event_handling_matches_ast_at_constant_distance(self):
        for ship, event in (("OS0", "collision"), ("OS0", "grounding"),
                            ("OS0", "navigation_failure"), ("OS0", "reaches_end_waypoint"),
                            ("TS1", "collision"), ("TS1", "grounding"),
                            ("TS1", "navigation_failure"), ("TS1", "reaches_end_waypoint")):
            with self.subTest(ship=ship, event=event):
                trial = Trial(event=(ship, event))
                parts = defaultdict(list)
                observation = {
                    "own_ship_pos": np.zeros(3), "own_ship_forward_speed": np.array([0.0]),
                    "rel_tar_ships_pos": np.array([1000.0, 0.0, 0.0]),
                    "tar_ships_forward_speed": np.array([8.0]),
                    "remaining_requests": np.array([4.0]),
                }
                args = ("OS0", ["TS1"], [1], trial.stop_info, 1, parts, False,
                        ["TS1"], {"TS1": 1000.0}, {"max": np.array([4.0])},
                        [60.0], True, [0.0], [0.0], [True], [180.0])
                self.ast_reward["compute_reward"](observation, args)
                result = self.evaluate(trial)
                self.assertAlmostEqual(result["terminal_reward"], parts["termination_reward"][-1])
                self.assertEqual(result["objective"], -result["terminal_reward"])

    def test_objective_uses_closest_approach_to_any_target(self):
        trial = Trial(((300.0, 1000.0), (150.0, 5000.0)), ("OS0", "reaches_end_waypoint"))
        result = self.evaluate(trial)
        self.assertAlmostEqual(result["objective"], np.log(51.0))
        self.assertAlmostEqual(result["minimum_distance_reward"], -np.log(51.0))
        self.assertAlmostEqual(result["final_distance_reward"],
                               (-np.log(901.0) - np.log(4901.0)) / 2)
        self.assertEqual(result["objective_version"], "minimum_distance_v1")
        self.assertEqual(result["min_dist"], 150.0)
        self.assertEqual(result["final_dist_tar_2"], 5000.0)

    def test_positive_failure_has_no_distance_bonus(self):
        result = self.evaluate(Trial(((100.0, 100.0),), ("OS0", "collision")))
        self.assertEqual(result["danger_score"], 0.0)
        self.assertEqual(result["objective"], 0.0)

    def test_own_failure_overrides_simultaneous_terminal_outcome(self):
        for failure in ("collision", "grounding", "navigation_failure"):
            for ship, event in (("OS0", "reaches_end_waypoint"),
                                ("TS1", "collision"),
                                ("TS1", "grounding"),
                                ("TS1", "navigation_failure"),
                                ("TS1", "reaches_end_waypoint")):
                with self.subTest(failure=failure, ship=ship, event=event):
                    trial = Trial(((150.0, 1000.0),), ("OS0", failure))
                    set_event(trial.stop_info, ship, event)
                    result = self.evaluate(trial)
                    self.assertEqual(result["objective"], 0.0)
                    self.assertEqual(result["termination_reason"], "positive_termination")

    def test_collision_with_own_ship_is_not_invalid_target_collision(self):
        trial = Trial(event=("OS0", "collision"))
        set_event(trial.stop_info, "TS1", "collision", ["OS0"])
        result = self.evaluate(trial)
        self.assertFalse(result["tar_ships_collision"])
        self.assertEqual(result["terminal_reward"], 0.0)

    def test_timeout_and_map_exit_are_penalized(self):
        for event, reason in ((None, "time_limit"), (("TS1", "outside_horizon"), "outside_horizon")):
            result = self.evaluate(Trial(((150.0, 1000.0),), event=event))
            self.assertAlmostEqual(result["terminal_reward"], -np.log(51.0))
            self.assertTrue(result["unfinished"])
            self.assertEqual(result["termination_reason"], reason)

    def test_map_flags_ignored_when_disabled(self):
        trial = Trial(event=("OS0", "grounding"), skip_map=True)
        set_event(trial.stop_info, "TS1", "grounding")
        set_event(trial.stop_info, "TS1", "outside_horizon")
        result = self.evaluate(trial)
        self.assertFalse(result["own_ship_grounding"])
        self.assertFalse(result["tar_ships_grounding"])
        self.assertEqual(result["termination_reason"], "time_limit")

    def test_initial_and_pre_spawn_samples_excluded_from_objective(self):
        trial = Trial(((0.0, 1000.0),))
        trial.times = np.array([0.0, 15.0])
        result = self.evaluate(trial)
        self.assertEqual(result["min_dist"], 1000.0)
        self.assertAlmostEqual(result["objective"], np.log(901.0))
        trial.times = np.array([5.0, 15.0])
        trial.ship_configs[1]["spawn"]["start_time"] = 10.0
        result = self.evaluate(trial)
        self.assertEqual(result["min_dist"], 1000.0)
        self.assertAlmostEqual(result["objective"], np.log(901.0))

    def test_bad_inputs_raise_instead_of_producing_safe_scores(self):
        invalid = Trial(((np.nan, 1000.0),))
        missing = Trial()
        missing.stop_info["OS0"]["navigation_failure"] = []
        unknown = Trial()
        unknown.time = 0
        unspawned = Trial()
        unspawned.ship_configs[1]["spawn"]["start_time"] = 20.0
        for trial in (invalid, missing, unknown, unspawned):
            with self.subTest(trial=trial), self.assertRaises(ValueError):
                self.evaluate(trial)
        with self.assertRaises(ValueError):
            CORE["compute_trial_metrics"](Trial(), 2)

    def test_misaligned_histories_raise(self):
        trial = Trial()
        original = trial.get_ship_timeseries
        trial.get_ship_timeseries = lambda ship, var: (
            (np.array([6.0, 15.0]), np.arange(2), np.zeros(2))
            if ship == "TS1" else original(ship, var))
        with self.assertRaises(ValueError):
            self.evaluate(trial)


class TrafficgenParameterSpaceTests(unittest.TestCase):
    def setUp(self):
        self.settings_path = ROOT / "method_comparison" / "config" / "encounter_settings.json"
        self.encounters = [
            {"id": "TS1", "encounter_type": "head-on"},
            {"id": "TS2", "encounter_type": "crossing-give-way"},
        ]

    def test_vector_time_bounds_can_come_from_method_comparison_config(self):
        parameters = CORE["build_parameter_space_trafficgen"](
            self.encounters,
            self.settings_path,
            beta_margin=2.0,
            vector_time_bounds=[10, 30],
        )
        bounds = {item["name"]: item["bounds"] for item in parameters}
        self.assertEqual(bounds["ts1_vector_time"], [10, 30])
        self.assertEqual(bounds["ts2_vector_time"], [10, 30])

    def test_missing_vector_time_bounds_raise_a_clear_error(self):
        with self.assertRaisesRegex(ValueError, "vectorRange.*vector_time_bounds"):
            CORE["build_parameter_space_trafficgen"](
                self.encounters,
                self.settings_path,
                beta_margin=2.0,
            )


class MethodComparisonTrialTests(unittest.TestCase):
    def setUp(self):
        path = (ROOT / "method_comparison" / "simulation_groups" / "g1_sobol_bo_and_none"
                / "run_sobol_bo.py")
        tree = ast.parse(path.read_text(encoding="utf-8"))
        functions = [
            node for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name == "_evaluate_trial"
        ]
        sampler_path = ROOT / "method_comparison" / "utils" / "case_sampler.py"
        sampler_tree = ast.parse(sampler_path.read_text(encoding="utf-8"))
        functions.insert(0, next(
            node for node in sampler_tree.body
            if isinstance(node, ast.FunctionDef) and node.name == "encounters_from_parameters"
        ))
        self.calls = {}
        self.namespace = {
            "TARGET_SHIP_IDS": ["TS1", "TS2"],
            "GROUP": "g1_sobol_bo_and_none",
            "BUDGET": 10,
            "build_case": lambda encounters: self.calls.setdefault("encounters", encounters),
            "run_case": lambda case: ("sim", ["disturbance"]),
            "compute_trial_metrics": lambda sim, num_target_ships: {
                "objective": 4.25,
                "termination_reason": "time_limit",
            },
            "score_run": lambda sim: (-0.5, None),
            "save_run": lambda *args: self.calls.setdefault("saved", args),
        }
        exec(compile(ast.Module(body=functions, type_ignores=[]), str(path), "exec"), self.namespace)

    def test_trial_uses_bo_objective_and_saves_comparison_score(self):
        parameters = {
            "ts1_beta": -1.0,
            "ts1_relative_speed": 0.8,
            "ts1_vector_time": 15.0,
            "ts2_beta": 80.0,
            "ts2_relative_speed": 1.2,
            "ts2_vector_time": 25.0,
        }
        progress = {"runs": 0, "failures": 0}
        with redirect_stdout(io.StringIO()):
            raw_data, metrics = self.namespace["_evaluate_trial"](parameters, 3, progress)

        self.assertEqual(raw_data, {"objective": (4.25, None)})
        self.assertEqual(metrics["termination_reason"], "time_limit")
        self.assertEqual(
            self.calls["encounters"]["TS1"],
            {"beta": -1.0, "relativeSpeed": 0.8, "vectorTime": 15.0},
        )
        self.assertEqual(self.calls["saved"][-2:], (-0.5, None))
        self.assertEqual(progress, {"runs": 1, "failures": 0})


class FakeAxClient:
    def __init__(self, **kwargs):
        self.data = {}
        self.updates = []
        self.prediction_calls = []
        self.experiment = SimpleNamespace(trials={})

    def create_experiment(self, **kwargs):
        pass

    def get_next_trial(self):
        index = len(self.experiment.trials)
        self.experiment.trials[index] = SimpleNamespace(generator_runs=[
            SimpleNamespace(_generation_node_name="BoTorch")])
        return {"x": index}, index

    def complete_trial(self, trial_index, raw_data):
        self.data[trial_index] = raw_data["objective"][0]

    def get_model_predictions_for_parameterizations(self, parameterizations, metric_names):
        self.prediction_calls.append((parameterizations, metric_names, dict(self.data)))
        return [{"objective": (float(len(self.data)), 0.25)}]

    def get_trial(self, trial_index):
        def update_trial_data(raw_data):
            self.updates.append(trial_index)
            self.complete_trial(trial_index, raw_data)
        return SimpleNamespace(update_trial_data=update_trial_data)

    def get_best_trial(self, trial_indices, use_model_predictions):
        self.feasible_indices = trial_indices
        index = min(trial_indices, key=self.data.get)
        return index, {"x": index}, None


class OptimizationTests(unittest.TestCase):
    def test_penalties_rescale_and_best_selection_excludes_infeasible_trials(self):
        calls = iter([ValueError("unplaceable"), 30.0, ValueError("unplaceable"), 50.0])

        def evaluate(parameters):
            value = next(calls)
            if isinstance(value, Exception):
                raise value
            return {"objective": (value, None)}, {"objective": value}

        namespace = dict(CORE, AxClient=FakeAxClient,
                         GenerationStep=lambda **kwargs: kwargs,
                         GenerationStrategy=lambda **kwargs: kwargs,
                         Generators=SimpleNamespace(SOBOL="Sobol", BOTORCH_MODULAR="BoTorch"),
                         ObjectiveProperties=lambda **kwargs: kwargs,
                         traceback=SimpleNamespace(format_exc=lambda: "evaluation failed"))
        namespace = load_functions(ROOT / "orchestrator" / "bo_core.py", namespace)
        phase_timings = {}
        with redirect_stdout(io.StringIO()):
            client, best, history = namespace["run_ax_optimization"](
                "test", [], evaluate, total_trials=2, num_sobol_trials=0,
                phase_timings=phase_timings)
        self.assertEqual(client.data, {0: 55.0, 1: 30.0, 2: 55.0, 3: 50.0})
        self.assertEqual(best, {"x": 1})
        self.assertEqual(client.feasible_indices, [1, 3])
        self.assertEqual(history[0]["metrics"]["objective"], 55.0)
        self.assertEqual(history[2]["metrics"]["objective"], 55.0)
        self.assertEqual(
            history[0]["model_prediction"],
            {"objective_mean": 0.0, "objective_sem": 0.25},
        )
        self.assertEqual(history[1]["model_prediction"]["objective_mean"], 1.0)
        self.assertEqual(client.prediction_calls[0][2], {})
        self.assertGreater(phase_timings["BoTorch"], 0)

    def test_save_results_persists_model_prediction(self):
        client = SimpleNamespace(
            get_trial=lambda trial_index: SimpleNamespace(
                generation_method_str="BoTorch",
                status="TrialStatus.COMPLETED",
            )
        )
        prediction = {"objective_mean": 4.5, "objective_sem": 0.75}
        history = [{
            "trial_index": 0,
            "parameters": {"x": 1.0},
            "metrics": {"objective": 4.0},
            "model_prediction": prediction,
        }]

        with tempfile.TemporaryDirectory() as temp_dir:
            results_path = Path(temp_dir) / "results.json"
            CORE["save_results"](
                client, {"x": 1.0}, history, results_path, trim=False,
            )
            saved = json.loads(results_path.read_text(encoding="utf-8"))

        self.assertEqual(saved["history"][0]["model_prediction"], prediction)

    def test_replay_best_uses_feasible_minimum_objective(self):
        df = pd.DataFrame({"trial": [20, 21, 22], "status": ["FAILED", "COMPLETED", "COMPLETED"],
                           "objective": [-100.0, 8.0, 0.0], "danger_score": [100.0, -8.0, 0.0]},
                          index=[7, 9, 11])
        captured = []
        namespace = load_functions(ROOT / "orchestrator" / "bo_replay_trial.py", {
            "np": np, "pd": pd, "argparse": argparse, "Path": Path,
        })
        namespace.update({
            "get_scenario_info": lambda *args: {"config_path": "config", "encounter_settings_path": "settings"},
            "load_csv_and_json": lambda paths: (df, {}),
            "parse_encounters_from_results": lambda *args: [],
        })
        namespace["replay_trial"] = lambda index, *args, **kwargs: captured.append(index)
        with patch.object(sys, "argv", ["replay", "--scenario", "config", "--best"]), redirect_stdout(io.StringIO()):
            namespace["main"]()
        self.assertEqual(captured, [2])


if __name__ == "__main__":
    unittest.main()
