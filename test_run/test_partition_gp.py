"""Partition classification and real Ax save/reload checks without FMUs."""

from contextlib import redirect_stdout
from contextlib import nullcontext
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import call, patch

import numpy as np
from ax.adapter.registry import Generators
from ax.generation_strategy.generation_strategy import GenerationStep, GenerationStrategy
from ax.service.ax_client import AxClient, ObjectiveProperties

from method_comparison.simulation_groups.g1_sobol_bo_and_none import partition_gp


class PartitionTests(unittest.TestCase):
    def test_main_partitions_configured_seeds(self):
        with patch.dict(partition_gp.HARDCODED_PARAMETERS, {"seeds": [2, 7]}):
            with patch.object(partition_gp, "partition_campaign") as partition, \
                    patch.object(partition_gp, "profile_campaign", return_value=nullcontext()):
                partition_gp.main()
        results_dir = partition_gp.ROOT / "method_comparison" / "results" / "g1_sobol_bo_and_none"
        self.assertEqual(partition.call_args_list, [call(results_dir, 2), call(results_dir, 7)])

    def test_four_categories_and_threshold_equality(self):
        trials = [{
            "trial_index": index, "parameters": {"x": index},
            "metrics": {"min_dist": distance, "own_ship_collision": collision,
                        "own_ship_grounding": False, "own_ship_navigation_failure": False},
        } for index, (distance, collision) in enumerate([
            (451, False), (500, False), (450, False), (600, True),
        ])]
        cases = [{"encounters": {}, "spawn_requests": {"OS0": {}}}] * 4
        records, uncertainty_cutoff = partition_gp.classify_candidates(
            trials, cases, [1, 1, 10, 10],
            [1.0, 9.0, 9.0, 1.0], 450.0, 50.0, 100.0,
        )
        self.assertEqual(uncertainty_cutoff, 2.0)
        self.assertEqual([record["category"] for record in records], [
            "observed_safe_low_uncertainty",
            "observed_safe_high_uncertainty",
            "observed_critical_high_uncertainty",
            "observed_critical_low_uncertainty",
        ])
        records, _ = partition_gp.classify_candidates(
            trials[:1], cases[:1], [1], [4.0], 450.0, 80.0, 100.0,
        )
        self.assertEqual(records[0]["category"], "observed_safe_low_uncertainty")

    def test_invalid_predictions_and_settings_raise(self):
        for means, variances, distance, percentile, radius in (
            ([np.nan], [1.0], 450.0, 80.0, 100.0),
            ([1.0], [-1.0], 450.0, 80.0, 100.0),
            ([1.0], [np.inf], 450.0, 80.0, 100.0),
            ([], [], 450.0, 80.0, 100.0),
            ([1.0], [1.0], 100.0, 80.0, 100.0),
            ([1.0], [1.0], 450.0, 100.0, 100.0),
            ([1.0], [1.0], 450.0, 80.0, 500.0),
            ([1.0], [1.0], 450.0, 80.0, np.nan),
            ([1.0], [1.0], 450.0, 80.0, 0.0),
        ):
            with self.subTest(means=means, variances=variances,
                              distance=distance, percentile=percentile, radius=radius):
                with self.assertRaises(ValueError):
                    partition_gp.classify_candidates(
                        [{"x": 0.0}], [{}], means, variances, distance, percentile, radius,
                    )

    def test_old_objective_is_rejected_before_model_loading(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "ax_results_seed_0.json").write_text(json.dumps({
                "history": [{
                    "trial_status": "COMPLETED",
                    "metrics": {"objective_version": "ast_terminal_3ce5ac7"},
                }],
            }), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "minimum_distance_v1"):
                partition_gp.partition_campaign(path, 0)

    def test_missing_or_mixed_campaign_radii_are_rejected(self):
        for radii in ((None,), (100.0, 200.0), (np.nan,), (0.0,)):
            with self.subTest(radii=radii), tempfile.TemporaryDirectory() as directory:
                path = Path(directory)
                history = [{
                    "trial_status": "COMPLETED",
                    "metrics": {
                        "objective_version": "minimum_distance_v1",
                        **({"collision_radius_m": radius} if radius is not None else {}),
                    },
                } for radius in radii]
                (path / "ax_results_seed_0.json").write_text(
                    json.dumps({"history": history}), encoding="utf-8",
                )
                with self.assertRaisesRegex(ValueError, "collision_radius_m"):
                    partition_gp.partition_campaign(path, 0)

    def test_real_ax_save_reload_and_observed_scenarios(self):
        client = AxClient(
            generation_strategy=GenerationStrategy(steps=[
                GenerationStep(generator=Generators.SOBOL, num_trials=3),
                GenerationStep(generator=Generators.BOTORCH_MODULAR, num_trials=-1),
            ]),
            random_seed=0,
            verbose_logging=False,
        )
        client.create_experiment(
            name="partition_test",
            parameters=[{"name": "x", "type": "range", "bounds": [0.0, 1.0]}],
            objectives={"objective": ObjectiveProperties(minimize=True)},
        )
        history = []
        for _ in range(4):
            parameters, index = client.get_next_trial()
            objective = 10.0 * parameters["x"] ** 2
            client.complete_trial(index, raw_data={"objective": (objective, None)})
            history.append({
                "trial_index": index,
                "parameters": parameters,
                "trial_status": "COMPLETED",
                "metrics": {
                    "objective": objective,
                    "objective_version": "minimum_distance_v1",
                    "collision_radius_m": 200.0,
                    "min_dist": 500.0 if index == 0 else 300.0,
                    "own_ship_collision": False,
                    "own_ship_grounding": False,
                    "own_ship_navigation_failure": False,
                },
            })

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            state_path = path / "ax_state_seed_0.json"
            client.save_to_json_file(filepath=str(state_path))
            runs = [{"encounters": {"x": item["parameters"]["x"]},
                     "spawn_requests": {"OS0": {"id": item["trial_index"]}}}
                    for item in history]
            history.insert(1, {"trial_index": 9, "trial_status": "FAILED",
                               "parameters": {"x": 0.5}, "metrics": {"error": "infeasible"}})
            (path / "ax_results_seed_0.json").write_text(
                json.dumps({"history": history}), encoding="utf-8",
            )
            (path / "seed_0.jsonl").write_text(
                "".join(json.dumps(run) + "\n" for run in runs), encoding="utf-8",
            )

            settings = {
                "partition_min_distance": 450.0,
                "partition_uncertainty_percentile": 80.0,
            }
            with patch.dict(partition_gp.HARDCODED_PARAMETERS, settings), \
                    patch.object(partition_gp, "encounters_from_parameters", side_effect=lambda p: p), \
                    redirect_stdout(io.StringIO()):
                output_path = partition_gp.partition_campaign(path, 0)
            output = json.loads(output_path.read_text(encoding="utf-8"))
            self.assertEqual(len(output["candidates"]), 4)
            self.assertEqual(output["metadata"]["evaluated_trials"], 4)
            self.assertEqual(output["metadata"]["collision_radius_m"], 200.0)
            self.assertEqual(sum(output["metadata"]["category_counts"].values()), 4)
            records = output["candidates"]
            self.assertEqual(records[0]["case"], runs[0])
            self.assertTrue(records[0]["category"].startswith("observed_safe_"))
            self.assertTrue(all(r["category"].startswith("observed_critical_") for r in records[1:]))
            self.assertTrue(all(np.isfinite(record["objective_mean"]) for record in records))
            np.testing.assert_allclose(
                [record["objective_std"] ** 2 for record in records],
                [record["objective_variance"] for record in records],
            )
            std_cutoff = np.percentile([record["objective_std"] for record in records], 80)
            self.assertAlmostEqual(output["metadata"]["uncertainty_std_threshold"], std_cutoff)
            runs[0]["encounters"] = {"x": -1}
            (path / "seed_0.jsonl").write_text(
                "".join(json.dumps(run) + "\n" for run in runs), encoding="utf-8",
            )
            with patch.dict(partition_gp.HARDCODED_PARAMETERS, settings), \
                    patch.object(partition_gp, "encounters_from_parameters", side_effect=lambda p: p):
                with self.assertRaisesRegex(ValueError, "does not match trial"):
                    partition_gp.partition_campaign(path, 0)


if __name__ == "__main__":
    unittest.main()
