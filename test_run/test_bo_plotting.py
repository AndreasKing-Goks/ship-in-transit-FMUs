"""Tests for BO plotting options."""

from contextlib import redirect_stdout
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

from orchestrator.utils import plot_bo_results, plot_bo_parameter_trajectories
from method_comparison.simulation_groups.g1_sobol_bo_and_none import plotting
from method_comparison.simulation_groups.g5_mc_and_none import plotting as mc_plotting


class BOPlottingTests(unittest.TestCase):
    def tearDown(self):
        plt.close("all")

    def test_objective_colors_share_scale_and_lower_is_red(self):
        df = pd.DataFrame({
            "trial": [0, 1, 2, 3], "phase": ["Sobol", "BoTorch", "BoTorch", "Sobol"],
            "feasible": [True, True, True, False],
            "objective": [0.0, 0.0, 8.0, float("inf")],
            "param_speed": [5, 6, 7, 8], "param_angle": [10, 20, 30, 40],
        })
        fig = plot_bo_parameter_trajectories(
            df, ["param_speed", "param_angle"], color_by_objective=True
        )
        fig.canvas.draw()
        for ax in fig.axes[:2]:
            sobol, bo, failed = ax.collections
            self.assertIs(sobol.norm, bo.norm)
            self.assertIs(sobol.norm, fig.axes[0].collections[0].norm)
            self.assertEqual(list(sobol.get_facecolors()[0]), list(bo.get_facecolors()[0]))
            low, high = bo.get_facecolors()
            self.assertGreater(low[0], low[2])
            self.assertGreater(high[2], high[0])
            self.assertEqual(len(failed.get_offsets()), 1)
            self.assertNotEqual(sobol.get_paths()[0].vertices.tolist(),
                                bo.get_paths()[0].vertices.tolist())
        self.assertIn("red = more dangerous", fig.axes[-1].get_ylabel())

    def test_feasible_only_without_parallel_coordinates(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "metrics.csv"
            pd.DataFrame([
                {"trial": 0, "type": "Sobol", "status": "COMPLETED",
                 "objective": 3.0, "param_speed": 5.0},
                {"trial": 1, "type": "Sobol", "status": "FAILED",
                 "objective": 100.0, "param_speed": 50.0},
                {"trial": 2, "type": "BoTorch", "status": "COMPLETED",
                 "objective": 2.0, "param_speed": 7.0},
            ]).to_csv(path, index=False)
            plot_bo_results(path, show=False, feasible_only=True, include_parallel=False)

            self.assertEqual(len(plt.get_fignums()), 2)
            objective = plt.figure(plt.get_fignums()[0]).axes[0]
            trajectory = plt.figure(plt.get_fignums()[1]).axes[0]
            self.assertEqual(
                [int(point[0]) for collection in objective.collections
                 for point in collection.get_offsets()], [0, 2],
            )
            self.assertEqual(list(trajectory.lines[0].get_xdata()), [0, 2])
            self.assertEqual(list(trajectory.lines[0].get_ydata()), [5.0, 7.0])
            self.assertEqual(
                [int(point[0]) for collection in trajectory.collections
                 for point in collection.get_offsets()], [0, 2],
            )
            self.assertEqual(
                {p.name for p in Path(directory).glob("*.png")},
                {"metrics_convergence.png", "metrics_param_trajectories.png"},
            )

    def test_default_preserves_failed_trials_and_parallel_plot(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "metrics.csv"
            pd.DataFrame([
                {"trial": 0, "type": "Sobol", "status": "COMPLETED",
                 "objective": 3.0, "param_speed": 5.0},
                {"trial": 1, "type": "Sobol", "status": "FAILED",
                 "objective": 100.0, "param_speed": 50.0},
            ]).to_csv(path, index=False)
            plot_bo_results(path, save=False, show=False)

            self.assertEqual(len(plt.get_fignums()), 3)
            objective = plt.figure(plt.get_fignums()[0]).axes[0]
            trajectory = plt.figure(plt.get_fignums()[1]).axes[0]
            self.assertIn("infeasible (failed)", objective.get_legend_handles_labels()[1])
            self.assertEqual(list(trajectory.lines[0].get_xdata()), [0, 1])

    def test_all_failed_trials_produces_empty_plots(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "metrics.csv"
            pd.DataFrame([
                {"trial": 0, "type": "Sobol", "status": "FAILED",
                 "objective": 100.0, "param_speed": 50.0},
            ]).to_csv(path, index=False)
            plot_bo_results(path, save=False, show=False,
                            feasible_only=True, include_parallel=False)

            objective = plt.figure(plt.get_fignums()[0]).axes[0]
            trajectory = plt.figure(plt.get_fignums()[1]).axes[0]
            self.assertFalse(objective.collections)
            self.assertEqual(len(trajectory.lines[0].get_xdata()), 0)
            self.assertFalse(trajectory.collections)

    def test_group1_batch_saves_all_configured_seeds_and_closes_figures(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            results = root / "method_comparison" / "results" / "g1_sobol_bo_and_none"
            results.mkdir(parents=True)
            for seed in (2, 5):
                (results / f"ax_results_seed_{seed}.json").write_text(json.dumps({
                    "history": [{
                        "trial_index": 0, "trial_type": "Sobol",
                        "trial_status": "COMPLETED", "parameters": {"speed": seed},
                        "metrics": {"objective": 3.0},
                    }],
                }), encoding="utf-8")
            with patch.object(plotting, "ROOT", root), patch.dict(
                plotting.HARDCODED_PARAMETERS, {"seeds": [2, 5]}
            ), redirect_stdout(io.StringIO()):
                plotting.main()
            self.assertEqual(
                {path.name for path in results.glob("*.png")},
                {f"ax_results_seed_{seed}_metrics_{suffix}.png"
                 for seed in (2, 5) for suffix in ("convergence", "param_trajectories")},
            )
            for seed in (2, 5):
                self.assertTrue((results / f"ax_results_seed_{seed}_metrics.csv").is_file())
            self.assertFalse(plt.get_fignums())

    def test_group1_batch_rejects_missing_history_before_plotting(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(plotting, "ROOT", Path(directory)), patch.dict(
                plotting.HARDCODED_PARAMETERS, {"seeds": [7]}
            ), patch.object(plotting, "plot_bo_results") as plot:
                with self.assertRaisesRegex(FileNotFoundError, "ax_results_seed_7"):
                    plotting.main()
                plot.assert_not_called()

    def test_mc_batch_keeps_failure_outcomes_and_plots_saved_samples(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            results = root / "method_comparison" / "results" / "g5_mc_and_none"
            results.mkdir(parents=True)
            runs = [
                {"score": score, "failure": failure, "encounters": {
                    "TS1": {"relativeSpeed": 0.8, "vectorTime": 15, "beta": index},
                }}
                for index, (score, failure) in enumerate(
                    [(-6.0, None), (0.0, "collision"), (0.0, "navigation_failure")]
                )
            ]
            for seed in (1, 4):
                (results / f"seed_{seed}.jsonl").write_text(
                    "".join(json.dumps(run) + "\n" for run in runs), encoding="utf-8"
                )
            df = mc_plotting.load_samples(results / "seed_1.jsonl")
            self.assertEqual(list(df["objective"]), [6.0, 0.0, 0.0])
            self.assertTrue(df["feasible"].all())
            self.assertEqual(list(df["param_ts1_beta"]), [0, 1, 2])
            fig, ax = plt.subplots()
            mc_plotting.plot_bo_convergence(df, ax)
            self.assertEqual(list(ax.collections[0].get_offsets()[:, 1]), [6.0, 0.0, 0.0])
            self.assertIn("Monte Carlo", ax.collections[0].get_label())
            plt.close(fig)
            with patch.object(mc_plotting, "ROOT", root), patch.dict(
                mc_plotting.HARDCODED_PARAMETERS, {"seeds": [1, 4]}
            ), redirect_stdout(io.StringIO()):
                mc_plotting.main()
            self.assertEqual(
                {path.name for path in results.glob("*.png")},
                {f"seed_{seed}_metrics_{suffix}.png"
                 for seed in (1, 4) for suffix in ("convergence", "param_trajectories")},
            )
            self.assertTrue((results / "seed_1_metrics.csv").is_file())
            self.assertFalse(plt.get_fignums())

    def test_mc_rejects_empty_or_invalid_samples(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "seed_0.jsonl"
            path.write_text("", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "No saved simulations"):
                mc_plotting.load_samples(path)
            run = {"score": float("nan"), "failure": None,
                   "encounters": {"TS1": {"relativeSpeed": 1, "vectorTime": 15, "beta": 0}}}
            path.write_text(json.dumps(run) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Invalid score or failure"):
                mc_plotting.load_samples(path)
            run["score"] = -5
            run["encounters"]["TS1"]["beta"] = float("inf")
            path.write_text(json.dumps(run) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Invalid TS1.beta"):
                mc_plotting.load_samples(path)

    def test_mc_batch_rejects_missing_seed_before_plotting(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(mc_plotting, "ROOT", Path(directory)), patch.dict(
                mc_plotting.HARDCODED_PARAMETERS, {"seeds": [7]}
            ), patch.object(mc_plotting, "plot_bo_convergence") as plot:
                with self.assertRaisesRegex(FileNotFoundError, "seed_7"):
                    mc_plotting.main()
                plot.assert_not_called()


if __name__ == "__main__":
    unittest.main()
