"""Tests for BO plotting options."""

import tempfile
import unittest
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

from orchestrator.utils import plot_bo_results


class BOPlottingTests(unittest.TestCase):
    def tearDown(self):
        plt.close("all")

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


if __name__ == "__main__":
    unittest.main()
