"""Save objective and search-space plots for every configured Group 1 seed."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from method_comparison.utils.config import HARDCODED_PARAMETERS
from orchestrator.utils import plot_bo_results, view_bo_results_table


def main():
    results_dir = ROOT / "method_comparison" / "results" / "g1_sobol_bo_and_none"
    histories = [
        results_dir / f"ax_results_seed_{seed}.json"
        for seed in HARDCODED_PARAMETERS["seeds"]
    ]
    for path in histories:
        if not path.is_file():
            raise FileNotFoundError(
                f"Missing Ax history: {path}. Run run_sobol_bo.py before plotting."
            )
    for path in histories:
        view_bo_results_table(path, save_csv=True)
        metrics_path = path.with_name(f"{path.stem}_metrics.csv")
        try:
            plot_bo_results(
                metrics_path, save=True, show=False,
                feasible_only=True, include_parallel=False,
                color_by_objective=True,
            )
        finally:
            plt.close("all")


if __name__ == "__main__":
    main()