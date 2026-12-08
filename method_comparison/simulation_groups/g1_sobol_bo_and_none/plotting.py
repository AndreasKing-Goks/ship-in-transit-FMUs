import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

import matplotlib.pyplot as plt
from method_comparison.plotting.plot_run import plot_run, plot_run_time_series
from orchestrator.utils import plot_bo_results, view_bo_results_table

group = "g1_sobol_bo_and_none"
seed = 0

ax_results_path = (
    ROOT / "method_comparison" / "results" / group / f"ax_results_seed_{seed}.json"
)
if ax_results_path.is_file():
    view_bo_results_table(ax_results_path, save_csv=True)
    metrics_path = ax_results_path.with_name(f"{ax_results_path.stem}_metrics.csv")
    plot_bo_results(
        metrics_path, save=True, show=False,
        feasible_only=True, include_parallel=False,
    )
else:
    print(
        f"No saved Ax history for {group}, seed {seed}: {ax_results_path}\n"
        "Existing JSONL run records contain comparison scores, not the BO "
        "objective or Ax trial phases. Rerun with run_sobol_bo.py to save "
        "Ax history for these visualizations."
    )

plot_run(group, seed=seed, index=0)  # ship tracks and planned routes
# plot_run_time_series(group, seed=seed, index=0)  # time series plots
plt.show()