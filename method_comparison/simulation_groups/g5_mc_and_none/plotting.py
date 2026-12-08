"""Save objective and sample plots for every configured Group 5 seed."""

import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

from method_comparison.utils.config import HARDCODED_PARAMETERS
from orchestrator.utils import plot_bo_convergence, plot_bo_parameter_trajectories


def load_samples(path):
    """Convert saved MC scores and encounters to the shared plotting format."""
    with path.open(encoding="utf-8") as file:
        runs = [json.loads(line) for line in file if line.strip()]
    if not runs:
        raise ValueError(f"No saved simulations in {path}")
    rows = []
    ships = set(runs[0]["encounters"])
    if not ships:
        raise ValueError(f"No sampled encounters in {path}")
    for index, run in enumerate(runs):
        score, failure = run["score"], run["failure"]
        if (isinstance(score, bool) or not isinstance(score, (int, float))
                or not math.isfinite(score) or score > 0
                or failure not in (None, "collision", "navigation_failure")
                or (failure is not None and score != 0)):
            raise ValueError(f"Invalid score or failure in {path}, run {index}")
        if set(run["encounters"]) != ships:
            raise ValueError(f"Inconsistent encounter ships in {path}, run {index}")
        row = {
            "trial": index, "phase": "Monte Carlo", "feasible": True,
            "score": score, "objective": -score, "failure": failure,
        }
        for ship in sorted(ships):
            encounter = run["encounters"][ship]
            for key, name in (("relativeSpeed", "relative_speed"),
                              ("vectorTime", "vector_time"), ("beta", "beta")):
                value = encounter[key]
                if (isinstance(value, bool) or not isinstance(value, (int, float))
                        or not math.isfinite(value)):
                    raise ValueError(f"Invalid {ship}.{key} in {path}, run {index}")
                row[f"param_{ship.lower()}_{name}"] = value
        rows.append(row)
    return pd.DataFrame(rows)


def main():
    results_dir = ROOT / "method_comparison" / "results" / "g5_mc_and_none"
    paths = [results_dir / f"seed_{seed}.jsonl" for seed in HARDCODED_PARAMETERS["seeds"]]
    for path in paths:
        if not path.is_file():
            raise FileNotFoundError(f"Missing MC runs: {path}. Run run_mc.py before plotting.")
    for path in paths:
        df = load_samples(path)
        metrics_path = path.with_name(f"{path.stem}_metrics.csv")
        df.to_csv(metrics_path, index=False)
        param_cols = [col for col in df.columns if col.startswith("param_")]
        try:
            fig, ax = plt.subplots(figsize=(10, 6))
            plot_bo_convergence(df, ax)
            ax.set_xlabel("Simulation run index")
            ax.set_ylabel("Objective (= -score, lower = more dangerous)")
            ax.set_title(f"Monte Carlo objective per run and running minimum ({path.stem})")
            fig.tight_layout()
            fig.savefig(
                metrics_path.with_name(f"{metrics_path.stem}_convergence.png"),
                dpi=150, bbox_inches="tight",
            )
            samples = plot_bo_parameter_trajectories(df, param_cols, color_by_objective=True)
            samples.suptitle(f"Monte Carlo samples: parameter value per run ({path.stem})", y=1.0)
            for sample_ax in samples.axes[:len(param_cols)]:
                sample_ax.set_xlabel("Simulation run index")
            samples.savefig(
                metrics_path.with_name(f"{metrics_path.stem}_param_trajectories.png"),
                dpi=150, bbox_inches="tight",
            )
            print(f"Saved metrics CSV and 2 figures for {path.stem} in {results_dir}")
        finally:
            plt.close("all")


if __name__ == "__main__":
    main()
