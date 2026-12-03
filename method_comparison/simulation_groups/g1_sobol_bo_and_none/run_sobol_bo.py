"""
Group 1: starting encounters from Sobol, then BO, no route disturbances.

Defaults to 8 cases (4 Sobol + 4 BO) for seed 0, saved under
results/g1_sobol_bo_and_none_quick. Use --full for the configured campaign.
Saves run records, trial history, and reloadable Ax state per seed.
"""

import argparse
import logging
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

if hasattr(os, "add_dll_directory"):
    DLL_DIRECTORY = Path(sys.prefix) / "Lib" / "site-packages" / "libcosimpy" / "libcosimc"
    _DLL_DIRECTORY_COOKIE = os.add_dll_directory(str(DLL_DIRECTORY))

from orchestrator.bo_core import (
    build_parameter_space_trafficgen,
    compute_trial_metrics,
    run_ax_optimization,
    save_results,
)
from method_comparison.utils.case_sampler import (
    ENCOUNTER_SETTINGS_PATH,
    ENCOUNTER_TYPES,
    build_case,
)
from method_comparison.utils.config import HARDCODED_PARAMETERS, TARGET_SHIP_IDS
from method_comparison.utils.results import load_runs, save_run
from method_comparison.utils.run_case import run_case
from method_comparison.utils.score import score_run

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--full", action="store_true", help="Use configured budget and all seeds.")
args = parser.parse_args()

GROUP = "g1_sobol_bo_and_none" if args.full else "g1_sobol_bo_and_none_quick"
BO_RESULTS_DIR = ROOT / "method_comparison" / "results" / GROUP
SEEDS = HARDCODED_PARAMETERS["seeds"] if args.full else [0]
BUDGET = HARDCODED_PARAMETERS["budget"] if args.full else 8
NUM_SOBOL_TRIALS = min(50, BUDGET) if args.full else 4
ENCOUNTERS = [
    {"id": ship_id, "encounter_type": ENCOUNTER_TYPES[ship_id]}
    for ship_id in TARGET_SHIP_IDS
]
PARAMETER_SPACE = build_parameter_space_trafficgen(
    ENCOUNTERS,
    ENCOUNTER_SETTINGS_PATH,
    beta_margin=HARDCODED_PARAMETERS["beta_margin"],
    vector_time_bounds=HARDCODED_PARAMETERS["vector_time_bounds"],
)

logging.getLogger("trafficgen").setLevel(logging.WARNING)


def _encounters_from_parameters(parameters):
    """Translate Ax parameter names into the case_sampler encounter shape."""
    encounters = {}
    for ship_id in TARGET_SHIP_IDS:
        prefix = ship_id.lower()
        encounters[ship_id] = {
            "beta": float(parameters[f"{prefix}_beta"]),
            "relativeSpeed": float(parameters[f"{prefix}_relative_speed"]),
            "vectorTime": float(parameters[f"{prefix}_vector_time"]),
        }
    return encounters


def _evaluate_trial(parameters, seed, progress):
    """Run one feasible BO trial and save its method-comparison record."""
    case = build_case(_encounters_from_parameters(parameters))
    sim, disturbances = run_case(case)

    bo_metrics = compute_trial_metrics(sim, num_target_ships=len(TARGET_SHIP_IDS))
    score, failure = score_run(sim)
    save_run(GROUP, seed, case, sim, disturbances, score, failure)

    progress["runs"] += 1
    progress["failures"] += failure is not None
    print(f"seed {seed}: {progress['runs']}/{BUDGET} runs, {progress['failures']} failures")

    return {"objective": (bo_metrics["objective"], None)}, bo_metrics


for seed in SEEDS:
    state_path = BO_RESULTS_DIR / f"ax_state_seed_{seed}.json"
    if state_path.exists():
        sys.exit(f"Ax state already exists for seed {seed}: {state_path}")
    if load_runs(GROUP, seed):
        sys.exit(f"{GROUP} already has runs for seed {seed}. Remove the file to run it again.")

    progress = {"runs": 0, "failures": 0}

    def evaluate_trial(parameters):
        return _evaluate_trial(parameters, seed, progress)

    ax_client, best_parameters, history = run_ax_optimization(
        experiment_name=f"{GROUP}_seed_{seed}",
        parameter_space=PARAMETER_SPACE,
        evaluate_fn=evaluate_trial,
        total_trials=BUDGET,
        num_sobol_trials=NUM_SOBOL_TRIALS,
        random_seed=seed,
    )

    BO_RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    save_results(
        ax_client,
        best_parameters,
        history,
        BO_RESULTS_DIR / f"ax_results_seed_{seed}.json",
    )

    if progress["runs"] != BUDGET:
        raise RuntimeError(
            f"{GROUP} seed {seed}: expected {BUDGET} saved runs, "
            f"but the optimizer completed {progress['runs']}"
        )

    ax_client.fit_model()
    ax_client.save_to_json_file(filepath=str(state_path))
    print(f"Saved final Ax state: {state_path}")
