"""Partition completed Group 1 scenarios by observed safety and GP uncertainty.

Uses the configured seeds. No traffic generation or FMU simulations are performed.
"""

from collections import Counter
import json
from pathlib import Path
import sys
import warnings

import numpy as np
import torch
from ax.core.observation import ObservationFeatures
from ax.service.ax_client import AxClient

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.config import HARDCODED_PARAMETERS
from method_comparison.utils.case_sampler import encounters_from_parameters
from method_comparison.utils.profiling import profile_campaign


def predict_candidates(ax_client, candidates):
    """Fit once to all saved observations and predict in bounded batches."""
    ax_client.fit_model()
    adapter = ax_client.generation_strategy.adapter
    if adapter is None:
        raise ValueError("Saved campaign did not produce a predictive GP adapter")
    means = []
    variances = []
    for start in range(0, len(candidates), 256):
        mean, covariance = adapter.predict(
            observation_features=[
                ObservationFeatures(parameters=parameters)
                for parameters in candidates[start:start + 256]
            ],
            use_posterior_predictive=False,
        )
        means.extend(mean["objective"])
        variances.extend(covariance["objective"]["objective"])
    return np.asarray(means, dtype=float), np.asarray(variances, dtype=float)


def classify_candidates(trials, cases, means, variances, min_distance, percentile, collision_radius):
    """Classify measured outcomes and latent GP uncertainty."""
    if not np.isfinite(collision_radius) or collision_radius <= 0:
        raise ValueError("Campaign collision radius must be finite and positive")
    if not np.isfinite(min_distance) or min_distance <= collision_radius:
        raise ValueError(
            "Partition minimum distance must be finite and greater than the campaign collision radius"
        )
    if not np.isfinite(percentile) or not 0 < percentile < 100:
        raise ValueError("Uncertainty percentile must be between 0 and 100")
    means = np.asarray(means, dtype=float)
    variances = np.asarray(variances, dtype=float)
    if (not trials or len(cases) != len(trials) or means.shape != (len(trials),)
            or variances.shape != means.shape
            or not np.all(np.isfinite(means))
            or not np.all(np.isfinite(variances)) or np.any(variances < 0)):
        raise ValueError("Each candidate requires a finite mean and nonnegative variance")
    stds = np.sqrt(variances)
    uncertainty_threshold = float(np.percentile(stds, percentile))
    records = []
    for trial, case, mean, variance, std in zip(trials, cases, means, variances, stds):
        metrics = trial["metrics"]
        distance = metrics["min_dist"]
        failure_keys = ("own_ship_collision", "own_ship_grounding", "own_ship_navigation_failure")
        if not np.isfinite(distance) or distance < 0 or any(
            not isinstance(metrics[key], bool) for key in failure_keys
        ):
            raise ValueError(f"Invalid observed safety metrics for trial {trial['trial_index']}")
        safe = distance > min_distance and not any(metrics[key] for key in failure_keys)
        safety = "safe" if safe else "critical"
        uncertainty = "low" if std <= uncertainty_threshold else "high"
        records.append({
            "trial_index": trial["trial_index"],
            "parameters": trial["parameters"],
            "observed_min_distance_m": distance,
            "observed_own_ship_failure": any(metrics[key] for key in failure_keys),
            "case": {"encounters": case["encounters"], "spawn_requests": case["spawn_requests"]},
            "objective_mean": float(mean),
            "objective_variance": float(variance),
            "objective_std": float(std),
            "category": f"observed_{safety}_{uncertainty}_uncertainty",
        })
    return records, uncertainty_threshold


def partition_campaign(results_dir, seed):
    state_path = results_dir / f"ax_state_seed_{seed}.json"
    history_path = results_dir / f"ax_results_seed_{seed}.json"
    history = json.loads(history_path.read_text(encoding="utf-8"))["history"]
    evaluated = [
        item for item in history
        if item["trial_status"] == "COMPLETED"
        and not item["metrics"].get("infeasible")
        and "error" not in item["metrics"]
    ]
    if not evaluated or any(
        item["metrics"].get("objective_version") != "minimum_distance_v1"
        for item in evaluated
    ):
        raise ValueError("Partitioning requires a campaign using minimum_distance_v1")
    radii = np.asarray([
        item["metrics"].get("collision_radius_m") for item in evaluated
    ], dtype=float)
    if not np.all(np.isfinite(radii)) or np.any(radii <= 0) or np.any(radii != radii[0]):
        raise ValueError(
            "Campaign must record the same finite positive collision_radius_m for all "
            "evaluated trials. Rerun campaigns that lack this metadata."
        )
    collision_radius = float(radii[0])
    penalized_count = sum(bool(item["metrics"].get("infeasible")) for item in history)
    if penalized_count:
        warnings.warn(
            f"The GP includes {penalized_count} infeasibility penalties, not safety "
            "measurements and can affect GP predictions and uncertainty.",
            stacklevel=2,
        )
    runs_path = results_dir / f"seed_{seed}.jsonl"
    with runs_path.open(encoding="utf-8") as file:
        cases = [json.loads(line) for line in file if line.strip()]
    if len(cases) != len(evaluated):
        raise ValueError("Saved Group 1 run count does not match completed trial count")
    for trial, case in zip(evaluated, cases):
        if case["encounters"] != encounters_from_parameters(trial["parameters"]):
            raise ValueError(f"Saved encounter does not match trial {trial['trial_index']}")
        if not case.get("spawn_requests"):
            raise ValueError(f"Missing spawn requests for trial {trial['trial_index']}")
    client = AxClient.load_from_json_file(filepath=str(state_path))
    candidates = [trial["parameters"] for trial in evaluated]
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(seed)
        means, variances = predict_candidates(client, candidates)
    min_distance = HARDCODED_PARAMETERS["partition_min_distance"]
    percentile = HARDCODED_PARAMETERS["partition_uncertainty_percentile"]
    records, uncertainty_threshold = classify_candidates(
        evaluated, cases, means, variances, min_distance, percentile, collision_radius,
    )
    counts = dict(Counter(record["category"] for record in records))
    payload = {
        "metadata": {
            "ax_state": state_path.name,
            "objective_version": "minimum_distance_v1",
            "source": "completed_group1_scenarios",
            "seed": seed,
            "evaluated_trials": len(evaluated),
            "penalized_trials": penalized_count,
            "min_distance_m": min_distance,
            "collision_radius_m": collision_radius,
            "uncertainty_percentile": percentile,
            "uncertainty_std_threshold": uncertainty_threshold,
            "safe_rule": "min_dist > min_distance_m and no own-ship failure",
            "low_uncertainty_rule": "objective_std <= uncertainty_std_threshold",
            "trafficgen_validated": True,
            "category_counts": counts,
        },
        "candidates": records,
    }
    output_path = results_dir / f"gp_observed_partition_seed_{seed}.json"
    with output_path.open("w", encoding="utf-8") as file:
        json.dump(payload, file, indent=2, allow_nan=False)
    print(f"Saved {len(records)} observed scenarios with GP uncertainty (no simulations): {output_path}")
    print(f"Category counts: {counts}")
    return output_path


def main():
    results_dir = ROOT / "method_comparison" / "results" / "g1_sobol_bo_and_none"
    for seed in HARDCODED_PARAMETERS["seeds"]:
        with profile_campaign("g1_sobol_bo_and_none", seed, name="partition"):
            partition_campaign(results_dir, seed)


if __name__ == "__main__":
    main()
