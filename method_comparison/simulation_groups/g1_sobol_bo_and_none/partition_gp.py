"""Predict and partition Sobol candidates using a saved Group 1 Ax campaign.

No traffic generation or FMU simulations are performed. Defaults to quick-run
outputs; use --full for full campaigns, or --results-dir for another directory.
"""

import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import warnings

import numpy as np
import torch
from ax.core.observation import ObservationFeatures
from ax.core.parameter import ParameterType, RangeParameter
from ax.service.ax_client import AxClient

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.config import HARDCODED_PARAMETERS


def sobol_candidates(ax_client, budget, seed):
    """Draw float-range candidates using the saved experiment's bounds."""
    if not isinstance(budget, int) or budget <= 0 or budget & (budget - 1):
        raise ValueError("Sobol prediction budget must be a positive power of two")
    parameters = list(ax_client.experiment.search_space.parameters.values())
    if not parameters or any(
        not isinstance(parameter, RangeParameter)
        or parameter.parameter_type != ParameterType.FLOAT
        or parameter.log_scale
        for parameter in parameters
    ):
        raise ValueError("Partitioning requires non-logarithmic float range parameters")
    if ax_client.experiment.search_space.parameter_constraints:
        raise ValueError("Constrained search spaces are not supported by this sampler")
    samples = torch.quasirandom.SobolEngine(
        dimension=len(parameters), scramble=True, seed=seed,
    ).draw(budget, dtype=torch.double).numpy()
    lower = np.array([parameter.lower for parameter in parameters])
    upper = np.array([parameter.upper for parameter in parameters])
    samples = lower + samples * (upper - lower)
    return [
        {parameter.name: float(value) for parameter, value in zip(parameters, row)}
        for row in samples
    ]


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


def classify_candidates(candidates, means, variances, min_distance, percentile, collision_radius):
    """Classify objective means and latent GP uncertainty in objective units."""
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
    if (not candidates or means.shape != (len(candidates),)
            or variances.shape != means.shape
            or not np.all(np.isfinite(means))
            or not np.all(np.isfinite(variances)) or np.any(variances < 0)):
        raise ValueError("Each candidate requires a finite mean and nonnegative variance")
    objective_threshold = float(np.log1p(min_distance - collision_radius))
    stds = np.sqrt(variances)
    uncertainty_threshold = float(np.percentile(stds, percentile))
    records = []
    for parameters, mean, variance, std in zip(candidates, means, variances, stds):
        safety = "safe" if mean > objective_threshold else "critical"
        uncertainty = "low" if std <= uncertainty_threshold else "high"
        records.append({
            "parameters": parameters,
            "objective_mean": float(mean),
            "objective_variance": float(variance),
            "objective_std": float(std),
            "category": f"predicted_{safety}_{uncertainty}_uncertainty",
        })
    return records, objective_threshold, uncertainty_threshold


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
            "measurements. Predicted-safe candidates still require trafficgen validation.",
            stacklevel=2,
        )
    client = AxClient.load_from_json_file(filepath=str(state_path))
    budget = HARDCODED_PARAMETERS["partition_sobol_budget"]
    candidates = sobol_candidates(client, budget, seed)
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(seed)
        means, variances = predict_candidates(client, candidates)
    min_distance = HARDCODED_PARAMETERS["partition_min_distance"]
    percentile = HARDCODED_PARAMETERS["partition_uncertainty_percentile"]
    records, objective_threshold, uncertainty_threshold = classify_candidates(
        candidates, means, variances, min_distance, percentile, collision_radius,
    )
    counts = dict(Counter(record["category"] for record in records))
    payload = {
        "metadata": {
            "ax_state": state_path.name,
            "objective_version": "minimum_distance_v1",
            "seed": seed,
            "sobol_budget": budget,
            "evaluated_trials": len(evaluated),
            "penalized_trials": penalized_count,
            "min_distance_m": min_distance,
            "collision_radius_m": collision_radius,
            "objective_threshold": objective_threshold,
            "uncertainty_percentile": percentile,
            "uncertainty_std_threshold": uncertainty_threshold,
            "safe_rule": "objective_mean > objective_threshold",
            "low_uncertainty_rule": "objective_std <= uncertainty_std_threshold",
            "trafficgen_validated": False,
            "category_counts": counts,
        },
        "candidates": records,
    }
    output_path = results_dir / f"gp_partition_seed_{seed}.json"
    with output_path.open("w", encoding="utf-8") as file:
        json.dump(payload, file, indent=2, allow_nan=False)
    print(f"Saved {budget} GP predictions (no simulations): {output_path}")
    print(f"Category counts: {counts}")
    return output_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="Use full-campaign outputs and seeds.")
    parser.add_argument("--seeds", nargs="+", type=int, help="Override the campaign seeds to partition.")
    parser.add_argument("--results-dir", type=Path, help="Override the input/output directory.")
    args = parser.parse_args()
    group = "g1_sobol_bo_and_none" if args.full else "g1_sobol_bo_and_none_quick"
    results_dir = args.results_dir or ROOT / "method_comparison" / "results" / group
    seeds = args.seeds if args.seeds is not None else (
        HARDCODED_PARAMETERS["seeds"] if args.full else [0]
    )
    for seed in seeds:
        partition_campaign(results_dir, seed)


if __name__ == "__main__":
    main()
