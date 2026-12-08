"""Generate a Markdown summary of saved Group 1 campaigns and partitions."""

from collections import Counter
import json
import math
from pathlib import Path
import re
import statistics


ROOT = Path(__file__).resolve().parents[3]
RESULTS_DIR = ROOT / "method_comparison" / "results" / "g1_sobol_bo_and_none"
REPORT_NAME = "summary.md"
GROUP = "g1_sobol_bo_and_none"
FILE_PATTERNS = (
    r"ax_results_seed_(\d+)\.json",
    r"gp_observed_partition_seed_(\d+)\.json",
    r"campaign_profile_seed_(\d+)\.json",
    r"partition_profile_seed_(\d+)\.json",
    r"seed_(\d+)\.jsonl",
)
CATEGORIES = (
    "observed_safe_low_uncertainty",
    "observed_safe_high_uncertainty",
    "observed_critical_low_uncertainty",
    "observed_critical_high_uncertainty",
)


def _read_json(path):
    with path.open(encoding="utf-8") as file:
        return json.load(file)


def _profile(path, seed, task):
    data = _read_json(path)
    if (data["group"] != GROUP or data["seed"] != seed or data["task"] != task
            or data["status"] != "completed"):
        raise ValueError(f"Invalid or incomplete {task} profile: {path}")
    elapsed = data["elapsed_seconds"]
    if not isinstance(elapsed, (int, float)) or not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError(f"Invalid elapsed time: {path}")
    if not isinstance(data["profiling_enabled"], bool):
        raise ValueError(f"Invalid profiling setting: {path}")
    return data


def load_seed(results_dir, seed):
    """Load and cross-check one seed's campaign, partition and profiles."""
    history = _read_json(results_dir / f"ax_results_seed_{seed}.json")["history"]
    partition = _read_json(results_dir / f"gp_observed_partition_seed_{seed}.json")
    meta = partition["metadata"]
    campaign = _profile(results_dir / f"campaign_profile_seed_{seed}.json", seed, "campaign")
    partition_profile = _profile(
        results_dir / f"partition_profile_seed_{seed}.json", seed, "partition"
    )
    with (results_dir / f"seed_{seed}.jsonl").open(encoding="utf-8") as file:
        runs = [json.loads(line) for line in file if line.strip()]

    evaluated = [
        trial for trial in history
        if trial["trial_status"] == "COMPLETED"
        and not trial["metrics"].get("infeasible")
        and "error" not in trial["metrics"]
    ]
    candidates = partition["candidates"]
    if (meta["seed"] != seed or meta["source"] != "completed_group1_scenarios"
            or not evaluated or len(evaluated) != len(candidates)
            or len(evaluated) != len(runs)
            or meta["evaluated_trials"] != len(evaluated)
            or campaign["completed_simulations"] != len(evaluated)):
        raise ValueError(f"Campaign, runs and partition counts do not match for seed {seed}")

    threshold = meta["uncertainty_std_threshold"]
    distance = meta["min_distance_m"]
    percentile = meta["uncertainty_percentile"]
    if (not all(math.isfinite(x) for x in (threshold, distance, percentile))
            or threshold < 0 or distance <= 0 or not 0 < percentile < 100):
        raise ValueError(f"Invalid partition thresholds for seed {seed}")
    counts = Counter()
    for trial, candidate, run in zip(evaluated, candidates, runs):
        metrics = trial["metrics"]
        std = candidate["objective_std"]
        failure = any(metrics[key] for key in (
            "own_ship_collision", "own_ship_grounding", "own_ship_navigation_failure"
        ))
        safe = metrics["min_dist"] > distance and not failure
        category = f"observed_{'safe' if safe else 'critical'}_{'low' if std <= threshold else 'high'}_uncertainty"
        if (not math.isfinite(std) or std < 0
                or candidate["trial_index"] != trial["trial_index"]
                or candidate["parameters"] != trial["parameters"]
                or candidate["observed_min_distance_m"] != metrics["min_dist"]
                or candidate["observed_own_ship_failure"] != failure
                or candidate["case"]["encounters"] != run["encounters"]
                or candidate["case"]["spawn_requests"] != run["spawn_requests"]
                or candidate["category"] != category):
            raise ValueError(f"Partition or run does not match trial {trial['trial_index']} for seed {seed}")
        counts[category] += 1
    if counts != Counter(meta["category_counts"]):
        raise ValueError(f"Partition category counts do not match for seed {seed}")

    return {
        "seed": seed,
        "runs": len(evaluated),
        "counts": counts,
        "collisions": sum(run["failure"] == "collision" for run in runs),
        "failed_attempts": len(history) - len(evaluated),
        "threshold": threshold,
        "distance": distance,
        "percentile": percentile,
        "campaign": campaign,
        "partition_profile": partition_profile,
    }


def _mean(values):
    return statistics.mean(values)


def _mean_and_sd(values):
    if len(values) == 1:
        return f"{values[0]:.1f} (one seed; SD unavailable)"
    return f"{_mean(values):.1f} +/- {statistics.stdev(values):.1f}"


def build_report(results_dir):
    """Summarize every seed present; reject missing or inconsistent inputs."""
    seeds = set()
    for path in results_dir.iterdir():
        for pattern in FILE_PATTERNS:
            match = re.fullmatch(pattern, path.name)
            if match:
                seeds.add(int(match.group(1)))
                break
    if not seeds:
        raise ValueError(f"No Group 1 campaign results found in {results_dir}")
    rows = [load_seed(results_dir, seed) for seed in sorted(seeds)]
    total_runs = sum(row["runs"] for row in rows)
    totals = Counter()
    for row in rows:
        totals.update(row["counts"])
    safe = totals[CATEGORIES[0]] + totals[CATEGORIES[1]]
    critical = totals[CATEGORIES[2]] + totals[CATEGORIES[3]]
    collisions = sum(row["collisions"] for row in rows)
    elapsed = sum(row["campaign"]["elapsed_seconds"] for row in rows)
    critical_per_seed = [row["counts"][CATEGORIES[2]] + row["counts"][CATEGORIES[3]]
                         for row in rows]
    safe_per_seed = [row["counts"][CATEGORIES[0]] + row["counts"][CATEGORIES[1]]
                     for row in rows]
    lines = [
        "# Group 1 experiment summary",
        "",
        f"Seeds: {', '.join(str(row['seed']) for row in rows)}. "
        f"Completed simulations: **{total_runs}**.",
        "",
        f"- Critical cases: **{critical} / {total_runs} ({100 * critical / total_runs:.2f}%)**; "
        f"per seed: **{_mean_and_sd(critical_per_seed)}**.",
        f"- Safe cases: **{safe} / {total_runs} ({100 * safe / total_runs:.2f}%)**; "
        f"per seed: **{_mean_and_sd(safe_per_seed)}**.",
        f"- Recorded own-ship collision failures: **{collisions} / {total_runs} "
        f"({100 * collisions / total_runs:.2f}%)**.",
        f"- Failed or excluded trial attempts: **{sum(row['failed_attempts'] for row in rows)}** "
        "(not included in case counts).",
        "",
        "## Case classes by seed",
        "",
        "| Seed | Simulations | Safe low | Safe high | Critical low | Critical high | "
        "Distance cutoff (m) | Uncertainty percentile | GP std threshold |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        counts = row["counts"]
        lines.append(
            f"| {row['seed']} | {row['runs']} | "
            + " | ".join(str(counts[key]) for key in CATEGORIES)
            + f" | {row['distance']:.2f} | {row['percentile']:.1f} | {row['threshold']:.3f} |"
        )
    lines.extend([
        "| **Mean** | " + f"**{_mean([r['runs'] for r in rows]):.1f}** | "
        + " | ".join(f"**{_mean([r['counts'][key] for r in rows]):.1f}**" for key in CATEGORIES)
        + " | - | - | - |",
        "",
        "Safe means observed minimum distance greater than the seed's cutoff and no "
        "own-ship collision, grounding, or navigation failure; all other cases are critical. "
        "Low uncertainty means GP standard deviation at or below the listed percentile "
        "threshold for that seed; ties can change the high-uncertainty count.",
        "",
        "## Computational time",
        "",
        "| Seed | Campaign (min) | Campaign / simulation (s) | Partition (s) | "
        "Campaign profiling | Partition profiling |",
        "|---:|---:|---:|---:|:---:|:---:|",
    ])
    for row in rows:
        campaign, part = row["campaign"], row["partition_profile"]
        lines.append(
            f"| {row['seed']} | {campaign['elapsed_seconds'] / 60:.2f} | "
            f"{campaign['elapsed_seconds'] / row['runs']:.2f} | {part['elapsed_seconds']:.2f} | "
            f"{'on' if campaign['profiling_enabled'] else 'off'} | "
            f"{'on' if part['profiling_enabled'] else 'off'} |"
        )
    lines.extend([
        f"| **Mean per seed** | **{_mean([r['campaign']['elapsed_seconds'] / 60 for r in rows]):.2f}** | "
        f"**{_mean([r['campaign']['elapsed_seconds'] / r['runs'] for r in rows]):.2f}** | "
        f"**{_mean([r['partition_profile']['elapsed_seconds'] for r in rows]):.2f}** | - | - |",
        "",
        f"Pooled campaign time per simulation: **{elapsed / total_runs:.2f} s**. "
        + (f"Pooled campaign time per critical case: **{elapsed / critical:.2f} s**."
           if critical else "Pooled time per critical case is unavailable (no critical cases)."),
        "",
        "Campaign wall time includes optimization, rejected attempts, final model fitting and saving; "
        "it is not pure simulation time. Partitioning time is separate. Profiling adds overhead. "
        "Shared imports, process startup and shutdown are excluded.",
        "",
        "GP predictions are in-sample, and infeasibility penalties can affect them. "
        "These classes describe the sampled campaigns, not the entire search space. "
        "The +/- values are sample standard deviations across seeds.",
        "",
    ])
    return "\n".join(lines)


def main():
    report = build_report(RESULTS_DIR)
    output = RESULTS_DIR / REPORT_NAME
    output.write_text(report, encoding="utf-8")
    print(f"Saved Group 1 report: {output}")


if __name__ == "__main__":
    main()
