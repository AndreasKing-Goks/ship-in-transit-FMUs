"""Generate a Markdown summary from saved Group 5 Monte Carlo campaigns."""

from collections import Counter
import json
import math
from pathlib import Path
import re
import statistics
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.config import HARDCODED_PARAMETERS, SIMULATION_CONFIG

GROUP = "g5_mc_and_none"
RESULTS_DIR = ROOT / "method_comparison" / "results" / GROUP
REPORT_NAME = "summary.md"


def load_seed(results_dir, seed, score_cutoff):
    """Validate a completed campaign and classify its saved scores."""
    profile_path = results_dir / f"campaign_profile_seed_{seed}.json"
    with profile_path.open(encoding="utf-8") as file:
        profile = json.load(file)
    if (profile["group"] != GROUP or profile["seed"] != seed
            or profile["task"] != "campaign" or profile["status"] != "completed"):
        raise ValueError(f"Invalid or incomplete campaign profile: {profile_path}")
    elapsed = profile["elapsed_seconds"]
    if (isinstance(elapsed, bool) or not isinstance(elapsed, (int, float))
            or not math.isfinite(elapsed) or elapsed < 0
            or not isinstance(profile["profiling_enabled"], bool)):
        raise ValueError(f"Invalid timing or profiling setting: {profile_path}")
    runs_path = results_dir / f"seed_{seed}.jsonl"
    with runs_path.open(encoding="utf-8") as file:
        runs = [json.loads(line) for line in file if line.strip()]
    if not runs or len(runs) != profile["completed_simulations"]:
        raise ValueError(f"Saved simulation count does not match profile for seed {seed}")
    counts = Counter()
    for index, run in enumerate(runs):
        score, failure = run["score"], run["failure"]
        if (isinstance(score, bool) or not isinstance(score, (int, float))
                or not math.isfinite(score) or score > 0
                or failure not in (None, "collision", "navigation_failure")
                or (failure is not None and score != 0)):
            raise ValueError(f"Invalid score or failure in seed {seed}, run {index}")
        counts["safe" if failure is None and score < score_cutoff else "critical"] += 1
        if failure is not None:
            counts[failure] += 1
    return {"seed": seed, "runs": len(runs), "counts": counts, "profile": profile}


def _mean_and_sd(values):
    if len(values) == 1:
        return f"{values[0]:.1f} (one seed; SD unavailable)"
    return f"{statistics.mean(values):.1f} +/- {statistics.stdev(values):.1f}"


def build_report(results_dir, min_distance, collision_radius):
    """Summarize every saved seed using the supplied scoring assumptions."""
    if (not math.isfinite(min_distance) or not math.isfinite(collision_radius)
            or collision_radius <= 0 or min_distance <= collision_radius):
        raise ValueError("Distance cutoff must exceed the finite positive collision radius")
    score_cutoff = -math.log1p(min_distance - collision_radius)
    seeds = set()
    for path in results_dir.iterdir():
        match = re.fullmatch(r"(?:campaign_profile_seed_(\d+)\.json|seed_(\d+)\.jsonl)", path.name)
        if match:
            seeds.add(int(match.group(1) or match.group(2)))
    if not seeds:
        raise ValueError(f"No Group 5 campaign results found in {results_dir}")
    rows = [load_seed(results_dir, seed, score_cutoff) for seed in sorted(seeds)]
    total_runs = sum(row["runs"] for row in rows)
    totals = Counter()
    for row in rows:
        totals.update(row["counts"])
    elapsed = sum(row["profile"]["elapsed_seconds"] for row in rows)
    lines = [
        "# Group 5 Monte Carlo experiment summary",
        "",
        f"Seeds: {', '.join(str(row['seed']) for row in rows)}. "
        f"Completed simulations: **{total_runs}**.",
        "",
    ]
    for name in ("critical", "safe"):
        count = totals[name]
        values = [row["counts"][name] for row in rows]
        lines.append(
            f"- {name.capitalize()} cases: **{count} / {total_runs} "
            f"({100 * count / total_runs:.2f}%)**; per seed: **{_mean_and_sd(values)}**."
        )
    for name, label in (("collision", "collision"), ("navigation_failure", "navigation")):
        count = totals[name]
        lines.append(
            f"- Recorded own-ship {label} failures: **{count} / {total_runs} "
            f"({100 * count / total_runs:.2f}%)**."
        )
    lines.extend([
        "",
        "## Case classes by seed",
        "",
        "| Seed | Simulations | Safe | Critical | Critical (%) | Collisions | Navigation failures |",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for row in rows:
        counts = row["counts"]
        lines.append(
            f"| {row['seed']} | {row['runs']} | {counts['safe']} | {counts['critical']} | "
            f"{100 * counts['critical'] / row['runs']:.2f} | {counts['collision']} | "
            f"{counts['navigation_failure']} |"
        )
    lines.extend([
        "| **Mean** | " + f"**{statistics.mean([r['runs'] for r in rows]):.1f}** | "
        + " | ".join(f"**{statistics.mean([r['counts'][key] for r in rows]):.1f}**"
                     for key in ("safe", "critical"))
        + f" | **{statistics.mean([100 * r['counts']['critical'] / r['runs'] for r in rows]):.2f}** | "
        + " | ".join(f"**{statistics.mean([r['counts'][key] for r in rows]):.1f}**"
                     for key in ("collision", "navigation_failure")) + " |",
        "",
        "## Classification assumptions",
        "",
        f"Distance cutoff: **{min_distance:g} m**. Assumed campaign collision radius: "
        f"**{collision_radius:g} m**, taken from the current simulation configuration.",
        "",
        "Saved non-failure scores use `score = -ln(1 + d_min - R)`. A case is "
        f"safe when no failure is recorded and `score < {score_cutoff:.12g}` "
        "(equivalent to minimum distance strictly above the cutoff); equality is critical. "
        "Recorded collisions and navigation failures are always critical.",
        "",
        "**Comparability limitation:** Group 5 does not save raw minimum distances, "
        "grounding flags or the campaign collision radius. This classification assumes "
        "the current radius matches the campaign and cannot apply Group 1's additional "
        "grounding check. Do not interpret these counts as fully equivalent if grounding "
        "occurred or the radius changed. No simulations are replayed.",
        "",
        "## Computational time",
        "",
        "| Seed | Campaign (min) | Campaign / simulation (s) | Profiling |",
        "|---:|---:|---:|:---:|",
    ])
    for row in rows:
        profile = row["profile"]
        lines.append(
            f"| {row['seed']} | {profile['elapsed_seconds'] / 60:.2f} | "
            f"{profile['elapsed_seconds'] / row['runs']:.2f} | "
            f"{'on' if profile['profiling_enabled'] else 'off'} |"
        )
    lines.extend([
        f"| **Mean per seed** | **{statistics.mean([r['profile']['elapsed_seconds'] / 60 for r in rows]):.2f}** | "
        f"**{statistics.mean([r['profile']['elapsed_seconds'] / r['runs'] for r in rows]):.2f}** | - |",
        "",
        f"Pooled campaign time per simulation: **{elapsed / total_runs:.2f} s**. "
        + (f"Pooled campaign time per critical case: **{elapsed / totals['critical']:.2f} s**."
           if totals["critical"] else "Pooled time per critical case is unavailable (no critical cases)."),
        "",
        "Campaign wall time includes case sampling, traffic generation, simulation, scoring "
        "and saving, not just simulation execution. Profiling adds overhead. Shared imports, "
        "process startup and shutdown are excluded. Compare campaigns with the same profiling setting.",
        "",
        "The +/- values are sample standard deviations across seeds. "
        "Failure counts identify the first recorded failure mode per run.",
        "",
    ])
    return "\n".join(lines)


def main():
    radius = SIMULATION_CONFIG["ships"][0]["fmu_params"]["COLAV"]["collision_zone_radius"]
    report = build_report(RESULTS_DIR, HARDCODED_PARAMETERS["partition_min_distance"], radius)
    output = RESULTS_DIR / REPORT_NAME
    output.write_text(report, encoding="utf-8")
    print(f"Saved Group 5 report: {output}")


if __name__ == "__main__":
    main()
