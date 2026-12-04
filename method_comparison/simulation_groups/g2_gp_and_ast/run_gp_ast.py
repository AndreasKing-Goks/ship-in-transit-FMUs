"""
Group 2: observed-safe Group 1 scenarios, AST route disturbances.

Runs each observed-safe scenario once per seed and saves every run to
results/g2_gp_and_ast/seed_<seed>.jsonl.
"""

import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.config import HARDCODED_PARAMETERS
from method_comparison.utils.policies import ast_policy
from method_comparison.utils.profiling import profile_campaign
from method_comparison.utils.results import load_runs, load_safe_partition_cases, save_run
from method_comparison.utils.run_case import run_case
from method_comparison.utils.score import score_run

GROUP = "g2_gp_and_ast"
SEEDS = HARDCODED_PARAMETERS["seeds"]


def main():
    cases_by_seed = {seed: load_safe_partition_cases(seed) for seed in SEEDS}
    for seed in SEEDS:
        if load_runs(GROUP, seed):
            sys.exit(f"{GROUP} already has runs for seed {seed}. Remove the file to run it again.")

        cases = cases_by_seed[seed]
        failures = 0
        start = time.perf_counter()
        progress = {"runs": 0}
        with profile_campaign(GROUP, seed, progress):
            for index, case in enumerate(cases, 1):
                sim, disturbances = run_case(case, policy=ast_policy)
                score, failure = score_run(sim)
                save_run(GROUP, seed, case, sim, disturbances, score, failure)

                progress["runs"] += 1
                failures += failure is not None
                print(f"seed {seed}: {index}/{len(cases)} scenarios, {failures} failures, "
                      f"{time.perf_counter() - start:.0f} s")
        print(f"seed {seed}: {len(cases)} observed safe, {progress['runs']} simulated")


if __name__ == "__main__":
    main()
