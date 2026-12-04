"""
Group 3: random starting encounters, AST route disturbances.

Runs BUDGET cases per seed and saves every run to
results/g3_random_and_ast/seed_<seed>.jsonl.
"""

import logging
import random
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.case_sampler import sample_case
from method_comparison.utils.config import HARDCODED_PARAMETERS
from method_comparison.utils.policies import ast_policy
from method_comparison.utils.profiling import profile_campaign
from method_comparison.utils.results import load_runs, save_run
from method_comparison.utils.run_case import run_case
from method_comparison.utils.score import score_run

GROUP = "g3_random_and_ast"
SEEDS = HARDCODED_PARAMETERS["seeds"]
BUDGET = HARDCODED_PARAMETERS["budget"]

logging.getLogger("trafficgen").setLevel(logging.WARNING)

for seed in SEEDS:
    if load_runs(GROUP, seed):
        sys.exit(f"{GROUP} already has runs for seed {seed}. Remove the file to run it again.")

    failures = 0
    start = time.perf_counter()
    progress = {"runs": 0}

    with profile_campaign(GROUP, seed, progress):
        rng = random.Random(seed)
        for run in range(BUDGET):
            case = sample_case(rng)
            sim, disturbances = run_case(case, policy=ast_policy)
            score, failure = score_run(sim)
            save_run(GROUP, seed, case, sim, disturbances, score, failure)

            progress["runs"] += 1
            failures += failure is not None
            print(f"seed {seed}: {run + 1}/{BUDGET} runs, {failures} failures, "
                  f"{time.perf_counter() - start:.0f} s")
