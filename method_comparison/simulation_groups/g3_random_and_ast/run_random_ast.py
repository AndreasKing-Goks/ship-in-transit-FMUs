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
from method_comparison.utils.results import load_runs, save_run
from method_comparison.utils.run_case import run_case
from method_comparison.utils.score import score_run

GROUP = "g3_random_and_ast"
SEEDS = [0]
BUDGET = 200

logging.getLogger("trafficgen").setLevel(logging.WARNING)


def ast_policy(sim, ship_ids):
    # The trained AST model. Returns {ship_id: (scope_angle_deg, scope_length_m)}
    # for every ship in ship_ids.
    raise NotImplementedError("Add the AST policy")


for seed in SEEDS:
    if load_runs(GROUP, seed):
        sys.exit(f"{GROUP} already has runs for seed {seed}. Remove the file to run it again.")

    rng = random.Random(seed)
    failures = 0
    start = time.perf_counter()

    for run in range(BUDGET):
        case = sample_case(rng)
        sim, disturbances = run_case(case, policy=ast_policy)
        score, failure = score_run(sim)
        save_run(GROUP, seed, case, sim, disturbances, score, failure)

        failures += failure is not None
        print(f"seed {seed}: {run + 1}/{BUDGET} runs, {failures} failures, "
              f"{time.perf_counter() - start:.0f} s")
