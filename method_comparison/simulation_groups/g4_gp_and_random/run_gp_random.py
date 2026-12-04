"""
Group 4: starting encounters from the group 1 GP regions, random route disturbances.

Runs BUDGET cases per seed and saves every run to
results/g4_gp_and_random/seed_<seed>.jsonl.
"""

import logging
import random
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.case_sampler import CaseNotGenerated, build_case
from method_comparison.utils.config import HARDCODED_PARAMETERS
from method_comparison.utils.policies import make_random_policy
from method_comparison.utils.profiling import profile_campaign
from method_comparison.utils.results import load_runs, save_run
from method_comparison.utils.run_case import run_case
from method_comparison.utils.score import score_run

GROUP = "g4_gp_and_random"
SEEDS = HARDCODED_PARAMETERS["seeds"]
BUDGET = HARDCODED_PARAMETERS["budget"]

logging.getLogger("trafficgen").setLevel(logging.WARNING)


def pick_encounters(rng):
    # From the group 1 GP's predicted safe and uncertain regions. Returns per
    # target ship id a dict with beta [deg], relativeSpeed [-] and vectorTime [min].
    raise NotImplementedError("Add the GP-selected starts")


for seed in SEEDS:
    if load_runs(GROUP, seed):
        sys.exit(f"{GROUP} already has runs for seed {seed}. Remove the file to run it again.")

    failures = 0
    start = time.perf_counter()
    progress = {"runs": 0}

    run = 0
    with profile_campaign(GROUP, seed, progress):
        rng = random.Random(seed)
        random_policy = make_random_policy(rng)
        while run < BUDGET:
            encounters = pick_encounters(rng)
            try:
                case = build_case(encounters)
            except CaseNotGenerated:
                continue  # not simulated, so not counted in the budget

            sim, disturbances = run_case(case, policy=random_policy)
            score, failure = score_run(sim)
            save_run(GROUP, seed, case, sim, disturbances, score, failure)

            run += 1
            progress["runs"] = run
            failures += failure is not None
            print(f"seed {seed}: {run}/{BUDGET} runs, {failures} failures, "
                  f"{time.perf_counter() - start:.0f} s")
