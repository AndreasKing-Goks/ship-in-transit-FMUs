"""
Result records of the method comparison.

A run is one case simulated once (one call of run_case()). Every run is saved
as one line of JSON in results/<group>/seed_<seed>.jsonl, right after it ends.

    sim, disturbances = run_case(case, policy=policy)
    score, failure = score_run(sim)
    save_run("g5_mc_and_none", seed, case, sim, disturbances, score, failure)

    runs = load_runs("g5_mc_and_none", seed)    # list of records, in run order

    sim, disturbances = recreate_run(path, 12)  # run the run in line 12 of a result file again

A record holds:
    encounters     : per target ship, the beta, relativeSpeed and vectorTime of the case
    spawn_requests : per ship, the spawn request the case was built into (route, heading, speeds)
    disturbances   : the answers given to the target ships' waypoint requests, in order,
                     each with time [s], ship_id, scope_angle [deg] and scope_length [m]
                     (empty for a run without a policy)
    routes         : per target ship, the start, the intermediate waypoints and the end [m] (north, east)
    score          : the run score
    failure        : the own-ship failure mode, or null

The spawn requests and disturbances are enough to run the same run again (recreate_run).
"""

import json
import warnings
from pathlib import Path

import numpy as np

from method_comparison.utils.config import TARGET_SHIP_IDS
from method_comparison.utils.run_case import run_case
from method_comparison.utils.score import score_run

RESULTS_DIR = Path(__file__).resolve().parents[1] / "results"

ENCOUNTER_KEYS = ["beta", "relativeSpeed", "vectorTime"]


def save_run(group, seed, case, sim, disturbances, score, failure):
    """
    Add one run to the end of the group's result file for this seed.

    group : the simulation group folder name, e.g. "g5_mc_and_none"
    seed  : the seed of the group's run
    case, sim, disturbances, score, failure : as used for and returned by run_case() and score_run()
    """
    record = {
        "encounters": {
            ship_id: {key: case["encounters"][ship_id][key] for key in ENCOUNTER_KEYS}
            for ship_id in TARGET_SHIP_IDS
        },
        "spawn_requests": case["spawn_requests"],
        "disturbances": disturbances,
        "routes": {ship_id: _route(sim, case, ship_id) for ship_id in TARGET_SHIP_IDS},
        "score": score,
        "failure": failure,
    }

    path = _path(group, seed)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a") as f:
        f.write(json.dumps(record) + "\n")


def load_runs(group, seed):
    """
    Read the group's runs for this seed, in run order.
    Returns an empty list if there are none yet.

    Example, to go on after a stopped run:
        done = len(load_runs("g5_mc_and_none", seed))
    """
    path = _path(group, seed)
    if not path.exists():
        return []
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def load_safe_partition_cases(seed):
    """Load the original simulated cases classified as observed safe."""
    path = RESULTS_DIR / "g1_sobol_bo_and_none" / f"gp_observed_partition_seed_{seed}.json"
    with path.open(encoding="utf-8") as file:
        partition = json.load(file)
    if (partition["metadata"]["seed"] != seed
            or partition["metadata"]["source"] != "completed_group1_scenarios"):
        raise ValueError(f"Invalid observed partition for seed {seed}: {path}")
    safe_categories = {"observed_safe_low_uncertainty", "observed_safe_high_uncertainty"}
    return [
        candidate["case"] for candidate in partition["candidates"]
        if candidate["category"] in safe_categories
    ]


def recreate_run(path, index):
    """
    Run a saved run again from its record: the same spawn requests, and the same answers
    to the waypoint requests at the same times. trafficgen is not called, so this works
    for any encounter settings.

    path  : a result file, e.g. method_comparison/results/g5_mc_and_none/seed_0.jsonl
    index : the run number (the line in the file, counting from 0)

    Returns the simulator after the run and the disturbances given, as run_case() does.
    Warns if the score or failure mode is not the one in the record, e.g. after a change
    to the simulation config or the FMUs.

    Example:
        sim, _ = recreate_run("method_comparison/results/g5_mc_and_none/seed_0.jsonl", 12)
        sim.PlotFleetTrajectory()
    """
    with open(path) as f:
        records = [line for line in f if line.strip()]
    record = json.loads(records[index])

    answers = {(d["time"], d["ship_id"]): (d["scope_angle"], d["scope_length"]) for d in record["disturbances"]}

    def replay_policy(sim, ship_ids):
        # The answers in the record, for the ships that ask at this time
        missing = [ship_id for ship_id in ship_ids if (sim.time, ship_id) not in answers]
        if missing:
            raise RuntimeError(f"{', '.join(missing)} asked for a waypoint at {sim.time} s, which the record "
                               f"has no answer for, so this run differs from the recorded one")
        return {ship_id: answers[(sim.time, ship_id)] for ship_id in ship_ids}

    sim, disturbances = run_case({"spawn_requests": record["spawn_requests"]},
                                 policy=replay_policy if answers else None)

    score, failure = score_run(sim)
    if score != record["score"] or failure != record["failure"]:
        warnings.warn(f"Run {index} of {path}: score {score} and failure {failure}, but the record has "
                      f"score {record['score']} and failure {record['failure']}")

    return sim, disturbances


def _path(group, seed):
    return RESULTS_DIR / group / f"seed_{seed}.jsonl"


def _route(sim, case, ship_id):
    # Start and end come from the case. The intermediate waypoints are the
    # waypoints the mission manager steered to, in order, so waypoints that
    # it did not accept are left out.
    spawn = case["spawn_requests"][ship_id]
    start = [spawn["north_route"][0], spawn["east_route"][0]]
    end = [spawn["north_route"][-1], spawn["east_route"][-1]]

    _, _, north = sim.get_ship_timeseries(ship_id, "next_wp_north")
    _, _, east = sim.get_ship_timeseries(ship_id, "next_wp_east")

    intermediate = []
    for point in zip(north, east):
        if np.allclose(point, end, rtol=0, atol=0.01):
            continue
        if not intermediate or not np.allclose(point, intermediate[-1], rtol=0, atol=0.01):
            intermediate.append([float(point[0]), float(point[1])])

    return {
        "start": _rounded(start),
        "intermediate": [_rounded(point) for point in intermediate],
        "end": _rounded(end),
    }


def _rounded(point):
    # Positions to the nearest cm
    return [round(float(value), 2) for value in point]
