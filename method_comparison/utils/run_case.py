"""
Run one case of the method comparison.

    sim, disturbances = run_case(case)                   # no disturbances
    sim, disturbances = run_case(case, policy=policy)    # with route disturbances
    score, failure = score_run(sim)

One simulator is made on the first call and reset for every later call.
It is terminated, and its unpacked FMUs deleted, when the Python process exits.
"""

import atexit
import copy
import warnings

import numpy as np

from method_comparison.utils.config import ROOT, SIMULATION_CONFIG
# orchestrator_advanced runs both simulation configs
from method_comparison.utils.orchestrators.orchestrator_advanced import ShipInTransitCoSimulation

# Disturbance limits per target ship
SCOPE_ANGLE_MAX = {
    ship["id"]: ship["fmu_params"]["MISSION_MANAGER"]["scope_angle_max_deg"]
    for ship in SIMULATION_CONFIG["ships"] if "IW_sampling" in ship
}
SCOPE_LENGTH_BOUNDS = {
    ship["id"]: ship["IW_sampling"]["scope_length_bounds"]
    for ship in SIMULATION_CONFIG["ships"] if "IW_sampling" in ship
}

_sim = None


def run_case(case, policy=None):
    """
    Run one case until the simulator stops.

    case   : a case from build_case() or sample_case()
    policy : function policy(sim, ship_ids) -> {ship_id: (scope_angle_deg, scope_length)},
             called once in every step in which one or more target ships ask
             for a new waypoint, with the ids of those ships.
             Answers are kept inside the limits in the simulation config.
             Without a policy nobody answers, and the ship keeps its default
             scope angle of 0 deg, so it stays on its route.

    Returns the simulator after the run and the list of disturbances given.

    Example:
        case = build_case({...})
        sim, disturbances = run_case(case)
        score, failure = score_run(sim)

    Example with a policy:
        rng = random.Random(0)

        def uniform_policy(sim, ship_ids):
            return {ship_id: (rng.uniform(-30, 30), rng.uniform(1000, 7500)) for ship_id in ship_ids}

        sim, disturbances = run_case(case, policy=uniform_policy)
    """
    sim = _get_simulator(case["spawn_requests"])
    disturbances = []

    while sim.time < sim.stopTime:
        sim.step()
        if sim.stop:
            break
        sim.time += sim.stepSize

        if policy is not None:
            ship_ids = [ship_id for ship_id in SCOPE_ANGLE_MAX
                        if sim.GetLastValue(f"{ship_id}__MISSION_MANAGER", "request_captain_intent")]
            if ship_ids:
                disturbances.extend(_answer_requests(sim, ship_ids, policy))

    return sim, disturbances


def _get_simulator(spawn_requests):
    # Make the simulator once, then reset it with the new spawn requests
    global _sim
    if _sim is None:
        _sim = ShipInTransitCoSimulation(
            config=copy.deepcopy(SIMULATION_CONFIG),
            ROOT=ROOT,
            spawn_requests=spawn_requests,
        )
        atexit.register(_sim.Terminate)
    else:
        _sim.RespawnAndReset(config=SIMULATION_CONFIG, spawn_requests=spawn_requests, ROOT=ROOT)
    return _sim


def _answer_requests(sim, ship_ids, policy):
    # Ask the policy for the new waypoints and pass them to the ships' mission managers
    answers = policy(sim, ship_ids)

    missing = [ship_id for ship_id in ship_ids if ship_id not in answers]
    if missing:
        raise ValueError(f"The policy gave no answer for {', '.join(missing)}, which asked for "
                         f"a waypoint at {sim.time} s")

    disturbances = []
    for ship_id in ship_ids:
        scope_angle, scope_length = answers[ship_id]

        max_angle = SCOPE_ANGLE_MAX[ship_id]
        clipped_angle = float(np.clip(scope_angle, -max_angle, max_angle))
        clipped_length = float(np.clip(scope_length, *SCOPE_LENGTH_BOUNDS[ship_id]))
        if clipped_angle != scope_angle or clipped_length != scope_length:
            warnings.warn("A policy answer was outside the limits in the simulation config and was "
                          "clipped. The clipped values are the ones used and recorded.")
        scope_angle, scope_length = clipped_angle, clipped_length

        sim.SingleVariableManipulation(f"{ship_id}__MISSION_MANAGER", "scope_angle_deg", scope_angle)
        sim.SingleVariableManipulation(f"{ship_id}__MISSION_MANAGER", "scope_length", scope_length)

        disturbances.append({"time": sim.time, "ship_id": ship_id,
                             "scope_angle": scope_angle, "scope_length": scope_length})
    return disturbances
