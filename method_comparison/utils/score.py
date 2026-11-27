"""
Score and failure mode of one run of the method comparison.

    score, failure = score_run(sim)

failure is "collision", "navigation_failure" or None, read from the own ship's
stop_info. score is 0 for a failed run, otherwise -ln(1 + d_min - R), with d_min
the closest the own ship gets to any target ship over the run and R the own
ship's collision_zone_radius. A score closer to 0 means a more critical run.
"""

import numpy as np

from method_comparison.utils.config import OWN_SHIP_ID, SIMULATION_CONFIG, TARGET_SHIP_IDS

COLLISION_ZONE_RADIUS = SIMULATION_CONFIG["ships"][0]["fmu_params"]["COLAV"]["collision_zone_radius"]


def score_run(sim):
    """
    Score and failure mode of a finished run.

    sim : the simulator after the run
    """
    failure = _failure_mode(sim.stop_info[OWN_SHIP_ID])
    if failure is not None:
        return 0.0, failure

    return _distance_score(_closest_distance(sim)), None


def _distance_score(d_min):
    # Score for a closest distance d_min [m]; 0 inside the collision zone
    if d_min < COLLISION_ZONE_RADIUS:
        return 0.0
    return float(-np.log(1 + d_min - COLLISION_ZONE_RADIUS))


def _failure_mode(own_ship_info):
    # The first own-ship failure of the run, or None
    flags = {
        "collision":          own_ship_info["collision"]["status"],
        "navigation_failure": own_ship_info["navigation_failure"],
    }
    first_step = {name: steps.index(True) for name, steps in flags.items() if True in steps}

    if not first_step:
        return None
    return min(first_step, key=first_step.get)


def _closest_distance(sim):
    # Closest distance [m] between the own ship and any target ship over the run
    _, _, own_north = sim.get_ship_timeseries(OWN_SHIP_ID, "north")
    _, _, own_east = sim.get_ship_timeseries(OWN_SHIP_ID, "east")

    d_min = np.inf
    for ship_id in TARGET_SHIP_IDS:
        _, _, north = sim.get_ship_timeseries(ship_id, "north")
        _, _, east = sim.get_ship_timeseries(ship_id, "east")
        d_min = min(d_min, np.hypot(north - own_north, east - own_east).min())

    return float(d_min)
