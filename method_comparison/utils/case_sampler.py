"""
Starting encounters (cases) for the method comparison.

    case = sample_case(rng)          # random starts
    case = build_case(encounters)    # starts picked by a method, e.g. BO

A case has the same layout as a case in the AST spawn request banks:
spawn_requests, own_ship_initial and encounters.

Some encounters cannot be built by trafficgen. build_case() then raises
CaseNotGenerated.
"""

import copy

from orchestrator.scenario_config import (
    apply_trial_parameters_trafficgen,
    convert_own_ship_initial_ned_to_llh,
    convert_trafficgen_to_ned,
    generate_traffic_gen_situation,
    get_own_ship_description,
    get_target_ships_description,
    sample_beta_and_rel_speed_given_encounter_settings,
)

from method_comparison.utils.config import CONFIG_DIR, HARDCODED_PARAMETERS, SIMULATION_CONFIG, TARGET_SHIP_IDS

ENCOUNTER_SETTINGS_PATH = CONFIG_DIR / "encounter_settings.json"

_ships = SIMULATION_CONFIG["ships"]
_params = HARDCODED_PARAMETERS

if len(TARGET_SHIP_IDS) != len(_params["encounter_types"]):
    raise ValueError("hardcoded_parameters.yaml needs one encounter type per target ship in the simulation config")

ENCOUNTER_TYPES = dict(zip(TARGET_SHIP_IDS, _params["encounter_types"]))
BETA_MARGIN = _params["beta_margin"]
VECTOR_TIME_BOUNDS = _params["vector_time_bounds"]
TRAFFICGEN_MAX_RETRIES = _params["trafficgen_max_retries"]

OWN_SHIP_INITIAL = {
    "position": {
        "north": _params["own_ship_start"][0],
        "east": _params["own_ship_start"][1],
    },
    "sog": _ships[0]["sogMax"],
    "cog": _params["own_ship_heading"],
    "heading": _params["own_ship_heading"],
    "navStatus": _params["own_ship_nav_status"],
}

# trafficgen inputs that are the same for every case
_OWN_SHIP_DESC = get_own_ship_description(_ships[0])
_TARGET_SHIPS_DESC = get_target_ships_description(_ships[1:])
_OWN_SHIP_INITIAL_LLH = convert_own_ship_initial_ned_to_llh(OWN_SHIP_INITIAL)


class CaseNotGenerated(Exception):
    """
    trafficgen could not build the case.

    encounters : the encounter values that failed, per target ship id
    """

    def __init__(self, encounters, reason):
        super().__init__(f"trafficgen could not build the case {encounters}: {reason}")
        self.encounters = encounters


def encounters_from_parameters(parameters):
    """Translate Ax parameter names into the per-ship encounter format."""
    encounters = {}
    for ship_id in TARGET_SHIP_IDS:
        prefix = ship_id.lower()
        encounters[ship_id] = {
            "beta": float(parameters[f"{prefix}_beta"]),
            "relativeSpeed": float(parameters[f"{prefix}_relative_speed"]),
            "vectorTime": float(parameters[f"{prefix}_vector_time"]),
        }
    return encounters


def sample_case(rng):
    """
    Draw a random starting encounter and build the case.
    Draws that trafficgen cannot build are drawn again.

    rng : a random.Random (or numpy Generator) made once from the run's seed

    Example:
        rng = random.Random(0)
        for run in range(100):
            case = sample_case(rng)
    """
    while True:
        encounters = {}
        for ship_id, encounter_type in ENCOUNTER_TYPES.items():
            beta, relative_speed = sample_beta_and_rel_speed_given_encounter_settings(
                encounter_type, ENCOUNTER_SETTINGS_PATH, margin=BETA_MARGIN, rng=rng
            )
            encounters[ship_id] = {
                "beta": beta,
                "relativeSpeed": relative_speed,
                "vectorTime": rng.uniform(*VECTOR_TIME_BOUNDS),
            }

        try:
            return build_case(encounters)
        except CaseNotGenerated:
            continue


def build_case(encounters):
    """
    Build the case for a given starting encounter.

    encounters : per target ship id, a dict with
                 beta [deg], relativeSpeed [-] (target ship speed / own ship speed)
                 and vectorTime [min]

    Raises CaseNotGenerated if trafficgen cannot build the case.

    Example:
        case = build_case({
            "TS1": {"beta": -2.2, "relativeSpeed": 1.3, "vectorTime": 25.0},
            "TS2": {"beta": 33.4, "relativeSpeed": 1.0, "vectorTime": 19.0},
        })

    Example in a method that picks its own starts:
        try:
            case = build_case(encounters)
        except CaseNotGenerated:
            ...  # not simulated; tell the method to avoid these values
    """
    encounters = {
        ship_id: {"desiredEncounterType": ENCOUNTER_TYPES[ship_id], **encounters[ship_id]}
        for ship_id in TARGET_SHIP_IDS
    }

    try:
        situation = generate_traffic_gen_situation(
            encounters, _OWN_SHIP_INITIAL_LLH, _OWN_SHIP_DESC, _TARGET_SHIPS_DESC,
            ENCOUNTER_SETTINGS_PATH, max_retries=TRAFFICGEN_MAX_RETRIES,
        )
    except RuntimeError as error:
        raise CaseNotGenerated(encounters, error) from error

    spawn_requests = apply_trial_parameters_trafficgen(convert_trafficgen_to_ned(situation, encounters))

    return {
        "spawn_requests": spawn_requests,
        "own_ship_initial": copy.deepcopy(OWN_SHIP_INITIAL),
        "encounters": encounters,
    }
