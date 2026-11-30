"""
Route disturbance policies for run_case().

A policy is a function policy(sim, ship_ids) -> {ship_id: (scope_angle_deg, scope_length)}.
run_case() calls it once in every step in which one or more target ships ask for
a new waypoint, with the ids of those ships.

    policy = make_random_policy(rng)
    sim, disturbances = run_case(case, policy=policy)

    sim, disturbances = run_case(case, policy=ast_policy)
"""

from method_comparison.utils.config import HARDCODED_PARAMETERS as _params
from method_comparison.utils.run_case import SCOPE_ANGLE_MAX, SCOPE_LENGTH_BOUNDS


def make_random_policy(rng):
    """
    Random policy. The scope angle and scope length are drawn
    from normal distributions with the means and standard deviations in
    hardcoded_parameters.yaml. A draw outside the limits in the simulation config
    is drawn again.

    rng : a random.Random made once from the run's seed

    Example:
        policy = make_random_policy(random.Random(0))
        sim, disturbances = run_case(case, policy=policy)
    """
    angle_mean, angle_std = _params["scope_angle_mean"], _params["scope_angle_std"]
    length_mean, length_std = _params["scope_length_mean"], _params["scope_length_std"]

    if None in (angle_mean, angle_std, length_mean, length_std):
        raise ValueError("Set scope_angle_mean, scope_angle_std, scope_length_mean and "
                         "scope_length_std in hardcoded_parameters.yaml first")

    def random_policy(sim, ship_ids):
        answers = {}
        for ship_id in ship_ids:
            max_angle = SCOPE_ANGLE_MAX[ship_id]
            scope_angle = _draw(rng, angle_mean, angle_std, -max_angle, max_angle)
            scope_length = _draw(rng, length_mean, length_std, *SCOPE_LENGTH_BOUNDS[ship_id])
            answers[ship_id] = (scope_angle, scope_length)
        return answers

    return random_policy


def ast_policy(sim, ship_ids):
    """
    AST policy, used by groups 2 and 3. The trained AST model picks the scope
    angle and scope length for every ship in ship_ids.
    """
    raise NotImplementedError("Add the AST policy")


def _draw(rng, mean, std, low, high):
    # Normal draw, drawn again until it lies inside [low, high]
    if not low <= mean <= high:
        raise ValueError(f"The mean {mean} lies outside the limits [{low}, {high}]")

    while True:
        value = rng.gauss(mean, std)
        if low <= value <= high:
            return value
