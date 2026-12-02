from pathlib import Path
import random
import sys

import matplotlib.pyplot as plt
import numpy as np

## PATH HELPER (OBLIGATORY)
# project root = three levels up from this file
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.config import HARDCODED_PARAMETERS, TARGET_SHIP_IDS
from method_comparison.utils.policies import _draw
from method_comparison.utils.run_case import SCOPE_ANGLE_MAX, SCOPE_LENGTH_BOUNDS
from method_comparison.utils.score import _distance_score

plt.style.use(Path(__file__).with_name("paper.mplstyle"))


def plot_score():
    """
    Plot the score as a function of the minimum distance.
    """
    distances = np.arange(0, 1000)
    scores = [_distance_score(d) for d in distances]

    fig, ax = plt.subplots()
    ax.plot(distances, scores)
    ax.set_xlabel("Minimum distance [m]")
    ax.set_ylabel("Score [-]")

    return fig, ax


def plot_policy_distribution(n_draws=100_000, seed=0):
    """
    Plot the random policy's draws of the scope angle and scope length against
    their limits. Both target ships have the same limits, so the first one is used.

    n_draws : number of draws per panel
    seed    : seed of the draws
    """
    ship_id = TARGET_SHIP_IDS[0]
    max_angle = SCOPE_ANGLE_MAX[ship_id]
    rng = random.Random(seed)

    # Per panel: x label, mean, std, lower limit, upper limit
    panels = [
        ("Scope angle [deg]", HARDCODED_PARAMETERS["scope_angle_mean"],
         HARDCODED_PARAMETERS["scope_angle_std"], -max_angle, max_angle),
        ("Scope length [m]", HARDCODED_PARAMETERS["scope_length_mean"],
         HARDCODED_PARAMETERS["scope_length_std"], *SCOPE_LENGTH_BOUNDS[ship_id]),
    ]

    fig, axes = plt.subplots(1, 2)
    for ax, (label, mean, std, low, high) in zip(axes, panels):
        draws = [_draw(rng, mean, std, low, high) for _ in range(n_draws)]
        ax.hist(draws, bins=60, density=True, alpha=0.5, label="Policy draws")

        x = np.linspace(mean - 4 * std, mean + 4 * std, 400)
        normal = np.exp(-0.5 * ((x - mean) / std) ** 2) / (std * np.sqrt(2 * np.pi))
        ax.plot(x, normal, label="Normal")

        ax.axvline(low, color="black", linestyle="--", label="Limits")
        ax.axvline(high, color="black", linestyle="--")
        ax.set_xlabel(label)

    axes[0].set_ylabel("Probability density")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside upper center", ncols=3)

    return fig, axes


if __name__ == "__main__":
    plot_score()
    plot_policy_distribution()
    plt.show()
