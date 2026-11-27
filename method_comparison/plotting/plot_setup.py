from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

## PATH HELPER (OBLIGATORY)
# project root = three levels up from this file
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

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


if __name__ == "__main__":
    plot_score()
    plt.show()
