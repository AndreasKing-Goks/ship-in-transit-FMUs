from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib.animation import PillowWriter

## PATH HELPER (OBLIGATORY)
# project root = three levels up from this file
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from method_comparison.utils.config import OWN_SHIP_ID, TARGET_SHIP_IDS
from method_comparison.utils.results import RESULTS_DIR, load_runs, recreate_run

SHIP_IDS = [OWN_SHIP_ID] + TARGET_SHIP_IDS

# Time series to plot, one figure per title. Variables that the simulation config does not
# record are left out, and a figure with none of its variables recorded is skipped.
TIME_SERIES = {
    "Forward speed":
        [f"{ship_id}.forward_speed" for ship_id in SHIP_IDS],
    "Thrust force":
        [f"{ship_id}.thrust_force" for ship_id in SHIP_IDS],
    "Heading":
        [f"{ship_id}.yaw_angle_rad" for ship_id in SHIP_IDS],
    "Rudder angle":
        [f"{ship_id}.rudder_angle_deg" for ship_id in SHIP_IDS] + [f"{OWN_SHIP_ID}.new_rudder_angle_deg"],
    "Cross-track error":
        [f"{ship_id}.e_ct" for ship_id in SHIP_IDS],
    "Own ship distance and DCPA to its target 1":
        [f"{OWN_SHIP_ID}.dist_own_to_tar_1", f"{OWN_SHIP_ID}.dcpa_own_to_tar_1"],
    "Own ship COLREGs collision avoidance: heading offset":
        [f"{OWN_SHIP_ID}.colav_heading_offset_deg"],
    "Own ship COLREGs collision avoidance: speed reduction factor":
        [f"{OWN_SHIP_ID}.colav_speed_reduction_factor"],
}


def plot_run(group, seed, index):
    """
    Run a saved run again with recreate_run() and plot the ships' tracks and planned routes.

    group : the simulation group folder name, e.g. "g5_mc_and_none"
    seed  : the seed of the group's run
    index : the run number (the line in the result file, counting from 0)
    """
    sim, title = _replay(group, seed, index)

    fig, ax = sim.PlotFleetTrajectory(show=False, disable_title=True)
    ax.set_title(title)
    fig.tight_layout()  # again, to make room for the title

    return fig, ax


def plot_run_time_series(group, seed, index):
    """
    Run a saved run again with recreate_run() and plot its time series, one figure
    per entry in TIME_SERIES. Returns the figures.

    group, seed, index : as in plot_run()
    """
    sim, title = _replay(group, seed, index)

    recorded = {
        name: [key for key in keys if key in sim.observer_time_series_label]
        for name, keys in TIME_SERIES.items()
    }
    recorded = {name: keys for name, keys in recorded.items() if keys}

    # JoinPlotTimeSeries returns nothing, so pick out the figures it makes
    before = set(plt.get_fignums())
    sim.JoinPlotTimeSeries(list(recorded.values()), show=False)
    figures = [plt.figure(number) for number in sorted(set(plt.get_fignums()) - before)]

    for fig, name in zip(figures, recorded):
        fig.axes[0].set_title(f"{name}\n{title}")
        fig.tight_layout()

    return figures


def save_run_gif(group, seed, index, path):
    """
    Run a saved run again with recreate_run() and save an animation of it as a GIF.

    group, seed, index : as in plot_run()
    path               : the GIF file to write
    """
    sim, title = _replay(group, seed, index)

    fig, _, _, animation = sim.AnimateFleetTrajectory(show=False, frame_step=10, trail_len=50, fig_width=10.0)
    fig.suptitle(title)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    animation.save(path, writer=PillowWriter(fps=20))
    plt.close(fig)


def _replay(group, seed, index):
    # The simulator after the replayed run, and a title naming the run and its outcome
    record = load_runs(group, seed)[index]
    sim, _ = recreate_run(RESULTS_DIR / group / f"seed_{seed}.jsonl", index)
    title = (f"{group}, seed {seed}, run {index}: "
             f"score {record['score']:.2f}, {record['failure'] or 'no failure'}")
    return sim, title


if __name__ == "__main__":
    group, seed, index = "g5_mc_and_none", 0, 0

    plot_run(group, seed, index)
    plot_run_time_series(group, seed, index)
    save_run_gif(group, seed, index, RESULTS_DIR / group / f"seed_{seed}_run_{index}.gif")
    plt.show()
