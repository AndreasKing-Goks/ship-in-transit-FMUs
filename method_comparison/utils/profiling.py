"""Per-seed wall time and optional Python profiling for method comparisons."""

import cProfile
from contextlib import contextmanager
import json
import pstats
import time

from method_comparison.utils.config import HARDCODED_PARAMETERS, ROOT


@contextmanager
def profile_campaign(group, seed, progress=None, name="campaign"):
    """Save timing and, when enabled, a cProfile report even on failure."""
    directory = ROOT / "method_comparison" / "results" / group
    directory.mkdir(parents=True, exist_ok=True)
    prefix = directory / f"{name}_profile_seed_{seed}"
    enabled = HARDCODED_PARAMETERS["profiling_enabled"]
    profiler = cProfile.Profile() if enabled else None
    start = time.perf_counter()
    status = "failed"
    if profiler is not None:
        profiler.enable()
    try:
        yield
        status = "completed"
    finally:
        if profiler is not None:
            profiler.disable()
        elapsed = time.perf_counter() - start
        runs = progress["runs"] if progress is not None else None
        summary = {
            "group": group,
            "seed": seed,
            "task": name,
            "status": status,
            "elapsed_seconds": elapsed,
            "completed_simulations": runs,
            "seconds_per_simulation": elapsed / runs if runs else None,
            "profiling_enabled": enabled,
        }
        if progress is not None and "phase_seconds" in progress:
            summary["phase_seconds"] = progress["phase_seconds"]
        with prefix.with_suffix(".json").open("w", encoding="utf-8") as file:
            json.dump(summary, file, indent=2)
        if profiler is not None:
            profiler.dump_stats(str(prefix.with_suffix(".prof")))
            with prefix.with_suffix(".txt").open("w", encoding="utf-8") as file:
                pstats.Stats(profiler, stream=file).strip_dirs().sort_stats(
                    "cumulative"
                ).print_stats(30)
        print(f"{group} seed {seed} {name}: {elapsed:.2f} s ({status})")
