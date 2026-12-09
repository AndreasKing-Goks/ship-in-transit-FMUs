# Method comparison: DRAFT

## 1. Purpose

This fixes the simulation setup and search parameters that every test method in the paper reads, so that the groups are compared on the same scenario, the same own ship and the same score.

### Simulation groups

| #   | Approach                                            | Starting encounters                                                                                                                         | Route disturbances                            |
|-----|-----------------------------------------------------|---------------------------------------------------------------------------------------------------------------------------------------------|-----------------------------------------------|
| 1   | Sobol + Bayesian optimization (BO)                  | Sobol, then BO; records scenarios and fits a Gaussian process (GP)                                                                           | none                                          |
| 2   | Group 1 safe starts + Adaptive Stress Testing (AST) | Group 1's observed-safe scenarios                                                                                                           | AST                                           |
| 3   | Random starts + AST                                 | random                                                                                                                                      | AST                                           |
| 4   | Group 1 safe starts + random admissible disturbances | Group 1's observed-safe scenarios                                                                                                            | random, within the AST limits                 |
| 5   | Monte Carlo (MC)                                    | random                                                                                                                                      | none                                          |
| (6) | Random starts + random admissible disturbances      | random                                                                                                                                      | random, within the AST limits (**undecided**) |

"No disturbances" means no intermediate-waypoint disturbances.

### Comparisons

| #        | Question that is being answered                                                            |
|----------|--------------------------------------------------------------------------------------------|
| 1 vs 5   | Does Sobol + BO outperform MC?                                                             |
| 2 vs 3   | How does AST on Group 1's observed-safe starts compare with random starts?                 |
| 2 vs 4   | Is AST better at finding critical disturbances than random sampling?                       |
| 2 vs 5   | Does the complete framework outperform a non-adaptive benchmark?                           |
| 4 vs (6) | How do Group 1's observed-safe starts compare with random starts under disturbances?      |


## 2. File layout

```
method_comparison/
  README.md                    this file
  config/                      configuration files
  plotting/                    plot functions and the figure style
  results/                     run records, one file per group and seed (only the .jsonl files are in git)
  simulation_groups/           one folder per simulation group, each with its runner script
    g1_sobol_bo_and_none/      group 1: Sobol + BO, no disturbances
    g2_gp_and_ast/             group 2: observed-safe starts + AST
    g3_random_and_ast/         group 3: random starts + AST
    g4_gp_and_random/          group 4: observed-safe starts + random disturbances
    g5_mc_and_none/            group 5: MC, no disturbances
  utils/                       shared helpers
    config.py                  reads the configs once; SIMULATION_FILE picks the simulation config
    case_sampler.py            sample_case (random starts), build_case (starts a method picks)
    run_case.py                runs one case, with or without a disturbance policy
    policies.py                make_random_policy, ast_policy
    profiling.py               campaign timing and optional Python profiles
    score.py                   score_run: run score and failure mode
    results.py                 save_run, load_runs, recreate_run
    orchestrators/             advanced (used by run_case, runs both simulation configs), simple (for reference)
```

### GP partitioning

`config/hardcoded_parameters.yaml` defines `partition_min_distance` (450 m)
and `partition_uncertainty_percentile` (80). The distance is a study-specific
safe/critical cutoff, not a safety guarantee; it does not change COLAV's 926 m
danger radius or 100 m collision radius.

Run from the repository root in the `sit-cosim` environment:

```powershell
python method_comparison\simulation_groups\g1_sobol_bo_and_none\run_sobol_bo.py
python method_comparison\simulation_groups\g1_sobol_bo_and_none\partition_gp.py
```

Both scripts use `config/hardcoded_parameters.yaml` directly, with no
command-line options. The runner uses `budget`, `budget_sobol` and `seeds`.
Outputs go to `results/g1_sobol_bo_and_none`.
The runner refuses to overwrite an existing campaign. To run fewer
simulations or seeds, edit the config before running.

The runner saves `ax_results_seed_<seed>.json` and `ax_state_seed_<seed>.json`
alongside the run records. The Ax snapshot preserves the experiment, bounds,
observations and generation strategy, not a portable frozen GP checkpoint.
The partitioner reloads this state and refits once to all observations,
including the last trial. Use the same Ax environment for saving and loading.

The partitioner uses completed Group 1 simulations, matches each trial to its
saved run, and queries the final GP at those parameters. It does not generate
new scenarios or run trafficgen or simulations. It writes
`gp_observed_partition_seed_<seed>.json`, preserving the older Sobol partition.
Each record contains the original spawn requests, observed outcome, GP mean and
standard deviation, and category. A scenario is observed safe when its minimum
distance is greater than 450 m and there is no own-ship collision, grounding
or navigation failure; equality is critical. Missing or inconsistent campaign
collision radii, old objective versions, and mismatched saved runs are rejected.

Low uncertainty means standard deviation at or below the configured percentile
across these completed trials; ties can result in fewer high-uncertainty cases.
GP predictions are in-sample, and infeasibility penalties remain in the GP.
These classes describe the sampled BO campaign, not the whole parameter space.

Groups 2 and 4 each reuse every observed-safe case and its exact spawn requests
once per seed; no trafficgen retry is needed. Their run counts may be lower than
the configured `budget`. Group 3 samples new random cases, using the same
observed-safe count per seed as Group 2. Group 4 uses random disturbances; Group 2's AST
policy is still a placeholder and must be implemented before it can run AST.
Groups 2, 3 and 4 require an observed partition file for each configured seed.

After running the Group 1 campaigns and partitioner, generate a summary with:

```powershell
python method_comparison\simulation_groups\g1_sobol_bo_and_none\report.py
```

The script checks the saved histories, runs, partitions and timing profiles for
every seed present, then overwrites `results/g1_sobol_bo_and_none/summary.md`.
Missing, incomplete or inconsistent inputs stop report generation.

Save objective and search-space plots for all configured Group 1 seeds with:

```powershell
python method_comparison\simulation_groups\g1_sobol_bo_and_none\plotting.py
```

This writes each seed's metrics CSV and two PNGs alongside its Ax history in
`results/g1_sobol_bo_and_none`, excluding failed trials. It does not open plot
windows or replay simulations. Existing files with the same names are overwritten;
every configured seed must have a saved Ax history.
Parameter samples are colored by objective: red means lower objective (more
dangerous), blue means higher objective. All parameter panels within a seed share
one color scale; marker shapes distinguish Sobol, BoTorch and fallback Sobol phases.

Run Group 4 with `python method_comparison\simulation_groups\g4_gp_and_random\run_gp_random.py`.
Existing group run files are not overwritten.

Focused checks (including real Ax save/reload, no FMUs):
`python -m unittest discover -s test_run -p "test_*gp.py"`.

### Comparing runtime

Generate a Group 5 Monte Carlo summary after its campaigns finish:

```powershell
python method_comparison\simulation_groups\g5_mc_and_none\report.py
```

This overwrites `results/g5_mc_and_none/summary.md` with safe/critical counts,
recorded failures and timing statistics for every saved seed. Missing profiles,
incomplete campaigns, count mismatches and invalid scores stop generation.
Classification uses saved scores, `partition_min_distance` and the current
simulation collision radius; keep that radius identical to the campaign's.
Group 5 records do not include grounding flags, so the report explicitly notes
that Group 1's additional grounding check cannot be applied. No simulations
are replayed.

Save Group 5 objective and sampled encounter parameter plots for all configured
seeds with:

```powershell
python method_comparison\simulation_groups\g5_mc_and_none\plotting.py
```

This writes `seed_<seed>_metrics.csv`, `seed_<seed>_metrics_convergence.png`
and `seed_<seed>_metrics_param_trajectories.png` in `results/g5_mc_and_none`.
The plotted objective is the negative saved score: lower/red means more dangerous,
matching the BO plot direction. Collisions and navigation failures remain valid
samples with objective zero. Parameter panels share a color scale within each seed.
No plots are displayed and no simulations are replayed; existing outputs are
overwritten. Every configured seed must have a nonempty saved run file.

Every group writes `campaign_profile_seed_<seed>.json` in its results folder.
It records wall time, saved simulation runs, seconds per saved run, and
completion status, including if the campaign stops with an exception.
Group 1 also records the total wall time of its completed Sobol and BoTorch
trial iterations, including proposal, evaluation, and rejected/replacement attempts.
The final model fit and saving are included in campaign time but not in those
phase totals. Group 1 partitioning writes separate `partition_profile_seed_*`
files, so its preparation cost can be reported separately.

Set `profiling_enabled: true` in `config/hardcoded_parameters.yaml` to also save
a Python `.prof` file and a `.txt` report with the 30 functions taking the most
cumulative time. Profiling adds overhead: leave it `false` for final wall-time
comparisons, and use the same setting for every group. Report the actual
simulation counts when comparing groups with different budgets.
Native FMU and PyTorch operations may appear as a single call in the report.
These measurements exclude shared imports, process startup, and shutdown.
Existing result files do not contain these new measurements.

## 3. Protocol

Basic rules to follow when running the analyses for the paper.

1. **Question:** what do we want to find out?
   How do methods compare in identifying critical scenarios using a constrained computational budget?
2. **Methods:** 
   See simulation groups above.

   The basic principle is to compare how these methods perform in identifying critical scenarios.

3. **Same for all:** what must be the same in every group?
   - simulation setup: `method_comparison/config/simulation_advanced.yaml` (COLREGs collision
     avoidance). Set by `SIMULATION_FILE` in `utils/config.py`. (Simple COLAV kept in `method_comparison/config/simulation_simple.yaml` for reference.)
   - traffic generator settings: `method_comparison/config/encounter_settings.json`
   - hardcoded simulation parameters: `method_comparison/config/hardcoded_parameters.yaml`
   - Encounter types (OS has to give way to both):
       - TS1: HO-GW
       - TS2: CR-GW
   - Own ship: starts at (0, 0) with heading 0° and sails at its sogMax
     (6 m/s, `OS0` in the simulation config)
   - No wind and no current
4. **What each method may change:** methods differ only in how they pick the
   inputs below.

   **A. Starting encounter** (set at the start of each run)
   - per target ship: relative bearing (β), relative speed,
     vector time
   - all values must stay inside the ranges in `config/`

   **B. Route disturbances** (picked during a run)
   - per target ship: up to 2 extra waypoints, each a scope angle (±30°) and a
     scope length to the proposed waypoint (1000–7500 m). The limits are
     `MISSION_MANAGER.scope_angle_max_deg` and `IW_sampling.scope_length_bounds`
     in the simulation config.
   - a new waypoint is picked each time a target ship asks for one. AST and the
     random policy are asked at the same moments.

   | Group | Picks A by               | Picks B by       |
   |-------|--------------------------|------------------|
   | 1     | Sobol, then BO           | none             |
   | 2     | Group 1 observed-safe    | AST              |
   | 3     | random                   | AST              |
   | 4     | Group 1 observed-safe    | random           |
   | 5     | random                   | none             |
   | (6)   | random                   | random           |

   - Groups 2 and 4 use the same observed-safe starts, so 2 vs 4 compares
     AST with random disturbances.
   - Group 3 draws new random starts, matching Group 2's scenario count per seed.
   - "random" disturbances are drawn from a normal distribution, kept inside the
     limits above.
5. **Score:** how do we score one run?
   0 for a failed run, otherwise −ln(1 + d_min − R), with d_min the closest the
   own ship gets to any target ship over the whole run and R the own ship's
   collision zone radius (100 m). Computed by `utils/score.py`.
6. **Failure:** what counts as a failure?
   An own-ship collision or navigation failure at any step of the run.
7. **Budget:** how many simulations may each method use?
   One simulation counts as one unit. AST training is not counted, and the AST
   model is not retrained. Budget per method: TBD
8. **Repeats and seeds:** how many times do we run each method, and with which seeds?
   One seed per method run, used by the case sampler and the random
   disturbances. Number of repeats: TBD
9. **What we save from each run:** one record per run in
   `results/<group>/seed_<seed>.jsonl`, with the starting encounter, the
   answers given to the target ships' waypoint requests, the target-ship routes
   (start, intermediate waypoints, end), the score and the failure mode.
   The fields are described in `utils/results.py`.
   Records are committed so that other groups can use them.
10. **How we compare:** which numbers and plots do we show?
    ___

## 4. Running a group

Each group folder has a runner script. Groups 1 and 5 use `budget` simulations
per seed; Groups 2, 3 and 4 use the observed-safe scenario count. Run e.g.

```
python method_comparison/simulation_groups/g5_mc_and_none/run_mc.py
```

Every run is saved to `results/<group>/seed_<seed>.jsonl` as soon as it ends.
A script stops if a seed already has runs; remove the file to run that seed again.

The `ast_policy(sim, ship_ids)` function (in `utils/policies.py`, shared by groups 2 and 3)
is a placeholder and raises `NotImplementedError` until implemented. It is called whenever one or more target
  ships ask for a new waypoint. Returns `{ship_id: (scope_angle_deg, scope_length_m)}`
  for every ship in `ship_ids`. A missing answer raises an error; an answer outside
  the limits is clipped, with a warning.

For example, the basic random-sampling workflow is:

```python
rng = random.Random(seed)
for run in range(BUDGET):
    case = sample_case(rng)                          # or build_case(pick_encounters(rng))
    sim, disturbances = run_case(case, policy=None)  # or the group's policy
    score, failure = score_run(sim)
    save_run(GROUP, seed, case, sim, disturbances, score, failure)
```

## 5. Inspecting a saved run

`recreate_run(path, index)` in `utils/results.py` runs a saved run again from
its record. The functions in `plotting/plot_run.py` do this and then show the run:

- `plot_run(group, seed, index)`: the ships' tracks and planned routes
- `plot_run_time_series(group, seed, index)`: speeds, heading, rudder, cross-track
  error and the own ship's collision avoidance, one figure each
- `save_run_gif(group, seed, index, path)`: an animation of the run, saved as a GIF

```python
plot_run("g5_mc_and_none", seed=0, index=12)
plot_run_time_series("g5_mc_and_none", seed=0, index=12)
save_run_gif("g5_mc_and_none", seed=0, index=12, path="run_12.gif")
plt.show()
```

Each function replays the run itself.
