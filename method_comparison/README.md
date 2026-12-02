# Method comparison: DRAFT

## 1. Purpose

This fixes the simulation setup and search parameters that every test method in the paper reads, so that the groups are compared on the same scenario, the same own ship and the same score.

### Simulation groups

| #   | Approach                                            | Starting encounters                                                                                                                         | Route disturbances                            |
|-----|-----------------------------------------------------|---------------------------------------------------------------------------------------------------------------------------------------------|-----------------------------------------------|
| 1   | Sobol + Bayesian optimization (BO)                  | Sobol, then BO; builds a Gaussian process (GP) surrogate and splits the encounter space into predicted safe, critical and uncertain regions | none                                          |
| 2   | GP-selected starts + Adaptive Stress Testing (AST)  | from the GP's predicted safe and uncertain regions                                                                                          | AST                                           |
| 3   | Random starts + AST                                 | random                                                                                                                                      | AST                                           |
| 4   | GP-selected starts + random admissible disturbances | from the GP's predicted safe and uncertain regions                                                                                          | random, within the AST limits                 |
| 5   | Monte Carlo (MC)                                    | random                                                                                                                                      | none                                          |
| (6) | Random starts + random admissible disturbances      | random                                                                                                                                      | random, within the AST limits (**undecided**) |

"No disturbances" means no intermediate-waypoint disturbances.

### Comparisons

| #        | Question that is being answered                                                            |
|----------|--------------------------------------------------------------------------------------------|
| 1 vs 5   | Does Sobol + BO outperform MC?                                                             |
| 2 vs 3   | Does GP-guided encounter selection improve AST?                                            |
| 2 vs 4   | Is AST better at finding critical disturbances than random sampling?                       |
| 2 vs 5   | Does the complete framework outperform a non-adaptive benchmark?                           |
| 4 vs (6) | Does GP-guided encounter selection still beat random starts when disturbances are present? |


## 2. File layout

```
method_comparison/
  README.md                    this file
  config/                      configuration files
  plotting/                    plot functions and the figure style
  results/                     run records, one file per group and seed (only the .jsonl files are in git)
  simulation_groups/           one folder per simulation group, each with its runner script
    g1_sobol_bo_and_none/      group 1: Sobol + BO, no disturbances
    g2_gp_and_ast/             group 2: GP-selected starts + AST
    g3_random_and_ast/         group 3: random starts + AST
    g4_gp_and_random/          group 4: GP-selected starts + random disturbances
    g5_mc_and_none/            group 5: MC, no disturbances
  utils/                       shared helpers
    config.py                  reads the configs once; SIMULATION_FILE picks the simulation config
    case_sampler.py            sample_case (random starts), build_case (starts a method picks)
    run_case.py                runs one case, with or without a disturbance policy
    policies.py                make_random_policy, ast_policy
    score.py                   score_run: run score and failure mode
    results.py                 save_run, load_runs, recreate_run
    orchestrators/             advanced (used by run_case, runs both simulation configs), simple (for reference)
```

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
   | 2     | GP regions from group 1  | AST              |
   | 3     | random                   | AST              |
   | 4     | GP regions from group 1  | random           |
   | 5     | random                   | none             |
   | (6)   | random                   | random           |

   - Groups 2 and 4 use the same GP-selected starts, so 2 vs 4 only compares
     AST with random disturbances.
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

Each group folder has a runner script. It runs `budget` simulations for each of
the `seeds` in `config/hardcoded_parameters.yaml`. Run it using e.g.

```
python method_comparison/simulation_groups/g5_mc_and_none/run_mc.py
```

Every run is saved to `results/<group>/seed_<seed>.jsonl` as soon as it ends.
A script stops if a seed already has runs; remove the file to run that seed again.

The method's own parts are placeholder functions, which raise
`NotImplementedError` until they are filled in:

- `pick_encounters(rng)` (in the scripts of groups 1, 2, 4): returns the next starting encounter,
  per target ship id a dict with `beta` [deg], `relativeSpeed` [-] and
  `vectorTime` [min]. `build_case` turns it into a case. Encounters that
  trafficgen cannot build raise `CaseNotGenerated`; they are not simulated and
  not counted in the budget.
- `ast_policy(sim, ship_ids)` (in `utils/policies.py`, shared by groups 2 and 3): called whenever one or more target
  ships ask for a new waypoint. Returns `{ship_id: (scope_angle_deg, scope_length_m)}`
  for every ship in `ship_ids`. A missing answer raises an error; an answer outside
  the limits is clipped, with a warning.

The rest of a script is the same for every group:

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
