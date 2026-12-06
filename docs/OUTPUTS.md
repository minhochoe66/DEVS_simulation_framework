# Outputs

## Single run

`python main.py` runs one operation-level simulation with the planners and fleet size of
`JSON/setup.json` and prints the result dictionary described under
[`operation_level.csv`](#operation_levelcsv). When `trajectoryFile` is set, the trajectory of
every AMR is written to that CSV with the columns `time, vehicle, x, y, yaw, speed`.

```bash
python Visualizations/visualize.py trajectory.csv --time 400 --out snapshot.png   # snapshot
python Visualizations/visualize.py trajectory.csv --out run.gif                   # animation
```

## Experiments

The runners in `experiments/` append one row per run to a CSV in `results/` and skip the runs
already present, so an interrupted experiment is resumed by running the same command again.

### `algorithm_level.csv`

| Column | Meaning |
|---|---|
| `experiment` | `E1-GPP`, `E1-LPP` or `E2` |
| `gpp`, `lpp` | planner combination |
| `occupancy`, `obstacles` | static occupancy and number of moving obstacles |
| `replication` | replication index r (seeds `(seed, r)` and `seed + r`) |
| `outcome`, `success` | `success`, `collision` or `timeout` |
| `travel_time` | time from departure to arrival in seconds (successful runs) |
| `path_length` | distance travelled by the robot in metres |
| `planned_length` | length of the first global path in metres |
| `replans` | global replanning events after the initial plan |
| `gpp_time`, `gpp_calls` | wall-clock time in seconds and number of calls of the global planner |
| `lpp_time`, `lpp_calls` | wall-clock time in seconds and number of calls of the local planner |

### `operation_level.csv`

| Column | Meaning |
|---|---|
| `gpp`, `lpp`, `fleet`, `replication` | condition of the run |
| `completed_jobs`, `incomplete_jobs` | jobs that reached the sink and those that did not |
| `lead_time` | mean time from the release of a job to its completion at the sink |
| `makespan` | time at which the last job is completed |
| `travel_distance`, `total_distance` | mean and total distance travelled per AMR in metres |
| `min_separation` | smallest centre distance between two AMRs during the run |
| `gpp_time`, `gpp_calls`, `lpp_time`, `lpp_calls` | planner computation as above |

### Analysis

`python experiments/analysis.py` reads the two CSV files and writes

| File | Contents |
|---|---|
| `E1_gpp.csv`, `E1_lpp.csv` | baseline summaries with 95% confidence intervals and Wilson intervals of the success rate |
| `E2_combinations.csv` | summary of the 18 combinations with S_p, S_e and S_bal, ranked |
| `E2_by_density.csv` | summary of each local planner per obstacle density |
| `E2_sensitivity.csv` | ranks and Kendall τ for weights w from 0 to 1 |
| `E2_anova.csv` | two-way ANOVA with partial η² and likelihood-ratio tests of the success rate |
| `E3_summary.csv` | per combination and fleet size: share of runs completing all jobs with its Wilson interval, share of runs with contact between AMRs, minimum separation, and means with 95% confidence half-widths over the completed runs |
| `E3_paired.csv` | paired differences over the replications completed by both combinations, with confidence intervals, paired t and Wilcoxon tests and Holm-adjusted p-values; differences that are the same in every replication are not tested |
| `figures/` | figures of the article in PDF and PNG; `Fig9_snapshot.png` is drawn by `visualize.py` from the trajectory of Theta\*+MPC with ten AMRs, replication 2, at 250 s |

## SAC training

`python training/train_sac.py` writes the learning curves of each seed (`training/runs/seed*.monitor.csv`),
the trained models and `validation.csv`, and copies the policy of the seed with the highest
validation success rate to `Algorithm/PathPlanning/Local_path/sac_policy.npz`.
