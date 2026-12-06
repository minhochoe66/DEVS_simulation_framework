# Configuration reference

All experiment conditions are in the JSON files under [`JSON/`](../JSON/). No source edit is
needed to change planners, fleet size, replications, scenarios or robot parameters.

| File | Used by | Contents |
|---|---|---|
| `setup.json` | `main.py`, `experiments/operation_level.py` | operation-level run control and the E3 design |
| `map.json` | operation level | shop-floor layout: machines, ports and waiting areas |
| `processInfo.json` | operation level | process routes |
| `navigation.json` | `experiments/algorithm_level.py` | E1 and E2 scenarios and design |
| `training.json` | `training/` | SAC training environment and hyperparameters |
| `vehicleInfo.json` | all | robot poses and the vehicle, perception and planner parameters |

[`Environment/EnvironmentLoader.py`](../Environment/EnvironmentLoader.py) flattens the files into
one `Configurator`, and every model reads its values with `getConfiguration(key)`. Files are
recognised by their `fileName` field. `setup` must be loaded before `map` and `processInfo`,
because `numStages` filters the stages while those files are read.

## `setup.json`

| Key | Value | Meaning |
|---|---|---|
| `numVehicles` | 5 | Fleet size of a single run (`main.py`). |
| `numJob` | 20 | Jobs released per run. |
| `numStages` | 2 | Processing stages between source and sink (1 to 3). |
| `gpp`, `lpp` | `Theta_star`, `MPC` | Planners of a single run. |
| `seed` | 1 | Base seed. Replication r of E3 uses `seed + r`. |
| `monteCarlo` | 30 | Replications per fleet size and combination in E3. |
| `fleets` | 1 … 10 | Fleet sizes of E3. |
| `combinations` | list of `[gpp, lpp]` | Planner combinations of E3: the two with the highest S_bal in E2 and, as both use MPC, the highest-ranked combination with another local planner. |
| `processTimeSpread` | 0.5 | Processing time is uniform on [(1 − r)μ, (1 + r)μ] with this r. |
| `maxTime` | 20000 | Upper bound of the simulation time in seconds. |
| `isTerminalOn` | false | Prints warnings while the layout is loaded. |
| `trajectoryFile` | null | CSV path for the AMR trajectories of a run, used by `Visualizations/visualize.py`. |

## `map.json`

Each entry of `equipmentInfo` has an `equipmentID`, a `processType` (`SOURCE`, `SINK` or
`PROCESS_<stage><index>`), a `stageID`, the mean `processTime`, the `exchangeTime`, an
`inputPort` and an `outputPort` (docking nodes with position and footprint) and a
`workPosition` (the machine body). Robots deliver to the input port and pick up from the output
port; the machine bodies are static obstacles for the planners. `WatingareaInfo` lists the
waiting areas. The shipped layout has one source, three parallel machines in each of three
stages and one sink. With `numStages` = 2 the third stage is removed and the sink is moved so
that stations stay 60 m apart.

## `processInfo.json`

`seqInfo` lists the process routes and is truncated to `numStages`. Jobs advance stage by stage
and may use any machine of a stage. `performanceInfo` is kept for compatibility and is not used.

## `navigation.json`

| Key | Value | Meaning |
|---|---|---|
| `mapSize` | 50 | Side of the square map in metres, surrounded by walls. |
| `start`, `goal` | (5, 45), (45, 5) | Start and goal of every algorithm-level run. |
| `keepOut` | 6.0 | Minimum distance of static boxes and moving obstacles from the start and goal. |
| `boxSize` | [3, 8] | Side range of the random static boxes in metres. |
| `occupancyLevels` | 5%, 15%, 25% | Static occupancy of the GPP baseline (E1). |
| `sparseObstacles` | 3, 5, 7 | Moving obstacles of the LPP baseline (E1). |
| `denseObstacles` | 20, 25, 30 | Moving obstacles of the combination experiment (E2). |
| `combinationOccupancy` | 15% | Static occupancy of E2. |
| `obstacleSpeed` | [0.2, 0.8] | Speed range of the moving obstacles in m/s. |
| `obstacleTurnTime` | 5.0 | Interval at which a moving obstacle draws a new heading. |
| `blockSize` | 5.0 | Side of a blocking box in metres. |
| `passageWidth` | 10.0 | Widest passage on the reference route that is blocked. |
| `triggerDistance` | 10.0 | Distance from the blocking box at which it is injected. |
| `timeLimit` | 300 | Time limit of a run in seconds. |
| `replications` | 30 | Replications per condition. |
| `seed` | 1 | Base seed. Replication r uses the generator `(seed, r)`. |

## `training.json`

| Key | Value | Meaning |
|---|---|---|
| `trainingOccupancy` | 0, 5, 15, 25% | Static occupancy drawn for each episode. |
| `trainingObstacles` | [0, 30] | Range of the number of moving obstacles. |
| `trainingDistance` | [8, 60] | Range of the start-goal distance in metres. |
| `trainingBand` | none, 8 | Moving obstacles anywhere, or within this distance of the start-goal segment, chosen per episode. |
| `trainingReward` | 1.0, 0.01, 0.5, 20, 50 | Weights of progress along the global path, time, intrusion into the safety margins, arrival and collision. |
| `trainingSteps` | 1200 | Steps per episode (120 s). |
| `trainingTimesteps` | 10⁶ | Training steps per seed. |
| `trainingSeeds` | 1, 2, 3 | Seeds trained in parallel; the best on validation is kept. |
| `validationEpisodes` | 200 | Validation episodes per seed. |
| `network` | [256, 256] | Hidden layers of the actor and the critics. |
| `learningRate`, `bufferSize`, `batchSize`, `discount`, `softUpdate` | 3·10⁻⁴, 10⁶, 256, 0.99, 0.005 | SAC hyperparameters. |

## `vehicleInfo.json`

`vehicleInfo` lists the robot identifiers and initial positions. `vehicleParam` holds:

| Key | Value | Meaning |
|---|---|---|
| `robot_radius` | 1.0 m | Robot radius R; also the waypoint switching radius. |
| `obstacle_radius` | 0.7 m | Radius of a moving obstacle. |
| `max_speed`, `min_speed` | 1.5, 0 m/s | Linear speed limits. |
| `max_accel` | 0.5 m/s² | Linear acceleration limit; stopping from full speed takes the prediction horizon. |
| `max_yaw_rate`, `max_delta_yaw_rate` | 0.5 rad/s, 6.0 rad/s² | Yaw rate and yaw acceleration limits. |
| `dt` | 0.1 s | Control period. |
| `predict_time` | 3.0 s | Prediction horizon of DWA and MPC and of the risk filter. |
| `safety_margin` | 1.5 m | S_min, margin to moving obstacles. |
| `static_margin` | 0.5 m | S_s, margin to static obstacles. |
| `sensing_range`, `field_of_view` | 8.0 m, 360° | Perception range. |
| `critical_distance`, `warning_distance` | 3.0, 6.0 m | Risk zones of the perception filter. |
| `target_tolerance` | 2.0 m | Goal tolerance. |
| `docking_time` | 1.0 s | Docking and undocking time. |
| `replan_check_time`, `replan_check_progress`, `replan_check_movement` | 5.0 s, 2.0 m, 1.0 m | Progress check that triggers global replanning. |
| `v_resolution`, `yaw_rate_resolution` | 0.01 m/s, 0.017 rad/s | DWA window resolution. |
| `to_goal_cost_gain`, `obstacle_cost_gain`, `speed_cost_gain` | 2.0, 0.2, 0.2 | DWA weights α, β, γ. |
| `mpc_prediction_horizon`, `mpc_control_horizon` | 10, 5 | MPC horizons N and M. |
| `mpc_samples`, `mpc_iterations` | 5, 15 | Initial grid size and L-BFGS-B iterations. |
| `mpc_heading_gain`, `mpc_effort_gain`, `mpc_obstacle_gain` | 1.0, 0.1, 100 | MPC weights k_h, k_u, k_obs. |
| `sac_policy`, `sac_rays`, `sac_ray_range`, `sac_neighbors` | `sac_policy.npz`, 16, 30 m, 3 | SAC weights, rays of the observation and number of nearest perceived obstacles in it. |
