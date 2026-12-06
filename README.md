# A DEVS-based Simulation Framework for Evaluating Path Planning Algorithms in Autonomous Mobile Robot Operations

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.11](https://img.shields.io/badge/python-3.11-blue.svg)](https://www.python.org/)
[![Formalism: DEVS](https://img.shields.io/badge/formalism-DEVS-informational.svg)](docs/ARCHITECTURE.md)

Reference implementation for the article

> **A DEVS-based simulation framework for evaluating path planning algorithms in autonomous mobile robot operations**
> Min-ho Choi, Jin-hyeon Sung, Im-seok Lee, Kyung-min Seo\*
> *Manuscript under review, 2026.*

## Overview

The framework evaluates global and local path planning algorithms for autonomous mobile robots
(AMRs) from a single robot to a multi-robot operation. Perception, planning, maneuvering, fleet
management, scheduling and equipment are coupled discrete-event models in the Discrete Event
System Specification (DEVS). A common planner interface replaces global and local algorithms
without changing the surrounding models, and the same AMR model is used at both evaluation levels:

- **Algorithm level.** One AMR crosses a 50 × 50 m map with random static boxes, moving obstacles
  and a path-blocking event (experiments E1 and E2).
- **Operation level.** A fleet of AMRs serves a cell-type flexible flow shop (experiment E3).

Six global planners (A\*, Theta\*, RRT, PRM, ACO, GA) and three local planners (DWA, MPC, SAC)
are included. The models are specified formally in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Repository layout

```
.
├── main.py                     # one operation-level run (JSON/setup.json)
├── experiments/
│   ├── algorithm_level.py      # E1 and E2
│   ├── operation_level.py      # E3
│   ├── runner.py               # resumable parallel runner, one CSV row per run
│   └── analysis.py             # tables, statistical tests and figures of the article
├── training/                   # SAC training environment and script
├── JSON/                       # configuration (docs/CONFIGURATION.md)
├── SimulationEngine/           # DEVS kernel
├── modeling/                   # DEVS models (docs/ARCHITECTURE.md)
├── Algorithm/PathPlanning/     # global_path/ and Local_path/ planners
├── Environment/                # configuration loader and algorithm-level scenario generator
├── SharedData/                 # static layout and planner timing counters
├── Visualizations/visualize.py # operation-level snapshot and animation
├── results/                    # results reported in the article (docs/OUTPUTS.md)
└── docs/
```

## Installation

```bash
git clone https://github.com/minhochoe66/DEVS_simulation_framework.git
cd DEVS_simulation_framework
python -m venv .venv
.venv/Scripts/activate            # Windows; use `source .venv/bin/activate` elsewhere
pip install -r requirements.txt
```

The simulation needs only NumPy, SciPy, Shapely, Matplotlib, pandas and statsmodels. Training
SAC additionally needs the packages in [`training/requirements.txt`](training/requirements.txt).
The code was run with Python 3.11.6 on Windows 11.

## Usage

```bash
python main.py                              # one operation-level run
python experiments/algorithm_level.py       # E1 and E2 -> results/algorithm_level.csv
python experiments/operation_level.py       # E3 -> results/operation_level.csv
python experiments/analysis.py              # tables and figures -> results/
python training/train_sac.py                # optional: retrain the SAC policy
```

The experiment runners use every CPU core and can be interrupted and restarted. Every run is
seeded, and all planner combinations of a replication share the same scenario and random
streams (common random numbers), so the results are reproducible up to the measured
computation times.

## Adding a planner

A global planner is a function `path = planner(start, goal, polygons)` registered in
`GLOBAL_PLANNERS` in [`Global_Planner.py`](modeling/simulation/PhysicalSystem/atomic/Global_Planner.py).
A local planner is a class with `plan(pose, waypoint, obstacles, rects, v_cap) -> (v, w)`
registered in `LOCAL_PLANNERS` in [`Local_Planner.py`](modeling/simulation/PhysicalSystem/atomic/Local_Planner.py).
The arguments are described in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md#3-planner-interface).
Planners are then selected by name in `JSON/setup.json` and in the experiment scripts.

## Citation

```bibtex
@article{choi2026devsamr,
  title   = {A DEVS-based simulation framework for evaluating path planning
             algorithms in autonomous mobile robot operations},
  author  = {Choi, Min-ho and Sung, Jin-hyeon and Lee, Im-seok and Seo, Kyung-min},
  year    = {2026},
  note    = {Manuscript under review}
}
```

Machine-readable metadata is in [`CITATION.cff`](CITATION.cff).

## License

Released under the [MIT License](LICENSE).

## Contact

Kyung-min Seo (corresponding author), Department of Industrial and Management Engineering,
Hanyang University ERICA, Ansan, Republic of Korea. Questions about the code are best raised as a
[GitHub issue](https://github.com/minhochoe66/DEVS_simulation_framework/issues).
