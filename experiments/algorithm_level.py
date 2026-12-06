import os
import random
import sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from Environment.EnvironmentLoader import EnvironmentLoader
from Environment.NavigationScenario import scenario
from modeling.NavigationSimModel import NavigationSimModel
from main import execute
from experiments.runner import run_tasks

GPP = ["A_star", "Theta_star", "RRT", "PRM", "ACO", "GA"]
LPP = ["DWA", "MPC", "SAC"]
FIELDS = ["experiment", "gpp", "lpp", "occupancy", "obstacles", "replication"]
OUTPUT = os.path.join(ROOT, "results", "algorithm_level.csv")


def load_configuration():
    return EnvironmentLoader(os.path.join(ROOT, "JSON") + os.sep, ["vehicleInfo", "navigation"]).getConfiguration()


def design(configuration):
    g = configuration.getConfiguration
    replications = range(1, g("replications") + 1)
    tasks = ([("E1-GPP", gpp, "DWA", level, 0, r) for level in g("occupancyLevels") for gpp in GPP for r in replications] +
             [("E1-LPP", "A_star", lpp, 0.0, n, r) for n in g("sparseObstacles") for lpp in LPP for r in replications] +
             [("E2", gpp, lpp, g("combinationOccupancy"), n, r) for n in g("denseObstacles") for gpp in GPP for lpp in LPP
              for r in replications])
    return sorted(tasks, key=lambda t: (t[1] in ("GA", "ACO"), t[2] == "MPC"), reverse=True)


def run(task):
    experiment, gpp, lpp, occupancy, obstacles, replication = task
    configuration = load_configuration()
    g = configuration.getConfiguration
    random.seed(g("seed") + replication)
    np.random.seed(g("seed") + replication)
    world = scenario(configuration, replication, occupancy, obstacles, experiment == "E2",
                     g("sensing_range") if experiment == "E1-LPP" else None)
    row = dict(zip(FIELDS, task))
    row.update(execute(NavigationSimModel(configuration, world, gpp, lpp), g("timeLimit") + g("dt")))
    return row


if __name__ == "__main__":
    run_tasks(design(load_configuration()), run, OUTPUT, FIELDS)
