import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from main import load_configuration, simulate
from experiments.runner import run_tasks

FIELDS = ["gpp", "lpp", "fleet", "replication"]
OUTPUT = os.path.join(ROOT, "results", "operation_level.csv")


def design(configuration):
    g = configuration.getConfiguration
    tasks = [(gpp, lpp, fleet, r) for gpp, lpp in g("combinations") for fleet in g("fleets")
             for r in range(1, g("monteCarlo") + 1)]
    return sorted(tasks, key=lambda t: t[2], reverse=True)


def run(task):
    configuration = load_configuration()
    gpp, lpp, fleet, replication = task
    for key, value in (("gpp", gpp), ("lpp", lpp), ("numVehicles", fleet),
                       ("seed", configuration.getConfiguration("seed") + replication)):
        configuration.addConfiguration(key, value)
    row = dict(zip(FIELDS, task))
    row.update(simulate(configuration))
    return row


if __name__ == "__main__":
    run_tasks(design(load_configuration()), run, OUTPUT, FIELDS)
