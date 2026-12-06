import os
import random
import numpy as np
from SimulationEngine.SimulationEngine import SimulationEngine
from Environment.EnvironmentLoader import EnvironmentLoader
from modeling.AMRSimModel import AMRSimModel

ROOT = os.path.dirname(os.path.abspath(__file__))


def load_configuration(path=os.path.join(ROOT, "JSON") + os.sep):
    return EnvironmentLoader(path, ["setup", "map", "processInfo", "vehicleInfo"]).getConfiguration()


def execute(model, maxTime):
    engine = SimulationEngine()
    engine.setOutmostModel(model)
    engine.run(maxTime=maxTime, ta=-1, logFileName=os.devnull)
    return model.get_iteration_results()


def simulate(configuration):
    random.seed(configuration.getConfiguration("seed"))
    np.random.seed(configuration.getConfiguration("seed"))
    return execute(AMRSimModel(configuration), configuration.getConfiguration("maxTime"))


if __name__ == "__main__":
    print(simulate(load_configuration()))
