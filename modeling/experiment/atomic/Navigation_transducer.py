import math
import numpy as np
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel
from Algorithm.PathPlanning.Local_path.common import rect_distance


class Navigation_transducer(DEVSAtomicModel):
    def __init__(self, ID, objConfiguration, globalVar, scenario):
        super().__init__(ID)
        g = objConfiguration.getConfiguration
        self.globalVar = globalVar
        self.limit, self.radius = g("timeLimit"), g("robot_radius")
        self.rects, self.obstacles = scenario['rects'], {}
        self.position, self.odometer = tuple(scenario['start']), 0.0
        self.paths, self.trace, self.outcome, self.finish = [], [], None, None

        self.addInputPort("ManeuverState_I")
        self.addInputPort("ObstacleState_I")
        self.addInputPort("GlobalPath_I")
        self.addInputPort("MapUpdate_I")
        self.addInputPort("Complete_I")
        self.addOutputPort("Stop_O")
        self.addStateVariable("state", "RUN")

    def funcExternalTransition(self, strPort, objEvent):
        if self.getStateValue("state") != "RUN":
            self.continueTimeAdvance()
            return
        hit = False
        if strPort == "ManeuverState_I":
            self.position, self.odometer = (objEvent.x, objEvent.y), objEvent.odometer
            self.trace.append((self.getTime(), objEvent.x, objEvent.y))
            hit = rect_distance(*self.position, self.rects).min() < self.radius or any(
                math.dist(self.position, o[:2]) < self.radius + o[2] for o in self.obstacles.values())
        elif strPort == "ObstacleState_I":
            self.obstacles[objEvent.strID] = (objEvent.x, objEvent.y, objEvent.radius)
            hit = math.dist(self.position, (objEvent.x, objEvent.y)) < self.radius + objEvent.radius
        elif strPort == "GlobalPath_I":
            self.paths.append([self.position] + list(objEvent.path))
        elif strPort == "MapUpdate_I":
            self.rects = np.vstack([self.rects, np.array(objEvent, float)[None]])
        if strPort == "Complete_I" or hit:
            self.outcome, self.finish = ("success" if strPort == "Complete_I" else "collision"), self.getTime()
            self.setStateValue("state", "STOP")
        else:
            self.continueTimeAdvance()

    def funcOutput(self):
        if self.getStateValue("state") in ("RUN", "STOP"):
            self.addOutputEvent("Stop_O", True)

    def funcInternalTransition(self):
        if self.getStateValue("state") == "RUN":
            self.outcome, self.finish = "timeout", self.getTime()
        self.setStateValue("state", "END")

    def funcTimeAdvance(self):
        state = self.getStateValue("state")
        if state == "RUN":
            return self.limit
        return 0 if state == "STOP" else float('inf')

    def get_iteration_results(self):
        planned = self.paths[0] if self.paths else []
        return {
            'outcome': self.outcome,
            'success': self.outcome == "success",
            'travel_time': self.finish if self.outcome == "success" else float('nan'),
            'path_length': self.odometer,
            'planned_length': sum(math.dist(a, b) for a, b in zip(planned[:-1], planned[1:])),
            'replans': max(len(self.paths) - 1, 0),
            'gpp_time': self.globalVar.GlobalPlanner_algorithm_time,
            'gpp_calls': self.globalVar.GlobalPlanner_call_count,
            'lpp_time': self.globalVar.LocalPlanner_algorithm_time,
            'lpp_calls': self.globalVar.LocalPlanner_call_count,
        }
