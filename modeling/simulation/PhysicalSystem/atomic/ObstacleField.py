import numpy as np
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel
from modeling.Message.MsgCurPose import MsgCurrentPose
from Algorithm.PathPlanning.Local_path.common import rect_distance


class ObstacleField(DEVSAtomicModel):
    def __init__(self, ID, objConfiguration, positions, rects, rng):
        super().__init__(ID)
        g = objConfiguration.getConfiguration
        self.dt, self.radius, self.period = g("dt"), g("obstacle_radius"), g("obstacleTurnTime")
        self.margin = g("safety_margin")
        self.rects, self.rng, self.robots = rects, rng, {}
        self.position = np.array(positions, float).reshape(-1, 2)
        n = len(self.position)
        self.speed = rng.uniform(*g("obstacleSpeed"), n)
        self.heading = rng.uniform(-np.pi, np.pi, n)
        self.clock = rng.uniform(0.0, self.period, n)

        self.addInputPort("ManeuverState_I")
        self.addInputPort("MapUpdate_I")
        self.addInputPort("Complete_job_I")
        self.addOutputPort("ObstacleState_O")
        self.addStateVariable("state", "MOVE" if n else "END")

    def funcExternalTransition(self, strPort, objEvent):
        if strPort == "ManeuverState_I":
            self.robots[objEvent.strID] = (objEvent.x, objEvent.y, objEvent.radius)
            self.continueTimeAdvance()
        elif strPort == "MapUpdate_I":
            self.rects = np.vstack([self.rects, np.array(objEvent, float)[None]])
            self.continueTimeAdvance()
        else:
            self.setStateValue("state", "END")

    def funcOutput(self):
        if self.getStateValue("state") == "MOVE":
            for k, (x, y) in enumerate(self.position):
                self.addOutputEvent("ObstacleState_O", MsgCurrentPose(
                    self.ID + str(k), x, y, self.heading[k], self.speed[k], 0.0, radius=self.radius))

    def funcInternalTransition(self):
        step = self.position + self.dt * self.speed[:, None] * np.c_[np.cos(self.heading), np.sin(self.heading)]
        rects = np.vstack([self.rects] + [[[x, y, x, y]] for x, y, _ in self.robots.values()])
        limit = np.r_[np.full(len(self.rects), self.radius), [self.radius + r + self.margin for *_, r in self.robots.values()]]
        now = rect_distance(self.position[:, 0], self.position[:, 1], rects)
        after = rect_distance(step[:, 0], step[:, 1], rects)
        free = ((after > limit) | (after >= now)).all(-1)
        self.position[free] = step[free]
        self.clock -= self.dt
        turn = ~free | (self.clock <= 0.0)
        self.heading[turn] = self.rng.uniform(-np.pi, np.pi, turn.sum())
        self.clock[turn] = self.period

    def funcTimeAdvance(self):
        return self.dt if self.getStateValue("state") == "MOVE" else float('inf')
