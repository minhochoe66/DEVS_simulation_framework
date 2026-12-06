import math
import os
import sys
import numpy as np
import gymnasium as gym

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from Environment.EnvironmentLoader import EnvironmentLoader
from Environment.NavigationScenario import scenario
from SharedData.GlobalVar import GlobalVar
from modeling.simulation.PhysicalSystem.atomic.Maneuver import Maneuver
from modeling.simulation.PhysicalSystem.atomic.ObstacleField import ObstacleField
from modeling.simulation.PhysicalSystem.atomic.Global_Planner import GlobalPlanner
from Algorithm.PathPlanning.Local_path.common import perceive, rect_distance, speed_cap
from Algorithm.PathPlanning.Local_path.SAC import observation, scale


def load_configuration():
    return EnvironmentLoader(os.path.join(ROOT, "JSON") + os.sep, ["vehicleInfo", "navigation", "training"]).getConfiguration()


class NavigationEnv(gym.Env):
    def __init__(self, configuration=None):
        self.config = configuration or load_configuration()
        g = self.config.getConfiguration
        self.dt, self.radius = g("dt"), g("robot_radius")
        self.v_max, self.w_max, self.accel = g("max_speed"), g("max_yaw_rate"), g("max_accel")
        self.dynamic, self.static = self.radius + g("safety_margin"), self.radius + g("static_margin")
        self.perception = (g("sensing_range"), math.radians(g("field_of_view")), g("critical_distance"),
                           g("warning_distance"), g("predict_time"))
        self.rays, self.ray_range, self.size = g("sac_rays"), g("sac_ray_range"), g("mapSize")
        self.neighbors, self.sensing = g("sac_neighbors"), g("sensing_range")
        self.levels, self.crowd, self.distance = g("trainingOccupancy"), g("trainingObstacles"), g("trainingDistance")
        self.bands = g("trainingBand")
        self.reward, self.steps = g("trainingReward"), g("trainingSteps")
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (4 + self.rays + 5 * self.neighbors,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        while True:
            start, goal = rng.uniform(3.0, self.size - 3.0, (2, 2))
            if self.distance[0] <= math.dist(start, goal) <= self.distance[1]:
                break
        self.config.addConfiguration("start", start.tolist())
        self.config.addConfiguration("goal", goal.tolist())
        world = scenario(self.config, int(rng.integers(2 ** 31)), float(rng.choice(self.levels)),
                         int(rng.integers(self.crowd[0], self.crowd[1] + 1)), False,
                         self.bands[int(rng.integers(len(self.bands)))])
        self.config.addConfiguration("staticObstacles", [
            {'position': {'x': (r[0] + r[2]) / 2, 'y': (r[1] + r[3]) / 2},
             'boundingBox': {'width': r[2] - r[0], 'height': r[3] - r[1]}} for r in world['rects']])
        vehicle = {'vehicleID': "AMR", 'coordinates': start.tolist(), 'yaw': float(rng.uniform(-math.pi, math.pi))}
        shared = GlobalVar(False, [], [], [{}], [vehicle], 0, 1, self.config)
        planner = GlobalPlanner("AMR_GPP", self.config, shared, "A_star")
        planner.goal = tuple(goal)
        self.path, self.index = planner.plan(), 0
        self.robot = Maneuver("AMR_maneuver", self.config, shared)
        self.field = ObstacleField("OBS", self.config, world['obstacles'], world['rects'], world['rng'])
        self.rects, self.t = world['rects'], 0
        self.remaining = self.left()
        return self.observe(), {}

    def left(self):
        route = [self.robot.pose[:2]] + self.path[self.index:]
        return sum(math.dist(a, b) for a, b in zip(route[:-1], route[1:]))

    def others(self):
        f = self.field
        return np.c_[f.position, f.speed[:, None] * np.c_[np.cos(f.heading), np.sin(f.heading)],
                     np.full(len(f.position), f.radius)]

    def observe(self):
        x, y, yaw, v, w, _ = self.robot.pose
        seen = perceive((x, y, yaw, v), self.others(), *self.perception)
        return observation((x, y, yaw) + self.robot.command, self.path[self.index], seen, self.rects, self.v_max,
                           self.w_max, self.rays, self.ray_range, self.neighbors, self.sensing)

    def clearance(self):
        x, y = self.robot.pose[:2]
        o = self.others()
        dynamic = np.min(np.hypot(o[:, 0] - x, o[:, 1] - y) - o[:, 4]) if len(o) else np.inf
        return dynamic, rect_distance(x, y, self.rects).min()

    def step(self, action):
        cap = speed_cap(self.robot.pose[:3], self.path[self.index:], self.v_max, self.w_max, self.accel, self.radius,
                        self.dt)
        self.robot.command = scale(action, cap, self.w_max)
        self.robot.pose = self.robot.advance(self.dt)
        self.field.robots["AMR"] = (self.robot.pose[0], self.robot.pose[1], self.radius)
        self.field.funcInternalTransition()
        self.t += 1
        while self.index < len(self.path) - 1 and math.dist(self.robot.pose[:2], self.path[self.index]) < self.radius:
            self.index += 1
        remaining = self.left()
        dynamic, static = self.clearance()
        k = self.reward
        reward = k[0] * (self.remaining - remaining) - k[1] - k[2] * (max(self.dynamic - dynamic, 0.0) +
                                                                     max(self.static - static, 0.0))
        self.remaining = remaining
        collided = min(dynamic, static) < self.radius
        arrived = math.dist(self.robot.pose[:2], self.path[-1]) < self.radius
        reward += k[3] * arrived - k[4] * collided
        return self.observe(), float(reward), bool(arrived or collided), self.t >= self.steps, {'arrived': arrived}
