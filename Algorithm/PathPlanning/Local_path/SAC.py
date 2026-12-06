import os
import numpy as np
from Algorithm.PathPlanning.Local_path.common import cast_rays


def observation(pose, goal, obstacles, rects, v_max, w_max, rays, ray_range, neighbors, sensing):
    x, y, th, v, w = pose
    dx, dy = goal[0] - x, goal[1] - y
    heading = (np.arctan2(dy, dx) - th + np.pi) % (2 * np.pi) - np.pi
    angles = th + np.arange(rays) * 2 * np.pi / rays
    scan = cast_rays(x, y, angles, rects, obstacles, ray_range) / ray_range
    c, s = np.cos(th), np.sin(th)
    near = np.zeros((neighbors, 5))
    if len(obstacles):
        rx, ry = obstacles[:, 0] - x, obstacles[:, 1] - y
        k = np.argsort(np.hypot(rx, ry))[:neighbors]
        vx, vy = obstacles[k, 2] - v * c, obstacles[k, 3] - v * s
        near[:len(k)] = np.c_[(c * rx[k] + s * ry[k]) / sensing, (c * ry[k] - s * rx[k]) / sensing,
                              (c * vx + s * vy) / v_max, (c * vy - s * vx) / v_max, np.ones(len(k))]
    state = [min(np.hypot(dx, dy), ray_range) / ray_range, heading / np.pi, v / v_max, w / w_max]
    return np.concatenate([state, scan, near.ravel()]).astype(np.float32)


def scale(action, v_cap, w_max):
    return float((action[0] + 1.0) / 2.0 * v_cap), float(action[1] * w_max)


class SACPlanner:
    def __init__(self, config):
        g = config.getConfiguration
        self.v_max, self.w_max = g("max_speed"), g("max_yaw_rate")
        self.rays, self.ray_range = g("sac_rays"), g("sac_ray_range")
        self.neighbors, self.sensing = g("sac_neighbors"), g("sensing_range")
        weights = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), g("sac_policy")))
        self.layers = [(weights[f"w{i}"], weights[f"b{i}"]) for i in range(len(weights.files) // 2)]

    def plan(self, pose, goal, obstacles, rects, v_cap):
        h = observation(pose, goal, obstacles, rects, self.v_max, self.w_max, self.rays, self.ray_range,
                        self.neighbors, self.sensing)
        for i, (w, b) in enumerate(self.layers):
            h = h @ w.T + b
            h = np.maximum(h, 0.0) if i < len(self.layers) - 1 else np.tanh(h)
        return scale(h, v_cap, self.w_max)
