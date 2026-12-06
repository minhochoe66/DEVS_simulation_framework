import numpy as np
from Algorithm.PathPlanning.Local_path.common import rect_distance


def normalize(x):
    span = x.max() - x.min()
    return (x - x.min()) / span if span > 0 else np.zeros_like(x)


class DWAPlanner:
    def __init__(self, config):
        g = config.getConfiguration
        self.dt, self.horizon = g("dt"), g("predict_time")
        self.v_min, self.v_max, self.w_max = g("min_speed"), g("max_speed"), g("max_yaw_rate")
        self.accel, self.yaw_accel = g("max_accel"), g("max_delta_yaw_rate")
        self.v_res, self.w_res = g("v_resolution"), g("yaw_rate_resolution")
        self.k_heading, self.k_clearance, self.k_speed = g("to_goal_cost_gain"), g("obstacle_cost_gain"), g("speed_cost_gain")
        self.dynamic, self.static = g("robot_radius") + g("safety_margin"), g("robot_radius") + g("static_margin")
        self.cap = g("warning_distance")
        self.reach = self.v_max * (self.horizon + self.dt) + self.cap

    def window(self, v, w, v_cap):
        lo = max(self.v_min, v - self.accel * self.dt)
        vs = np.arange(lo, min(v_cap, v + self.accel * self.dt) + 1e-9, self.v_res)
        if vs.size == 0:
            vs = np.array([lo])
        ws = np.arange(max(-self.w_max, w - self.yaw_accel * self.dt),
                       min(self.w_max, w + self.yaw_accel * self.dt) + 1e-9, self.w_res)
        return [a.ravel() for a in np.meshgrid(vs, ws)]

    def rollout(self, pose, v, w):
        t = np.arange(1, int(round(self.horizon / self.dt)) + 2) * self.dt
        th = pose[2] + np.outer(w, t)
        x = pose[0] + np.cumsum(v[:, None] * np.cos(th) * self.dt, axis=1)
        y = pose[1] + np.cumsum(v[:, None] * np.sin(th) * self.dt, axis=1)
        return t, x, y, th

    def plan(self, pose, goal, obstacles, rects, v_cap):
        v, w = self.window(pose[3], pose[4], v_cap)
        t, x, y, th = self.rollout(pose, v, w)
        heading = np.pi - np.abs((np.arctan2(goal[1] - y[:, -1], goal[0] - x[:, -1]) - th[:, -1] + np.pi) % (2 * np.pi) - np.pi)
        rects = rects[rect_distance(pose[0], pose[1], rects) <= self.reach] if len(rects) else rects
        distance = np.concatenate([np.hypot(x[..., None] - obstacles[:, 0] - t[:, None] * obstacles[:, 2],
                                            y[..., None] - obstacles[:, 1] - t[:, None] * obstacles[:, 3]) - obstacles[:, 4],
                                   rect_distance(x, y, rects)], axis=-1)
        now = np.r_[np.hypot(pose[0] - obstacles[:, 0], pose[1] - obstacles[:, 1]) - obstacles[:, 4],
                    rect_distance(pose[0], pose[1], rects)]
        limit = np.r_[np.full(len(obstacles), self.dynamic), np.full(len(rects), self.static)]
        violation = (distance < np.minimum(limit, now - 1e-6)).any(axis=-1)
        feasible = ~violation.any(axis=1)
        if not feasible.any():
            first = np.where(violation.any(axis=1), violation.argmax(axis=1), len(t))
            i = int(np.lexsort((-first, v))[0])
            return float(v[i]), float(w[i])
        clearance = np.clip(distance.min(axis=(1, 2)), 0.0, self.cap) if distance.shape[-1] else np.full(v.size, self.cap)
        score = (self.k_heading * normalize(heading[feasible]) + self.k_clearance * normalize(clearance[feasible])
                 + self.k_speed * normalize(v[feasible]))
        i = int(np.argmax(score))
        return float(v[feasible][i]), float(w[feasible][i])
