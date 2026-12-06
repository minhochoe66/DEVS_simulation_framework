import numpy as np
from scipy.optimize import minimize
from Algorithm.PathPlanning.Local_path.common import rect_distance


class MPCPlanner:
    def __init__(self, config):
        g = config.getConfiguration
        self.n, self.m = g("mpc_prediction_horizon"), g("mpc_control_horizon")
        self.dt = g("predict_time") / self.n
        self.samples, self.k_effort, self.k_obs = g("mpc_samples"), g("mpc_effort_gain"), g("mpc_obstacle_gain")
        self.k_heading = g("mpc_heading_gain")
        self.v_min, self.v_max, self.w_max = g("min_speed"), g("max_speed"), g("max_yaw_rate")
        self.accel, self.yaw_accel = g("max_accel"), g("max_delta_yaw_rate")
        self.dynamic, self.static = g("robot_radius") + g("safety_margin"), g("robot_radius") + g("static_margin")
        self.iterations = g("mpc_iterations")
        self.reach = self.v_max * g("predict_time") + self.dynamic
        self.previous = None

    def rollout(self, pose, u):
        u = np.concatenate([u, np.repeat(u[:, -1:], self.n - self.m, axis=1)], axis=1)
        v, w = np.full(len(u), pose[3]), np.full(len(u), pose[4])
        th, x, y = np.full(len(u), pose[2]), np.full(len(u), pose[0]), np.full(len(u), pose[1])
        xs, ys, ths = np.empty((len(u), self.n)), np.empty((len(u), self.n)), np.empty((len(u), self.n))
        for k in range(self.n):
            v = v + np.clip(u[:, k, 0] - v, -self.accel * self.dt, self.accel * self.dt)
            w = w + np.clip(u[:, k, 1] - w, -self.yaw_accel * self.dt, self.yaw_accel * self.dt)
            th = th + w * self.dt
            x, y = x + v * np.cos(th) * self.dt, y + v * np.sin(th) * self.dt
            xs[:, k], ys[:, k], ths[:, k] = x, y, th
        return xs, ys, ths

    def cost(self, u, pose, ref, goal, obstacles, rects):
        x, y, th = self.rollout(pose, u)
        j = ((x - ref[:, 0]) ** 2 + (y - ref[:, 1]) ** 2).mean(axis=1)
        j += self.k_heading * (1.0 - np.cos(np.arctan2(goal[1] - y, goal[0] - x) - th)).mean(axis=1)
        if len(obstacles):
            t = np.arange(1, self.n + 1)[:, None] * self.dt
            d = np.hypot(x[..., None] - obstacles[:, 0] - t * obstacles[:, 2],
                         y[..., None] - obstacles[:, 1] - t * obstacles[:, 3]) - obstacles[:, 4]
            j += self.k_obs * (np.maximum(self.dynamic - d, 0.0) ** 2).sum(axis=(1, 2))
        if len(rects):
            d = rect_distance(x, y, rects)
            j += self.k_obs * (np.maximum(self.static - d, 0.0) ** 2).sum(axis=(1, 2))
        du = np.diff(np.concatenate([np.repeat(np.array(pose[3:5])[None, None], len(u), 0), u], axis=1), axis=1)
        return j + self.k_effort * (du ** 2).sum(axis=(1, 2))

    def plan(self, pose, goal, obstacles, rects, v_cap):
        e = np.array(goal) - pose[:2]
        dist = np.hypot(*e)
        t = np.arange(1, self.n + 1) * self.dt
        ref = np.array(pose[:2]) + np.outer(np.minimum(v_cap * t, dist), e / max(dist, 1e-9))
        rects = rects[rect_distance(pose[0], pose[1], rects) <= self.reach] if len(rects) else rects
        grid = np.stack(np.meshgrid(np.linspace(self.v_min, v_cap, self.samples),
                                    np.linspace(-self.w_max, self.w_max, self.samples)), -1).reshape(-1, 1, 2)
        candidates = np.repeat(grid, self.m, axis=1)
        if self.previous is not None:
            warm = np.concatenate([self.previous[1:], self.previous[-1:]])
            warm[:, 0] = np.minimum(warm[:, 0], v_cap)
            candidates = np.concatenate([candidates, warm[None]])
        u0 = candidates[int(np.argmin(self.cost(candidates, pose, ref, goal, obstacles, rects)))]
        upper = np.tile([v_cap, self.w_max], self.m)

        def objective(z):
            h = np.where(z + 1e-6 <= upper, 1e-6, -1e-6)
            c = self.cost(np.vstack([z, z + np.diag(h)]).reshape(-1, self.m, 2), pose, ref, goal, obstacles, rects)
            return c[0], (c[1:] - c[0]) / h

        res = minimize(objective, u0.ravel(), jac=True, method="L-BFGS-B",
                       bounds=[(self.v_min, v_cap), (-self.w_max, self.w_max)] * self.m,
                       options={"maxiter": self.iterations})
        self.previous = res.x.reshape(self.m, 2)
        return float(self.previous[0, 0]), float(self.previous[0, 1])
