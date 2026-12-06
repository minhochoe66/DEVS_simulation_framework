import math
import numpy as np


def rect_distance(px, py, rects):
    if len(rects) == 0:
        return np.full(np.shape(px) + (0,), np.inf)
    px = np.asarray(px)[..., None]
    py = np.asarray(py)[..., None]
    dx = np.maximum(np.maximum(rects[:, 0] - px, 0.0), px - rects[:, 2])
    dy = np.maximum(np.maximum(rects[:, 1] - py, 0.0), py - rects[:, 3])
    return np.hypot(dx, dy)


def cast_rays(x, y, angles, rects, circles, max_range):
    c, s = np.cos(angles), np.sin(angles)
    dist = np.full(len(angles), float(max_range))
    if len(rects):
        with np.errstate(divide="ignore", invalid="ignore"):
            t1x = (rects[:, 0][None] - x) / c[:, None]
            t2x = (rects[:, 2][None] - x) / c[:, None]
            t1y = (rects[:, 1][None] - y) / s[:, None]
            t2y = (rects[:, 3][None] - y) / s[:, None]
        tmin = np.maximum(np.minimum(t1x, t2x), np.minimum(t1y, t2y))
        tmax = np.minimum(np.maximum(t1x, t2x), np.maximum(t1y, t2y))
        hit = (tmax >= np.maximum(tmin, 0.0))
        t = np.where(hit, np.maximum(tmin, 0.0), np.inf)
        dist = np.minimum(dist, np.nanmin(np.where(np.isnan(t), np.inf, t), axis=1))
    if len(circles):
        ox, oy, r = circles[:, 0] - x, circles[:, 1] - y, circles[:, 4]
        b = ox[None] * c[:, None] + oy[None] * s[:, None]
        disc = b ** 2 - (ox ** 2 + oy ** 2 - r ** 2)[None]
        t = b - np.sqrt(np.maximum(disc, 0.0))
        t = np.where((disc >= 0.0) & (b > 0.0), np.maximum(t, 0.0), np.inf)
        dist = np.minimum(dist, t.min(axis=1))
    return dist


def perceive(pose, others, sensing, fov, critical, warning, horizon):
    others = np.asarray(others, float).reshape(-1, 5)
    x, y, yaw, v = pose[:4]
    dx, dy = others[:, 0] - x, others[:, 1] - y
    distance = np.hypot(dx, dy)
    bearing = np.abs((np.arctan2(dy, dx) - yaw + np.pi) % (2 * np.pi) - np.pi)
    rvx, rvy = others[:, 2] - v * np.cos(yaw), others[:, 3] - v * np.sin(yaw)
    ahead = np.hypot(dx + rvx * horizon, dy + rvy * horizon)
    risk = (distance < critical) | (ahead < critical) | ((dx * rvx + dy * rvy < 0) & (distance < warning))
    return others[(distance <= sensing) & (bearing <= fov / 2) & risk]


def speed_cap(pose, path, v_max, w_max, accel, tolerance, period):
    x, y, yaw = pose[:3]
    gx, gy = path[0]
    distance = math.hypot(gx - x, gy - y)
    remaining = distance + sum(math.dist(a, b) for a, b in zip(path[:-1], path[1:]))
    turn = abs(math.sin((math.atan2(gy - y, gx - x) - yaw + math.pi) % (2 * math.pi) - math.pi))
    cap = min(v_max, math.sqrt(2.0 * accel * max(remaining - tolerance, 0.0)),
              w_max * distance / (2.0 * turn) if turn > 1e-6 else v_max)
    return max(cap, accel * period)
