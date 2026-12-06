import heapq
import math
import numpy as np
from scipy.ndimage import label
from shapely.geometry import LineString
from Algorithm.PathPlanning.Local_path.common import rect_distance

RESOLUTION = 0.5


def walls(size):
    return np.array([[-1, -1, size + 1, 0], [-1, size, size + 1, size + 1], [-1, 0, 0, size], [size, 0, size + 1, size]],
                    float)


def occupancy(rects, size):
    c = np.arange(RESOLUTION / 2, size, RESOLUTION)
    x, y = np.meshgrid(c, c)
    return ((x[..., None] >= rects[:, 0]) & (x[..., None] <= rects[:, 2]) &
            (y[..., None] >= rects[:, 1]) & (y[..., None] <= rects[:, 3])).any(-1).mean()


def free_space(rects, size, clearance):
    c = (np.arange(int(size / RESOLUTION)) + 0.5) * RESOLUTION
    x, y = np.meshgrid(c, c, indexing="ij")
    return (rect_distance(x, y, rects) > clearance).all(-1)


def cell(point, free):
    return tuple(np.clip((np.asarray(point) / RESOLUTION).astype(int), 0, len(free) - 1))


def region(free, point):
    labels = label(free)[0]
    return (labels == labels[cell(point, free)]) & free


def shortest_route(free, start, goal):
    source, target = cell(start, free), cell(goal, free)
    cost, parent, queue = {source: 0.0}, {}, [(0.0, source)]
    while queue:
        d, u = heapq.heappop(queue)
        if u == target:
            route = [u]
            while route[-1] in parent:
                route.append(parent[route[-1]])
            return [((i + 0.5) * RESOLUTION, (j + 0.5) * RESOLUTION) for i, j in reversed(route)]
        if d > cost[u]:
            continue
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            v = (u[0] + di, u[1] + dj)
            if 0 <= v[0] < len(free) and 0 <= v[1] < len(free) and free[v] and d + math.hypot(di, dj) < cost.get(v, math.inf):
                cost[v], parent[v] = d + math.hypot(di, dj), u
                heapq.heappush(queue, (cost[v], v))
    return None


def closest_points(a, b):
    pa, pb = np.empty(2), np.empty(2)
    for k in (0, 1):
        lo, hi = max(a[k], b[k]), min(a[k + 2], b[k + 2])
        if lo <= hi:
            pa[k] = pb[k] = (lo + hi) / 2
        elif a[k + 2] < b[k]:
            pa[k], pb[k] = a[k + 2], b[k]
        else:
            pa[k], pb[k] = a[k], b[k + 2]
    return pa, pb


def blocking_boxes(rects, size, goal, clearance, route, width_limit, block):
    line, candidates = LineString(route), []
    for i in range(len(rects)):
        for j in range(i + 1, len(rects)):
            pa, pb = closest_points(rects[i], rects[j])
            width = math.dist(pa, pb)
            if 0.0 < width <= width_limit and LineString([pa, pb]).intersects(line):
                n = math.ceil(width / block)
                candidates.append((width, [pa + (k + 0.5) / n * (pb - pa) for k in range(n)]))
    candidates.sort(key=lambda c: c[0])
    candidates.append((0.0, [np.array(line.interpolate(0.5, normalized=True).coords[0])]))
    reachable = region(free_space(rects, size, clearance), goal)
    for _, centers in candidates:
        boxes = np.array([[x - block / 2, y - block / 2, x + block / 2, y + block / 2] for x, y in centers])
        free = free_space(np.vstack([rects, boxes]), size, clearance)
        if not (reachable & free & ~region(free, goal)).any():
            return boxes
    return None


def scenario(config, replication, level, obstacles, block, band=None):
    g = config.getConfiguration
    size, start, goal, keep_out = g("mapSize"), tuple(g("start")), tuple(g("goal")), g("keepOut")
    clearance, radius = g("robot_radius") + g("safety_margin"), g("obstacle_radius")
    rng = np.random.default_rng([g("seed"), replication])
    boxes = np.empty((0, 4))
    while True:
        rects = np.empty((0, 4))
        while occupancy(rects, size) < level - 0.005:
            w, h = rng.uniform(*g("boxSize"), 2)
            x, y = rng.uniform(0, size - w), rng.uniform(0, size - h)
            r = np.array([[x, y, x + w, y + h]])
            if min(rect_distance(*start, r)[0], rect_distance(*goal, r)[0]) > keep_out and \
                    occupancy(np.vstack([rects, r]), size) < level + 0.005:
                rects = np.vstack([rects, r])
        rects = np.vstack([rects, walls(size)])
        free = free_space(rects, size, clearance)
        if not region(free, goal)[cell(start, free)]:
            continue
        if block:
            boxes = blocking_boxes(rects, size, goal, clearance, shortest_route(free, start, goal),
                                   g("passageWidth"), g("blockSize"))
        if boxes is not None:
            break
    a, b, points = np.array(start), np.array(goal), []
    while len(points) < obstacles:
        p = rng.uniform(0, size, 2)
        q = a + np.clip(np.dot(p - a, b - a) / np.dot(b - a, b - a), 0.0, 1.0) * (b - a)
        if rect_distance(*p, rects).min() > radius and min(math.dist(p, start), math.dist(p, goal)) > keep_out \
                and (band is None or math.dist(p, q) <= band):
            points.append(p)
    return {'start': start, 'goal': goal, 'rects': rects, 'blocks': boxes, 'obstacles': np.array(points).reshape(-1, 2),
            'rng': np.random.default_rng([g("seed"), replication, obstacles])}
