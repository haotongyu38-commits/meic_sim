"""Plan a ramp-lane path in a sampled 2.5D elevation map.

The caller selects the surveyed/training corridor and supplies heights in map
coordinates. Unknown support is inadmissible. This planner uses a single
height per cell and therefore excludes stairs and stacked surfaces.
"""

import heapq
import math

import numpy as np


def plan_ramp_lane(route, sample_height, *, resolution=.05):
    limit = route.limit - route.breadth / 2 - route.uncertainty
    if not 0 < resolution <= .10 or limit <= 0:
        raise ValueError("invalid ramp lane or grid resolution")
    n = max(1, int(math.floor(limit / resolution + 1e-9)))
    s_values = np.linspace(-route.staging, route.run + .5,
                           math.ceil((route.run + .5 + route.staging) / resolution) + 1)
    y_values = np.arange(-n, n + 1) * min(resolution, limit / n)
    local = np.full((len(s_values), len(y_values)), np.nan)
    cache = {}

    def height(s, y):
        key = (round(s, 6), round(y, 6))
        if key not in cache:
            x, yy = route.origin[:2] + route.axes.T @ np.array(key)
            z = sample_height(float(x), float(yy))
            cache[key] = float(z) if z is not None else np.nan
        return cache[key]

    for i, s in enumerate(s_values):
        for j, y in enumerate(y_values):
            z = height(s, y)
            if not math.isfinite(z):
                continue
            # Nine probes cover the front/rear, middle and both sides of the
            # aligned rectangular footprint. Match the longitudinal grade,
            # and reject unknown ground and unexpected drops/obstacles.
            supported = True
            for ds in (-route.length/2, 0., route.length/2):
                for dy in (-route.breadth/2, 0., route.breadth/2):
                    dz = height(s + ds, y + dy) - z
                    expected = float(route.surface(s + ds) - route.surface(s))
                    if not math.isfinite(dz) or abs(dz - expected) > .045:
                        supported = False
            if supported:
                local[i, j] = z

    start, goal = (0, n), (len(s_values)-1, n)
    if not np.isfinite(local[start]) or not np.isfinite(local[goal]):
        raise ValueError("ramp start or goal lacks footprint support")
    parent = {}
    best = {start: 0.}
    queue = [(0., 0., start)]
    while queue:
        _, cost, node = heapq.heappop(queue)
        if cost > best[node]:
            continue
        if node == goal:
            break
        i, j = node
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            dest = a, b = i + di, j + dj
            if not (0 <= a < len(s_values) and 0 <= b < len(y_values) and np.isfinite(local[dest])):
                continue
            if di and dj and not (np.isfinite(local[a, j]) and np.isfinite(local[i, b])):
                continue
            d = math.hypot(s_values[a] - s_values[i], y_values[b] - y_values[j])
            dz = abs(local[dest] - local[node])
            if dz > .28 * d + .007:
                continue
            g = cost + math.hypot(d, dz) * (1. + 6. * abs(y_values[b]))
            if g < best.get(dest, math.inf):
                parent[dest], best[dest] = node, g
                heuristic = abs(s_values[-1] - s_values[a])
                heapq.heappush(queue, (g + heuristic, g, dest))
    if goal not in best:
        raise ValueError("no connected, footprint-supported path in the ramp lane")
    path = [goal]
    while path[-1] != start:
        path.append(parent[path[-1]])
    points = []
    for i, j in reversed(path):
        x, y = route.origin[:2] + route.axes.T @ np.array([s_values[i], y_values[j]])
        points.append([float(x), float(y), float(local[i, j])])
    elevation = []
    for (s, y), z in cache.items():
        if math.isfinite(z):
            x, yy = route.origin[:2] + route.axes.T @ np.array([s, y])
            elevation.append([float(x), float(yy), z])
    return points, elevation
