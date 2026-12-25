"""Dijkstra, A* and RRT* on the centroid free space, plus line-of-sight shortcutting."""
import heapq
import time

import numpy as np

import config as cfg
from map_setup import path_length

_MOVES = np.array([(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (1, 1), (-1, 1), (1, -1)])


def grid_search(space, use_heuristic):
    """8-connected grid search. use_heuristic=False is Dijkstra, True is A* (Euclidean)."""
    start = tuple(int(round(v)) for v in space.start)
    goal = tuple(int(round(v)) for v in space.goal)
    if not (np.allclose(start, space.start) and np.allclose(goal, space.goal)):
        raise ValueError("grid planners need start and goal on grid points")
    h = (lambda p: float(np.hypot(p[0] - goal[0], p[1] - goal[1]))) if use_heuristic else (lambda p: 0.0)
    g, parent, closed = {start: 0.0}, {}, set()
    heap = [(h(start), start)]
    while heap:
        _, cur = heapq.heappop(heap)
        if cur in closed:                      # stale heap entry
            continue
        closed.add(cur)
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return np.array(path[::-1], float), {"nodes": len(closed), "cost": g[goal]}
        nb = np.array(cur) + _MOVES
        for p, ok in zip(nb, space.segments_free(np.array(cur, float), nb.astype(float))):
            key = (int(p[0]), int(p[1]))
            if not ok or key in closed:
                continue
            new = g[cur] + float(np.hypot(p[0] - cur[0], p[1] - cur[1]))
            if new < g.get(key, np.inf) - 1e-12:
                g[key], parent[key] = new, cur
                heapq.heappush(heap, (new + h(key), key))
    raise RuntimeError("no path found")


def rrt_star(space, seed=cfg.DEFAULT_SEED, iterations=cfg.RRT_ITERATIONS):
    rng = np.random.default_rng(seed)
    pts = np.empty((iterations + 1, 2))
    cost = np.zeros(iterations + 1)
    parent = np.full(iterations + 1, -1)
    children = [[] for _ in range(iterations + 1)]
    pts[0], n = space.start, 1

    for _ in range(iterations):
        target = space.goal if rng.random() < cfg.RRT_GOAL_BIAS else rng.uniform(space.lo, space.hi)
        d = np.linalg.norm(pts[:n] - target, axis=1)
        near = int(d.argmin())
        if d[near] < 1e-9:
            continue
        new = pts[near] + (target - pts[near]) * min(1.0, cfg.RRT_STEP / d[near])
        if not space.segments_free(pts[near], new)[0]:
            continue
        dist = np.linalg.norm(pts[:n] - new, axis=1)
        radius = min(cfg.RRT_GAMMA * np.sqrt(np.log(n + 1) / (n + 1)), cfg.RRT_MAX_RADIUS)
        ids = np.union1d(np.flatnonzero(dist <= radius), [near])
        ids = ids[space.segments_free(pts[ids], new)]
        best = ids[np.argmin(cost[ids] + dist[ids])]
        pts[n], cost[n], parent[n] = new, cost[best] + dist[best], best
        children[best].append(n)

        for i in ids[cost[n] + dist[ids] < cost[ids] - 1e-9]:      # rewire
            delta = cost[n] + dist[i] - cost[i]
            children[parent[i]].remove(i)
            parent[i] = n
            children[n].append(i)
            stack = [i]
            while stack:                                           # update the whole subtree
                k = stack.pop()
                cost[k] += delta
                stack.extend(children[k])
        n += 1

    d = np.linalg.norm(pts[:n] - space.goal, axis=1)
    ids = np.flatnonzero(d <= cfg.RRT_MAX_RADIUS)
    ids = ids[space.segments_free(pts[ids], space.goal)]
    if not len(ids):
        raise RuntimeError(f"RRT* did not reach the goal (seed {seed})")
    k = int(ids[np.argmin(cost[ids] + d[ids])])
    total = float(cost[k] + d[k])
    path = [space.goal]
    while k >= 0:
        path.append(pts[k])
        k = int(parent[k])
    path = np.array(path[::-1])
    keep = np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-9]
    return path[keep], {"nodes": n, "cost": total}


def resample(path, spacing):
    """Points every <= spacing along a polyline, keeping its vertices."""
    out = [path[:1]]
    for a, b in zip(path[:-1], path[1:]):
        k = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
        out.append(a + (b - a) * (np.arange(1, k + 1) / k)[:, None])
    return np.vstack(out)


def shortcut(space, path):
    """Shortest chain of line-of-sight jumps between points of the path (DP on a DAG)."""
    p = resample(path, cfg.SHORTCUT_SPACING)
    best = np.full(len(p), np.inf)
    prev = np.zeros(len(p), int)
    best[0] = 0.0
    for j in range(1, len(p)):
        total = best[:j] + np.linalg.norm(p[:j] - p[j], axis=1)
        for i in np.argsort(total):            # cheapest first; j-1 is always visible
            if space.segments_free(p[i], p[j])[0]:
                best[j], prev[j] = total[i], i
                break
    idx = [len(p) - 1]
    while idx[-1] > 0:
        idx.append(prev[idx[-1]])
    return p[idx[::-1]]


def plan(space, planner=cfg.DEFAULT_PLANNER, seed=cfg.DEFAULT_SEED):
    """Returns raw path, shortcut path and statistics."""
    t0 = time.perf_counter()
    if planner == "dijkstra":
        raw, info = grid_search(space, use_heuristic=False)
    elif planner == "astar":
        raw, info = grid_search(space, use_heuristic=True)
    elif planner == "rrtstar":
        raw, info = rrt_star(space, seed)
    else:
        raise ValueError(f"unknown planner {planner!r}; choose from {cfg.PLANNERS}")
    short = shortcut(space, raw)
    info.update(seconds=time.perf_counter() - t0, raw_length=path_length(raw),
                length=path_length(short))
    return raw, short, info
