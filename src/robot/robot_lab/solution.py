"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = q
    x = l1 * math.cos(q1) + l2 * math.cos(q1 + q2)
    y = l1 * math.sin(q1) + l2 * math.sin(q1 + q2)

    return np.array([x, y], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    furthest_squared = (l1 + l2)**2
    nearest_squared = (l1 - l2)**2
    distance = x**2 + y**2

    if nearest_squared > distance or distance > furthest_squared: return None

    c = (distance - l1**2 - l2**2) / (2*l1*l2)
    c = np.clip(c, -1.0, 1.0)
    q2 = math.acos(c)

    if elbow_up: q2 = -q2
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))

    return wrap([q1, q2])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ_arr = np.asarray(occ, dtype=bool)
    if radius <= 0:
        return occ_arr.copy()

    r = radius / res
    k = int(math.floor(r + 1e-12))
    out = occ_arr.copy()
    nx, ny = occ_arr.shape

    for di in range(-k, k + 1):
        if abs(di) >= nx:
            continue
        for dj in range(-k, k + 1):
            if abs(dj) >= ny or di * di + dj * dj > r * r + 1e-12:
                continue
            src_i = slice(max(0, -di), nx - max(0, di))
            src_j = slice(max(0, -dj), ny - max(0, dj))
            dst_i = slice(max(0, di), nx - max(0, -di))
            dst_j = slice(max(0, dj), ny - max(0, -dj))
            out[dst_i, dst_j] |= occ_arr[src_i, src_j]

    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    x, y, yaw = pose
    for r, ang in zip(ranges, angles):
        if r >= max_range:
            continue
        theta = yaw + ang
        px = x + r * math.cos(theta)
        py = y + r * math.sin(theta)
        i = int(math.floor((px - spec.x0) / spec.res + 1e-9))
        j = int(math.floor((py - spec.y0) / spec.res + 1e-9))
        if spec.inside((i, j)):
            hits[i, j] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ_arr = np.asarray(occ, dtype=bool)
    nx, ny = occ_arr.shape
    start = (int(start[0]), int(start[1]))
    goal = (int(goal[0]), int(goal[1]))

    def in_bounds(c):
        return 0 <= c[0] < nx and 0 <= c[1] < ny

    if not in_bounds(start) or not in_bounds(goal) or occ_arr[start] or occ_arr[goal]:
        return None, 0

    def octile(a, b):
        dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
        return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)

    neighbors = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
                 (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0))]

    open_heap = [(octile(start, goal), 0.0, start)]
    g_score = {start: 0.0}
    came_from = {}
    closed = set()
    n_expanded = 0

    while open_heap:
        _, g, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        closed.add(cur)
        n_expanded += 1
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path, n_expanded

        ci, cj = cur
        for di, dj, step_cost in neighbors:
            ni, nj = ci + di, cj + dj
            nxt = (ni, nj)
            if not in_bounds(nxt) or occ_arr[nxt] or nxt in closed:
                continue
            if di != 0 and dj != 0 and (occ_arr[ci + di, cj] or occ_arr[ci, cj + dj]):
                continue
            tentative_g = g + step_cost
            if tentative_g < g_score.get(nxt, math.inf):
                g_score[nxt] = tentative_g
                came_from[nxt] = cur
                heapq.heappush(open_heap, (tentative_g + octile(nxt, goal), tentative_g, nxt))

    return None, n_expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start_pt = np.asarray(start, dtype=float)
    goal_pt = np.asarray(goal, dtype=float)
    xmin, ymin, xmax, ymax = bounds

    nodes = np.empty((n_iter + 1, 2), dtype=float)
    nodes[0] = start_pt
    n = 1
    parents = [-1]
    costs = [0.0]
    children = [[]]
    goal_parents = []
    first_iter = None

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        dists = np.linalg.norm(nodes[:n] - sample, axis=1)
        nearest_idx = int(np.argmin(dists))
        nearest = nodes[nearest_idx]
        d = float(dists[nearest_idx])

        if d > step:
            new_pt = nearest + (step / d) * (sample - nearest)
        else:
            new_pt = sample.copy()

        if not is_free(nearest, new_pt):
            continue

        near_dists = np.linalg.norm(nodes[:n] - new_pt, axis=1)
        near_idxs = np.where(near_dists <= radius)[0]

        best_parent = nearest_idx
        best_cost = costs[nearest_idx] + float(np.linalg.norm(new_pt - nearest))
        for idx in near_idxs:
            idx = int(idx)
            if idx == nearest_idx:
                continue
            cand_cost = costs[idx] + float(near_dists[idx])
            if cand_cost < best_cost and is_free(nodes[idx], new_pt):
                best_parent = idx
                best_cost = cand_cost

        new_idx = n
        nodes[new_idx] = new_pt
        parents.append(best_parent)
        costs.append(best_cost)
        children[best_parent].append(new_idx)
        children.append([])
        n += 1

        for idx in near_idxs:
            idx = int(idx)
            if idx == best_parent:
                continue
            rewire_cost = best_cost + float(near_dists[idx])
            if rewire_cost < costs[idx] and is_free(new_pt, nodes[idx]):
                children[parents[idx]].remove(idx)
                parents[idx] = new_idx
                children[new_idx].append(idx)
                delta = rewire_cost - costs[idx]
                stack = [idx]
                while stack:
                    u = stack.pop()
                    costs[u] += delta
                    stack.extend(children[u])

        if float(np.linalg.norm(new_pt - goal_pt)) <= goal_tol and is_free(new_pt, goal_pt):
            goal_parents.append(new_idx)
            if first_iter is None:
                first_iter = it

    if not goal_parents:
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}

    best_gp = min(goal_parents, key=lambda idx: costs[idx] + float(np.linalg.norm(nodes[idx] - goal_pt)))
    total_cost = float(costs[best_gp] + np.linalg.norm(nodes[best_gp] - goal_pt))

    path_pts = []
    cur = best_gp
    while cur != -1:
        path_pts.append(nodes[cur])
        cur = parents[cur]
    path_pts.reverse()
    if np.linalg.norm(path_pts[-1] - goal_pt) > 1e-12:
        path_pts.append(goal_pt.copy())
    else:
        path_pts[-1] = goal_pt.copy()

    return np.asarray(path_pts, dtype=float), {"n_nodes": n, "cost": total_cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = [np.asarray(p, dtype=float) for p in path]
    for _ in range(n_iter):
        if len(pts) <= 2:
            break
        a = int(rng.integers(0, len(pts)))
        b = int(rng.integers(0, len(pts)))
        i, j = (a, b) if a < b else (b, a)
        if j - i < 2:
            continue
        if is_free(pts[i], pts[j]):
            pts = pts[:i + 1] + pts[j:]
    return np.asarray(pts, dtype=float)
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    pts = resample(np.asarray(path, dtype=float), spacing)
    if len(pts) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = pts[:-2], pts[1:-1], pts[2:]
    ab = b - a
    bc = c - b
    ca = a - c
    ac = c - a
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    safe = np.where(denom > 1e-12, denom, 1.0)
    return np.where(denom > 1e-12, 2.0 * cross / safe, 0.0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    x, y, yaw = (float(pose[0]), float(pose[1]), float(pose[2]))
    pts = np.asarray(path, dtype=float)
    n = len(pts)

    end = idx
    arc = 0.0
    while end + 1 < n:
        seg = float(np.hypot(pts[end + 1, 0] - pts[end, 0], pts[end + 1, 1] - pts[end, 1]))
        if arc + seg > 2.0 * lookahead:
            break
        arc += seg
        end += 1

    window = pts[idx:end + 1]
    dists_win = np.hypot(window[:, 0] - x, window[:, 1] - y)
    idx = idx + int(np.argmin(dists_win))

    target = pts[-1]
    for j in range(idx, n):
        if math.hypot(pts[j, 0] - x, pts[j, 1] - y) >= lookahead:
            target = pts[j]
            break

    alpha = float(wrap(math.atan2(target[1] - y, target[0] - x) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = float(w_max * (1.0 if alpha >= 0.0 else -1.0))
    else:
        L = math.hypot(target[0] - x, target[1] - y)
        if L < 1e-9:
            v, w = 0.0, 0.0
        else:
            v = float(v_ref)
            w = 2.0 * v * math.sin(alpha) / L
            if abs(w) > w_max:
                scale = w_max / abs(w)
                w = math.copysign(w_max, w)
                v = v * scale

    return float(v), float(w), int(idx), target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    pts = resample(np.asarray(path, dtype=float), 0.05)
    s0 = world.start if start_pose is None else start_pose
    state = np.array([float(s0[0]), float(s0[1]), float(s0[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]

    idx = 0
    goal_pt = pts[-1]
    n_steps = int(round(max_time / DT))

    for _ in range(n_steps):
        dist_goal = float(np.linalg.norm(state[:2] - goal_pt))
        if dist_goal <= goal_tol:
            return {"status": "goal", "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float)}

        v_cmd = v_ref
        if dist_goal < lookahead:
            v_cmd = max(0.1, v_ref * (dist_goal / lookahead))

        v, w, idx, _ = pure_pursuit(state[:3], pts, idx, lookahead, v_ref=v_cmd)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())

        if world.collides(state[:2]):
            return {"status": "collision", "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float)}

    if float(np.linalg.norm(state[:2] - goal_pt)) <= goal_tol:
        return {"status": "goal", "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float)}
    return {"status": "timeout", "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    hits = np.zeros(spec.shape, dtype=bool)
    rng = np.random.default_rng(seed)

    s0 = world.start
    state = np.array([float(s0[0]), float(s0[1]), float(s0[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    goal_pt = np.asarray(world.goal, dtype=float)

    def to_cell_clamped(xy):
        i = max(0, min(spec.nx - 1, int(math.floor((xy[0] - spec.x0) / spec.res + 1e-9))))
        j = max(0, min(spec.ny - 1, int(math.floor((xy[1] - spec.y0) / spec.res + 1e-9))))
        return (i, j)

    def clear_disc(grid, cell):
        if not grid[cell]:
            return
        r = inflate / res
        k = int(math.floor(r + 1e-12))
        ci, cj = cell
        for di in range(-k, k + 1):
            for dj in range(-k, k + 1):
                if di * di + dj * dj <= r * r + 1e-12:
                    ni, nj = ci + di, cj + dj
                    if spec.inside((ni, nj)):
                        grid[ni, nj] = False

    n_steps = int(round(max_time / DT))
    replan_steps = max(1, int(round(replan_every / DT)))
    n_replans = 0
    pts = None
    idx = 0

    for step_i in range(n_steps):
        dist_goal = float(np.linalg.norm(state[:2] - goal_pt))
        if dist_goal <= goal_tol:
            return {"status": "goal", "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float),
                    "n_replans": n_replans, "map_hits": int(hits.sum())}

        if step_i % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            start_cell = to_cell_clamped(state[:2])
            goal_cell = to_cell_clamped(goal_pt)
            clear_disc(occ_inf, start_cell)
            clear_disc(occ_inf, goal_cell)
            cell_path, _ = astar(occ_inf, start_cell, goal_cell)
            n_replans += 1
            if cell_path is None:
                return {"status": "no_path", "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float),
                        "n_replans": n_replans, "map_hits": int(hits.sum())}
            raw_pts = spec.to_xy(cell_path)
            raw_pts[0] = state[:2]
            raw_pts[-1] = goal_pt
            pts = resample(raw_pts, 0.05)
            idx = 0

        v_cmd = v_ref
        if dist_goal < lookahead:
            v_cmd = max(0.1, v_ref * (dist_goal / lookahead))

        v, w, idx, _ = pure_pursuit(state[:3], pts, idx, lookahead, v_ref=v_cmd)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())

        if world.collides(state[:2]):
            return {"status": "collision", "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float),
                    "n_replans": n_replans, "map_hits": int(hits.sum())}

    status = "goal" if float(np.linalg.norm(state[:2] - goal_pt)) <= goal_tol else "timeout"
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float),
            "n_replans": n_replans, "map_hits": int(hits.sum())}
    # END BONUS
