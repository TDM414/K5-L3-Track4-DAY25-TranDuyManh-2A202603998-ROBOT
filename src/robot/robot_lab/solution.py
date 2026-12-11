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
    q1, q2 = float(q[0]), float(q[1])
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
    cos_q2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if cos_q2 < -1.0 - 1e-9 or cos_q2 > 1.0 + 1e-9:
        return None
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    q2_mag = math.acos(cos_q2)
    q2 = -q2_mag if elbow_up else q2_mag
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ_arr = np.asarray(occ, dtype=bool)
    if radius <= 0.0:
        return occ_arr.copy()
    out = occ_arr.copy()
    nx, ny = occ_arr.shape
    r_cells = int(math.ceil(radius / res))
    r2 = radius * radius + 1e-12
    for di in range(-r_cells, r_cells + 1):
        for dj in range(-r_cells, r_cells + 1):
            if di == 0 and dj == 0:
                continue
            if (di * res) ** 2 + (dj * res) ** 2 > r2:
                continue
            src_i = slice(max(0, -di), nx - max(0, di))
            dst_i = slice(max(0, di), nx - max(0, -di))
            src_j = slice(max(0, -dj), ny - max(0, dj))
            dst_j = slice(max(0, dj), ny - max(0, -dj))
            if src_i.start < src_i.stop and src_j.start < src_j.stop:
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
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, dtype=bool).copy()
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(angles, dtype=float)
    mask = r < max_range
    if np.any(mask):
        theta = float(pose[2]) + a[mask]
        px = float(pose[0]) + r[mask] * np.cos(theta)
        py = float(pose[1]) + r[mask] * np.sin(theta)
        ii = np.floor((px - spec.x0) / spec.res).astype(int)
        jj = np.floor((py - spec.y0) / spec.res).astype(int)
        inside = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
        hits[ii[inside], jj[inside]] = True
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
    sx, sy = int(start[0]), int(start[1])
    gx, gy = int(goal[0]), int(goal[1])
    if not (0 <= sx < nx and 0 <= sy < ny and 0 <= gx < nx and 0 <= gy < ny):
        return None, 0
    if occ_arr[sx, sy] or occ_arr[gx, gy]:
        return None, 0

    sqrt2 = math.sqrt(2.0)
    def h(i: int, j: int) -> float:
        dx = abs(i - gx)
        dy = abs(j - gy)
        return max(dx, dy) + (sqrt2 - 1.0) * min(dx, dy)

    g_score = np.full((nx, ny), math.inf, dtype=float)
    g_score[sx, sy] = 0.0
    closed = np.zeros((nx, ny), dtype=bool)
    parent: dict[tuple[int, int], tuple[int, int]] = {}
    h0 = h(sx, sy)
    heap: list[tuple[float, float, int, int]] = [(h0, h0, sx, sy)]
    n_expanded = 0
    dirs = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, sqrt2), (1, -1, sqrt2), (-1, 1, sqrt2), (-1, -1, sqrt2))

    while heap:
        _, _, i, j = heapq.heappop(heap)
        if closed[i, j]:
            continue
        closed[i, j] = True
        n_expanded += 1
        if (i, j) == (gx, gy):
            path = [(gx, gy)]
            cur = (gx, gy)
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            path.reverse()
            return path, n_expanded

        g_cur = g_score[i, j]
        for di, dj, cost in dirs:
            ni, nj = i + di, j + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or closed[ni, nj] or occ_arr[ni, nj]:
                continue
            if di != 0 and dj != 0 and (occ_arr[i + di, j] or occ_arr[i, j + dj]):
                continue
            ng = g_cur + cost
            if ng < g_score[ni, nj] - 1e-12:
                g_score[ni, nj] = ng
                parent[(ni, nj)] = (i, j)
                nh = h(ni, nj)
                heapq.heappush(heap, (ng + nh, nh, ni, nj))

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
    xmin, ymin, xmax, ymax = (float(v) for v in bounds)
    start_pt = np.asarray(start, dtype=float)[:2]
    goal_pt = np.asarray(goal, dtype=float)[:2]

    nodes = np.empty((n_iter + 1, 2), dtype=float)
    nodes[0] = start_pt
    parent = np.full(n_iter + 1, -1, dtype=int)
    costs = np.zeros(n_iter + 1, dtype=float)
    children: list[list[int]] = [[] for _ in range(n_iter + 1)]
    n = 1
    goal_nbrs: list[int] = []
    first_iter: int | None = None

    def propagate(u: int, delta: float) -> None:
        stack = list(children[u])
        while stack:
            c = stack.pop()
            costs[c] -= delta
            stack.extend(children[c])

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        pts = nodes[:n]
        dists = np.hypot(pts[:, 0] - sample[0], pts[:, 1] - sample[1])
        nearest_idx = int(np.argmin(dists))
        d_near = float(dists[nearest_idx])
        if d_near <= 1e-12:
            continue

        if d_near > step:
            new_pt = pts[nearest_idx] + (step / d_near) * (sample - pts[nearest_idx])
        else:
            new_pt = sample.copy()

        if not is_free(pts[nearest_idx], new_pt):
            continue

        d_new = np.hypot(pts[:, 0] - new_pt[0], pts[:, 1] - new_pt[1])
        nbrs = np.flatnonzero(d_new <= radius)

        best_parent = nearest_idx
        best_cost = float(costs[nearest_idx] + d_new[nearest_idx])
        for nb in nbrs:
            nb_i = int(nb)
            cand = float(costs[nb_i] + d_new[nb_i])
            if cand + 1e-12 < best_cost and is_free(pts[nb_i], new_pt):
                best_parent = nb_i
                best_cost = cand

        new_idx = n
        nodes[new_idx] = new_pt
        parent[new_idx] = best_parent
        costs[new_idx] = best_cost
        children[best_parent].append(new_idx)
        n += 1

        for nb in nbrs:
            nb_i = int(nb)
            if nb_i == best_parent:
                continue
            cand = float(best_cost + d_new[nb_i])
            if cand + 1e-12 < costs[nb_i] and is_free(new_pt, pts[nb_i]):
                old_p = int(parent[nb_i])
                if old_p >= 0:
                    children[old_p].remove(nb_i)
                parent[nb_i] = new_idx
                children[new_idx].append(nb_i)
                delta = float(costs[nb_i] - cand)
                costs[nb_i] = cand
                propagate(nb_i, delta)

        if float(np.hypot(new_pt[0] - goal_pt[0], new_pt[1] - goal_pt[1])) <= goal_tol and is_free(new_pt, goal_pt):
            goal_nbrs.append(new_idx)
            if first_iter is None:
                first_iter = it

    if not goal_nbrs:
        return None, {"n_nodes": int(n), "cost": math.inf, "first_iter": None}

    best_u = min(
        goal_nbrs,
        key=lambda u: float(costs[u] + math.hypot(nodes[u, 0] - goal_pt[0], nodes[u, 1] - goal_pt[1])),
    )
    chain = []
    cur = best_u
    while cur != -1:
        chain.append(nodes[cur])
        cur = int(parent[cur])
    chain.reverse()
    if float(np.linalg.norm(chain[-1] - goal_pt)) > 1e-9:
        chain.append(goal_pt)
    else:
        chain[-1] = goal_pt
    path = np.asarray(chain, dtype=float)
    total_cost = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": int(n), "cost": total_cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = np.asarray(path, dtype=float).copy()
    for _ in range(n_iter):
        if len(pts) <= 2:
            break
        i = int(rng.integers(0, len(pts)))
        j = int(rng.integers(0, len(pts)))
        if i > j:
            i, j = j, i
        if j - i >= 2 and is_free(pts[i], pts[j]):
            pts = np.concatenate([pts[:i + 1], pts[j:]], axis=0)
    return pts
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    pts = resample(path, spacing)
    if len(pts) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = pts[:-2], pts[1:-1], pts[2:]
    ab = b - a
    bc = c - b
    ca = a - c
    cross = ab[:, 0] * (c[:, 1] - a[:, 1]) - ab[:, 1] * (c[:, 0] - a[:, 0])
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    k = np.zeros(len(a), dtype=float)
    valid = denom > 1e-18
    k[valid] = 2.0 * cross[valid] / denom[valid]
    return k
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
    pts = np.asarray(path, dtype=float)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    n = len(pts)
    idx = max(0, min(int(idx), n - 1))

    s_acc = 0.0
    end_idx = idx
    max_win = 2.0 * lookahead + 1e-9
    while end_idx + 1 < n:
        step_d = float(math.hypot(pts[end_idx + 1, 0] - pts[end_idx, 0], pts[end_idx + 1, 1] - pts[end_idx, 1]))
        if s_acc + step_d > max_win:
            break
        s_acc += step_d
        end_idx += 1

    win = pts[idx:end_idx + 1]
    d_win = np.hypot(win[:, 0] - x, win[:, 1] - y)
    idx = idx + int(np.argmin(d_win))

    target = pts[-1]
    for k in range(idx, n):
        if math.hypot(pts[k, 0] - x, pts[k, 1] - y) >= lookahead:
            target = pts[k]
            break

    dx = float(target[0]) - x
    dy = float(target[1]) - y
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return 0.0, 0.0, idx, np.asarray(target, dtype=float)

    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = w_max if alpha >= 0.0 else -w_max
    else:
        v = float(v_ref)
        w = 2.0 * v * math.sin(alpha) / L
        if abs(w) > w_max:
            scale = w_max / abs(w)
            w = math.copysign(w_max, w)
            v *= scale
    return float(v), float(w), int(idx), np.asarray(target, dtype=float)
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
    pts = resample(path, 0.05)
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(wrap(sp[2])), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    goal_pt = pts[-1]
    idx = 0
    max_steps = int(round(max_time / DT))

    if float(np.linalg.norm(state[:2] - goal_pt)) <= goal_tol:
        return {"status": "goal", "time": 0.0, "traj": np.asarray(traj, dtype=float)}

    status = "timeout"
    for _ in range(max_steps):
        d_goal = float(np.linalg.norm(state[:2] - goal_pt))
        v_cmd_ref = min(v_ref, max(0.1, v_ref * d_goal / lookahead)) if d_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], pts, idx, lookahead, v_cmd_ref)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.linalg.norm(state[:2] - goal_pt)) <= goal_tol:
            status = "goal"
            break

    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float)}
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

    state = np.array([float(world.start[0]), float(world.start[1]), float(wrap(world.start[2])), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    goal_pt = np.asarray(world.goal, dtype=float)

    def clear_disc(grid: np.ndarray, center_xy) -> None:
        c = spec.to_cell(center_xy)
        if not spec.inside(c) or not grid[c]:
            return
        r_cells = int(math.ceil(inflate / res))
        i_lo, i_hi = max(0, c[0] - r_cells), min(spec.nx, c[0] + r_cells + 1)
        j_lo, j_hi = max(0, c[1] - r_cells), min(spec.ny, c[1] + r_cells + 1)
        ii = np.arange(i_lo, i_hi)[:, None]
        jj = np.arange(j_lo, j_hi)[None, :]
        cx, cy = spec.to_xy(c)
        px = spec.x0 + (ii + 0.5) * res
        py = spec.y0 + (jj + 0.5) * res
        mask = (px - cx) ** 2 + (py - cy) ** 2 <= inflate ** 2 + 1e-12
        grid[i_lo:i_hi, j_lo:j_hi][mask] = False

    replan_steps = max(1, int(round(replan_every / DT)))
    max_steps = int(round(max_time / DT))
    n_replans = 0
    path = None
    idx = 0
    status = "timeout"

    if float(np.linalg.norm(state[:2] - goal_pt)) <= goal_tol:
        return {"status": "goal", "time": 0.0, "traj": np.asarray(traj, dtype=float),
                "n_replans": 0, "map_hits": 0}

    for step_idx in range(max_steps):
        if step_idx % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams=n_beams, noise_std=noise_std, rng=rng)
            hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            clear_disc(occ_inf, state[:2])
            clear_disc(occ_inf, goal_pt)
            cells, _ = astar(occ_inf, spec.to_cell(state[:2]), spec.to_cell(goal_pt))
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            path = spec.to_xy(np.array(cells))
            path[0] = state[:2]
            path[-1] = goal_pt
            path = resample(path, 0.05)
            idx = 0

        d_goal = float(np.linalg.norm(state[:2] - goal_pt))
        v_cmd_ref = min(v_ref, max(0.1, v_ref * d_goal / lookahead)) if d_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_cmd_ref)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.linalg.norm(state[:2] - goal_pt)) <= goal_tol:
            status = "goal"
            break

    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.asarray(traj, dtype=float),
            "n_replans": int(n_replans), "map_hits": int(hits.sum())}
    # END BONUS
