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
    return np.array([
        l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
        l1 * math.sin(q1) + l2 * math.sin(q1 + q2),
    ], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r = math.hypot(x, y)
    if r < abs(l1 - l2) - 1e-9 or r > l1 + l2 + 1e-9:
        return None
    cos_q2 = max(-1.0, min(1.0, (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
    q2 = -math.acos(cos_q2) if elbow_up else math.acos(cos_q2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, dtype=bool)
    if radius <= 0.0 or not occ.any():
        return occ.copy()
    r_cells = int(math.floor(radius / res + 1e-9))
    r2 = (radius / res) ** 2 + 1e-9
    nx, ny = occ.shape
    out = np.zeros_like(occ)
    lim_i = min(r_cells, nx - 1)
    for di in range(-lim_i, lim_i + 1):
        max_dj = min(int(math.floor(math.sqrt(max(0.0, r2 - di * di)))), ny - 1)
        x_src = slice(max(0, -di), min(nx, nx - di))
        x_dst = slice(max(0, di), min(nx, nx + di))
        for dj in range(-max_dj, max_dj + 1):
            y_src = slice(max(0, -dj), min(ny, ny - dj))
            y_dst = slice(max(0, dj), min(ny, ny + dj))
            out[x_dst, y_dst] |= occ[x_src, y_src]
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
    ranges = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    mask = ranges < max_range
    if mask.any():
        theta = float(pose[2]) + angles[mask]
        px = float(pose[0]) + ranges[mask] * np.cos(theta)
        py = float(pose[1]) + ranges[mask] * np.sin(theta)
        ii = np.floor((px - spec.x0) / spec.res).astype(int)
        jj = np.floor((py - spec.y0) / spec.res).astype(int)
        valid = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
        hits[ii[valid], jj[valid]] = True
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
    occ = np.asarray(occ, dtype=bool)
    nx, ny = occ.shape
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if occ[si, sj] or occ[gi, gj]:
        return None, 0

    occ_flat = occ.ravel().tolist()
    n_total = nx * ny
    closed = bytearray(n_total)
    g_score = [math.inf] * n_total
    parent = [-1] * n_total
    sqrt2 = math.sqrt(2.0)
    sqrt2_m1 = sqrt2 - 1.0
    moves = (
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, sqrt2), (1, -1, sqrt2), (-1, 1, sqrt2), (-1, -1, sqrt2),
    )

    def octile(i: int, j: int) -> float:
        dx = abs(i - gi)
        dy = abs(j - gj)
        return (dx + sqrt2_m1 * dy) if dx > dy else (dy + sqrt2_m1 * dx)

    s_idx = si * ny + sj
    g_idx = gi * ny + gj
    g_score[s_idx] = 0.0
    h0 = octile(si, sj)
    open_heap = [(h0, h0, si, sj)]
    n_expanded = 0

    while open_heap:
        _, _, i, j = heapq.heappop(open_heap)
        idx = i * ny + j
        if closed[idx]:
            continue
        closed[idx] = 1
        n_expanded += 1
        if idx == g_idx:
            path = []
            cur = idx
            while cur != -1:
                path.append((cur // ny, cur % ny))
                cur = parent[cur]
            path.reverse()
            return path, n_expanded

        g_cur = g_score[idx]
        for di, dj, step_cost in moves:
            ni, nj = i + di, j + dj
            if not (0 <= ni < nx and 0 <= nj < ny):
                continue
            nidx = ni * ny + nj
            if occ_flat[nidx] or closed[nidx]:
                continue
            if di != 0 and dj != 0:
                if occ_flat[(i + di) * ny + j] or occ_flat[i * ny + (j + dj)]:
                    continue
            ng = g_cur + step_cost
            if ng < g_score[nidx] - 1e-12:
                g_score[nidx] = ng
                parent[nidx] = idx
                nh = octile(ni, nj)
                heapq.heappush(open_heap, (ng + nh, nh, ni, nj))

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
    pts = np.empty((n_iter + 1, 2), dtype=float)
    pts[0] = np.asarray(start, dtype=float)[:2]
    n = 1
    goal_pt = np.asarray(goal, dtype=float)[:2]
    xmin, ymin, xmax, ymax = (float(v) for v in bounds)
    parents = [-1]
    costs = [0.0]
    children = [set()]
    goal_nodes = []
    first_iter = None
    r2 = radius * radius + 1e-12

    for it in range(n_iter):
        if rng.random() < goal_bias:
            q_rand = goal_pt
        else:
            q_rand = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        d2 = np.sum((pts[:n] - q_rand) ** 2, axis=1)
        near_idx = int(np.argmin(d2))
        q_near = pts[near_idx]
        diff = q_rand - q_near
        dist = float(math.hypot(diff[0], diff[1]))
        if dist <= 1e-12:
            continue
        q_new = q_rand.copy() if dist <= step else q_near + (step / dist) * diff
        if not is_free(q_near, q_new):
            continue

        nd2 = np.sum((pts[:n] - q_new) ** 2, axis=1)
        nbrs = np.flatnonzero(nd2 <= r2)
        nd = np.sqrt(nd2[nbrs])

        best_p = near_idx
        best_c = costs[near_idx] + float(math.hypot(q_new[0] - q_near[0], q_new[1] - q_near[1]))
        for j, dj in zip(nbrs, nd):
            j = int(j)
            if j == near_idx:
                continue
            cand_c = costs[j] + float(dj)
            if cand_c < best_c - 1e-12 and is_free(pts[j], q_new):
                best_p = j
                best_c = cand_c

        new_idx = n
        pts[new_idx] = q_new
        parents.append(best_p)
        costs.append(best_c)
        children.append(set())
        children[best_p].add(new_idx)
        n += 1

        for j, dj in zip(nbrs, nd):
            j = int(j)
            if j == best_p:
                continue
            new_c = best_c + float(dj)
            if new_c < costs[j] - 1e-12 and is_free(q_new, pts[j]):
                old_p = parents[j]
                children[old_p].discard(j)
                parents[j] = new_idx
                children[new_idx].add(j)
                delta = costs[j] - new_c
                stack = [j]
                while stack:
                    cur = stack.pop()
                    costs[cur] -= delta
                    stack.extend(children[cur])

        dg = float(math.hypot(q_new[0] - goal_pt[0], q_new[1] - goal_pt[1]))
        if dg <= goal_tol + 1e-12 and is_free(q_new, goal_pt):
            goal_nodes.append((new_idx, dg))
            if first_iter is None:
                first_iter = it

    if not goal_nodes:
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}

    best_idx, best_dg = min(goal_nodes, key=lambda item: costs[item[0]] + item[1])
    path_pts = []
    cur = best_idx
    while cur != -1:
        path_pts.append(pts[cur])
        cur = parents[cur]
    path_pts.reverse()
    if best_dg > 1e-12:
        path_pts.append(goal_pt.copy())
    else:
        path_pts[-1] = goal_pt.copy()

    path = np.asarray(path_pts, dtype=float)
    total_cost = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))) if len(path) > 1 else 0.0
    return path, {"n_nodes": n, "cost": total_cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.asarray(path, dtype=float).copy()
    for _ in range(n_iter):
        n = len(p)
        if n <= 2:
            break
        i = int(rng.integers(0, n - 2))
        j = int(rng.integers(i + 2, n))
        if is_free(p[i], p[j]):
            p = np.vstack([p[:i + 1], p[j:]])
    return p
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab = b - a
    bc = c - b
    ac = c - a
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    return np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0)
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
    p = np.asarray(path, dtype=float)
    n = len(p)
    idx = max(0, min(int(idx), n - 1))
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    pos = np.array([x, y], dtype=float)

    end = idx
    arc = 0.0
    while end + 1 < n:
        seg = float(math.hypot(p[end + 1, 0] - p[end, 0], p[end + 1, 1] - p[end, 1]))
        if arc + seg > 2.0 * lookahead + 1e-9:
            break
        arc += seg
        end += 1

    d2 = np.sum((p[idx:end + 1] - pos) ** 2, axis=1)
    idx = idx + int(np.argmin(d2))

    dists = np.linalg.norm(p[idx:] - pos, axis=1)
    far = np.flatnonzero(dists >= lookahead)
    t_idx = idx + int(far[0]) if len(far) else n - 1
    target = p[t_idx]

    dx, dy = float(target[0] - x), float(target[1] - y)
    L = math.hypot(dx, dy)
    if L < 1e-9:
        v, w = 0.0, 0.0
    else:
        alpha = float(wrap(math.atan2(dy, dx) - yaw))
        if abs(alpha) > math.pi / 2:
            v = 0.0
            w = float(w_max) if alpha >= 0.0 else -float(w_max)
        else:
            v = float(v_ref)
            w = 2.0 * v * math.sin(alpha) / L
            if abs(w) > w_max:
                scale = float(w_max) / abs(w)
                w = math.copysign(float(w_max), w)
                v *= scale

    return float(v), float(w), int(idx), target.copy()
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
    p = resample(path, 0.05)
    goal = p[-1]
    pose0 = world.start if start_pose is None else start_pose
    state = np.array([float(pose0[0]), float(pose0[1]), float(pose0[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
        return {"status": "goal", "time": 0.0, "traj": np.asarray(traj, dtype=float)}

    idx = 0
    status = "timeout"
    max_steps = int(round(max_time / DT))
    for _ in range(max_steps):
        dist_goal = float(np.linalg.norm(state[:2] - goal))
        v_cmd_ref = max(min(0.1, v_ref), v_ref * dist_goal / lookahead) if dist_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_cmd_ref)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
            break

    traj_arr = np.asarray(traj, dtype=float)
    return {"status": status, "time": float((len(traj_arr) - 1) * DT), "traj": traj_arr}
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
    goal = np.asarray(world.goal, dtype=float)[:2]
    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    n_replans = 0
    status = "timeout"
    max_steps = int(round(max_time / DT))
    replan_steps = max(1, int(round(replan_every / DT)))
    path = None
    idx = 0

    def _clear_disc(grid, cell, radius: float) -> None:
        ci, cj = cell
        r_cells = int(math.floor(radius / res + 1e-9))
        r2 = (radius / res) ** 2 + 1e-9
        i0, i1 = max(0, ci - r_cells), min(spec.nx - 1, ci + r_cells)
        for i in range(i0, i1 + 1):
            dj_max = int(math.floor(math.sqrt(max(0.0, r2 - (i - ci) ** 2))))
            j0, j1 = max(0, cj - dj_max), min(spec.ny - 1, cj + dj_max)
            grid[i, j0:j1 + 1] = False

    for step in range(max_steps):
        if step % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams=n_beams, noise_std=noise_std, rng=rng)
            hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            plan_occ = occ_inf.copy()
            s_cell, g_cell = spec.to_cell(state[:2]), spec.to_cell(goal)
            if spec.inside(s_cell) and plan_occ[s_cell]:
                _clear_disc(plan_occ, s_cell, inflate)
            if spec.inside(g_cell) and plan_occ[g_cell]:
                _clear_disc(plan_occ, g_cell, inflate)
            cells, _ = astar(plan_occ, s_cell, g_cell)
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            raw = spec.to_xy(np.array(cells))
            raw[0] = state[:2]
            raw[-1] = goal
            path = resample(raw, 0.05)
            idx = 0

        dist_goal = float(np.linalg.norm(state[:2] - goal))
        v_cmd_ref = max(min(0.1, v_ref), v_ref * dist_goal / lookahead) if dist_goal < lookahead else v_ref
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_cmd_ref)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
            break

    traj_arr = np.asarray(traj, dtype=float)
    return {
        "status": status,
        "time": float((len(traj_arr) - 1) * DT),
        "traj": traj_arr,
        "n_replans": int(n_replans),
        "map_hits": int(hits.sum()),
    }
    # END BONUS
