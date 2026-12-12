"""Occupancy-grid analysis: reachable space, frontier clusters, goals and information gain.

ROS-free (NumPy + OpenCV only) so it can be unit-tested offline.  No per-cell
Python loops: every per-cell operation is an OpenCV / NumPy call.
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np


@dataclass
class Grid:
    """Occupancy grid: data[row, col] with -1 unknown, 0..100 occupancy."""

    data: np.ndarray
    res: float
    ox: float
    oy: float

    @property
    def shape(self):
        return self.data.shape

    def w2c(self, x, y):
        """World (x, y) -> (row, col)."""
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def c2w(self, r, c):
        """Cell (row, col) -> world (x, y) of the cell centre."""
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def inside(self, r, c):
        return 0 <= r < self.data.shape[0] and 0 <= c < self.data.shape[1]


@dataclass
class FrontierParams:
    free_threshold: int = 25
    occupied_threshold: int = 65
    robot_radius: float = 0.30          # passage clearance: half width 0.238 + margin (no squeezing)
    safety_margin: float = 0.05
    preferred_clearance: float = 0.50
    min_frontier_length: float = 0.30
    max_frontier_length: float = 2.0
    min_unknown_region_cells: int = 12
    goal_search_radius: float = 1.2
    gain_radius: float = 3.0
    min_gain_m2: float = 0.50
    min_inaccessible_area_m2: float = 1.0
    goal_clearance: float = 0.50        # turning radius 0.354 + goal tolerance 0.15: room to turn wherever it stops
    # furniture: a 2D lidar sees only the legs of tables and chairs.  Goals with >= max_legs_near_goal
    # small obstacles (<= leg_max_cells cells) within leg_radius are under / among furniture: rejected,
    # the area is observed from outside instead.  0 disables the rule.
    leg_max_cells: int = 8
    leg_radius: float = 0.8
    max_legs_near_goal: int = 3
    # viewpoint fallback: a frontier with no safe goal nearby (inside furniture, behind a tight gap) is
    # observed from a safe reachable cell up to view_radius away with a clear line of sight (rays may
    # pass at most view_max_hits occupied cells, i.e. between thin legs).  0 disables it.
    view_radius: float = 3.5
    view_max_hits: int = 1
    view_min_gain: float = 1.0


@dataclass
class Frontier:
    id: int
    cells: np.ndarray                 # (N, 2) rows/cols of the cluster
    centroid: tuple                   # world x, y
    length: float                     # metres (cell count * resolution)
    goal: tuple = None                # world x, y, yaw - None when no safe reachable goal exists
    goal_cell: tuple = None
    clearance: float = 0.0            # obstacle clearance at the goal (m)
    gain: float = 0.0                 # m^2 of unknown space expected to be revealed
    portal: bool = False              # doorway-like opening (both ends touch walls)
    viewpoint: bool = False           # goal observes the frontier from a distance (no safe goal next to it)
    room: int = 0
    # filled in by the scorer / mission layer
    path_length: float = float('nan')
    difficulty: float = 0.0
    score: float = 0.0
    status: str = 'eligible'          # eligible | blacklisted | unreachable | small
    terms: dict = field(default_factory=dict)


@dataclass
class Analysis:
    grid: Grid
    free: np.ndarray
    unknown: np.ndarray
    occupied: np.ndarray
    clearance: np.ndarray             # metres to the nearest occupied cell
    reach: np.ndarray                 # safe free cells connected to the robot
    accessible: np.ndarray            # free cells within a robot radius of `reach` (through free space)
    legs: np.ndarray                  # number of leg-like obstacles within leg_radius of each cell
    robot_cell: tuple
    frontiers: list
    explored_area: float
    boundary_closure: float
    frontier_cell_count: int


_K3 = np.ones((3, 3), np.uint8)


def _disk(radius_cells):
    r = max(1, int(round(radius_cells)))
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))


def classify(grid, p):
    d = grid.data
    unknown = d < 0
    occupied = d >= p.occupied_threshold
    free = (d >= 0) & (d < p.free_threshold)
    return free, unknown, occupied


def remove_unknown_specks(free, unknown, min_cells):
    """Treat small unknown regions as free.

    Ray gaps between lidar beams leave tiny unknown islands inside observed space;
    they are not worth a visit and would create spurious frontiers.
    """
    if min_cells <= 0:
        return free, unknown
    u8 = unknown.astype(np.uint8)
    # thin streaks (the gaps between neighbouring lidar rays at long range) are up to a few
    # cells wide and usually connected to the big unknown outside: remove them by opening
    opened = cv2.morphologyEx(u8, cv2.MORPH_OPEN, _disk(2))
    thin = unknown & (opened == 0)
    free, unknown = free | thin, unknown & ~thin
    n, labels, stats, _ = cv2.connectedComponentsWithStats(unknown.astype(np.uint8), connectivity=4)
    if n <= 1:
        return free, unknown
    small = stats[:, cv2.CC_STAT_AREA] < min_cells
    small[0] = False
    speck = small[labels]
    return free | speck, unknown & ~speck


def reachable_region(safe, robot_cell, grid, search_radius_m=1.0, free=None):
    """Safe cells the robot can reach: every component of `safe` that touches the disc of radius
    `search_radius_m` around the robot (through free space, if `free` is given).

    Seeding from one component only is fragile: a robot standing in a doorway, next to furniture or
    beside a person sees several small safe components around it, and picking the nearest one can
    make the whole building look unreachable."""
    n, labels = cv2.connectedComponents(safe.astype(np.uint8), connectivity=8)
    r, c = robot_cell
    h, w = safe.shape
    if not (0 <= r < h and 0 <= c < w):
        return np.zeros_like(safe)
    k = int(search_radius_m / grid.res)
    r0, r1, c0, c1 = max(0, r - k), min(h, r + k + 1), max(0, c - k), min(w, c + k + 1)
    win = labels[r0:r1, c0:c1]
    yy, xx = np.ogrid[r0:r1, c0:c1]
    disc = (yy - r) ** 2 + (xx - c) ** 2 <= k * k
    if free is not None:
        # only components connected to the robot through free space inside the disc
        _, fl = cv2.connectedComponents((free[r0:r1, c0:c1] | safe[r0:r1, c0:c1]).astype(np.uint8), connectivity=8)
        own = fl[r - r0, c - c0]
        if own > 0:
            disc &= fl == own
    labs = np.unique(win[disc & (win > 0)])
    if not len(labs):
        return np.zeros_like(safe)
    return np.isin(labels, labs)


def _split_cluster(cells, res, max_len):
    """Split a long cluster into pieces along its principal axis."""
    n_parts = int(math.ceil(len(cells) * res / max_len))
    if n_parts <= 1 or len(cells) < 4:
        return [cells]
    pts = cells.astype(np.float32)
    mean = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - mean, full_matrices=False)
    proj = (pts - mean) @ vt[0]
    order = np.argsort(proj)
    return [cells[idx] for idx in np.array_split(order, n_parts) if len(idx)]


def analyze(grid, robot_xy, p):
    """Run the full frontier pipeline on one map."""
    res = grid.res
    h, w = grid.shape
    free, unknown, occupied = classify(grid, p)
    free, unknown = remove_unknown_specks(free, unknown, p.min_unknown_region_cells)

    clearance = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5) * res
    safe = free & (clearance >= p.robot_radius + p.safety_margin)
    robot_cell = grid.w2c(*robot_xy)
    reach = reachable_region(safe, robot_cell, grid, free=free)

    # frontier cells: free cells next to unknown, close to where the robot can actually stand
    near_unknown = cv2.dilate(unknown.astype(np.uint8), _K3) > 0
    # band: free cells within about one robot radius of the reachable region, measured through
    # free space (a geodesic dilation, so it does not jump across thin walls)
    band = reach.astype(np.uint8)
    free8 = free.astype(np.uint8)
    for _ in range(int((p.robot_radius + p.safety_margin) / res) + 2):
        band = cv2.dilate(band, _K3) & free8
    band = band > 0
    all_frontier = free & near_unknown
    fmask = all_frontier & band
    # frontier cells the robot cannot get close to (seen through a gap that is too narrow, ...)
    far_mask = all_frontier & ~band

    frontiers = []
    min_cells = max(2, int(p.min_frontier_length / res))
    occ_near = cv2.dilate(occupied.astype(np.uint8), _disk(3)) > 0
    legs = leg_density(occupied, res, p)
    fid = 0
    # free regions the robot cannot enter; tiny ones are ray leaks through wall joints, not rooms
    _, out_lab, out_stats, _ = cv2.connectedComponentsWithStats(
        (free & ~band).astype(np.uint8), connectivity=8)
    out_big = out_stats[:, cv2.CC_STAT_AREA] * res * res >= p.min_inaccessible_area_m2
    out_big[0] = False
    far_mask &= out_big[out_lab]
    for mask, accessible in ((fmask, True), (far_mask, False)):
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        for lab in range(1, n):
            if stats[lab, cv2.CC_STAT_AREA] < min_cells:
                continue
            x0, y0 = stats[lab, cv2.CC_STAT_LEFT], stats[lab, cv2.CC_STAT_TOP]
            ww, hh = stats[lab, cv2.CC_STAT_WIDTH], stats[lab, cv2.CC_STAT_HEIGHT]
            rr, cc = np.nonzero(labels[y0:y0 + hh, x0:x0 + ww] == lab)
            cells = np.stack([rr + y0, cc + x0], axis=1)
            for part in _split_cluster(cells, res, p.max_frontier_length):
                if len(part) < min_cells:
                    continue
                f = _build_frontier(fid, part, grid, free, unknown,
                                    reach if accessible else np.zeros_like(reach),
                                    clearance, occ_near, p, legs, occupied, reach)
                if f.goal is None and f.gain < p.min_gain_m2:
                    continue                      # nothing worth reporting behind it
                fid += 1
                frontiers.append(f)

    known_free = int(free.sum())
    occ_boundary = int((occupied & (cv2.dilate(free.astype(np.uint8), _K3) > 0)).sum())
    fcount = int(all_frontier.sum())
    closure = occ_boundary / float(occ_boundary + fcount) if (occ_boundary + fcount) else 0.0
    return Analysis(grid, free, unknown, occupied, clearance, reach, band, legs, robot_cell, frontiers,
                    known_free * res * res, closure, fcount)


def leg_density(occupied, res, p):
    """Count of small, isolated obstacles (table / chair legs, poles) within p.leg_radius of each cell."""
    if p.max_legs_near_goal <= 0:
        return np.zeros(occupied.shape, np.uint8)
    # close 0.1 m gaps first: a wall or shelf face drawn as short fragments must not count as legs
    # (chair legs are ~0.38 m apart and stay separate)
    merged = cv2.morphologyEx(occupied.astype(np.uint8), cv2.MORPH_CLOSE, _disk(2))
    n, _, stats, cents = cv2.connectedComponentsWithStats(merged, connectivity=8)
    small = (stats[1:, cv2.CC_STAT_AREA] <= p.leg_max_cells + 12) & \
            (np.maximum(stats[1:, cv2.CC_STAT_WIDTH], stats[1:, cv2.CC_STAT_HEIGHT]) <= 5)
    pts = np.zeros(occupied.shape, np.float32)
    for (cx, cy) in cents[1:][small]:
        pts[int(round(cy)), int(round(cx))] += 1.0
    k = _disk(p.leg_radius / res).astype(np.float32)
    return np.rint(cv2.filter2D(pts, -1, k, borderType=cv2.BORDER_CONSTANT)).astype(np.uint8)


def _viewpoint(f, cells, grid, unknown, reach, clearance, occupied, legs, p):
    """Pick a safe reachable cell within p.view_radius that sees the frontier (vectorised ray test)."""
    res = grid.res
    h, w = grid.shape
    cr, cc = cells[:, 0].mean(), cells[:, 1].mean()
    tgt = cells[np.argmin((cells[:, 0] - cr) ** 2 + (cells[:, 1] - cc) ** 2)]
    k = int(p.view_radius / res) + 1
    r0, r1 = max(0, tgt[0] - k), min(h, tgt[0] + k + 1)
    c0, c1 = max(0, tgt[1] - k), min(w, tgt[1] + k + 1)
    cand = reach[r0:r1, c0:c1] & (clearance[r0:r1, c0:c1] >= p.goal_clearance)
    if legs is not None and p.max_legs_near_goal > 0:
        cand &= legs[r0:r1, c0:c1] < p.max_legs_near_goal
    rr, cc_ = np.nonzero(cand)
    if not len(rr):
        return
    rr, cc_ = rr + r0, cc_ + c0
    dist = np.hypot(rr - tgt[0], cc_ - tgt[1]) * res
    ok = (dist <= p.view_radius) & (dist >= 0.6)
    rr, cc_, dist = rr[ok], cc_[ok], dist[ok]
    if not len(rr):
        return
    order = np.argsort(dist)
    if len(order) > 400:
        order = order[np.linspace(0, len(order) - 1, 400).astype(int)]
    rr, cc_, dist = rr[order], cc_[order], dist[order]
    n = int(p.view_radius / res) + 2
    t = np.linspace(0.0, 1.0, n)[None, 1:-1]
    rows = np.rint(rr[:, None] + (tgt[0] - rr[:, None]) * t).astype(int)
    cols = np.rint(cc_[:, None] + (tgt[1] - cc_[:, None]) * t).astype(int)
    hits = occupied[rows, cols].sum(axis=1)
    unk = unknown[rows, cols].sum(axis=1)
    vis = np.nonzero((hits <= p.view_max_hits) & (unk <= 2))[0]
    if not len(vis):
        return
    i = int(vis[0])                                    # closest visible viewpoint
    gr, gc = int(rr[i]), int(cc_[i])
    gx, gy = grid.c2w(gr, gc)
    yaw = math.atan2(f.centroid[1] - gy, f.centroid[0] - gx)
    f.goal, f.goal_cell, f.clearance, f.viewpoint = (gx, gy, yaw), (gr, gc), float(clearance[gr, gc]), True


def _build_frontier(fid, cells, grid, free, unknown, reach, clearance, occ_near, p, legs=None, occupied=None,
                    view_reach=None):
    res = grid.res
    h, w = grid.shape
    cr, cc = cells[:, 0].mean(), cells[:, 1].mean()
    centroid = grid.c2w(cr, cc)
    f = Frontier(fid, cells, centroid, len(cells) * res)

    # portal test: short cluster whose two extreme cells both sit next to walls
    if len(cells) >= 2:
        pts = cells.astype(np.float32)
        d = pts - pts.mean(axis=0)
        _, _, vt = np.linalg.svd(d, full_matrices=False)
        proj = d @ vt[0]
        a, b = cells[np.argmin(proj)], cells[np.argmax(proj)]
        f.portal = bool(occ_near[a[0], a[1]] and occ_near[b[0], b[1]])

    # --- goal: a safe reachable cell near the centroid, connected to the frontier through free space
    k = int(p.goal_search_radius / res) + 1
    icr, icc = int(round(cr)), int(round(cc))
    r0, r1 = max(0, icr - k), min(h, icr + k + 1)
    c0, c1 = max(0, icc - k), min(w, icc + k + 1)
    win_free = free[r0:r1, c0:c1].astype(np.uint8)
    _, wl = cv2.connectedComponents(win_free, connectivity=8)
    inwin = (cells[:, 0] >= r0) & (cells[:, 0] < r1) & (cells[:, 1] >= c0) & (cells[:, 1] < c1)
    flabs = np.unique(wl[cells[inwin, 0] - r0, cells[inwin, 1] - c0])
    flabs = flabs[flabs > 0]
    cand = reach[r0:r1, c0:c1] & np.isin(wl, flabs)
    # the robot must be able to turn around at its goal: a goal in a pocket that is merely
    # passable traps it (it cannot reverse out safely).  No such cell -> no goal (unreachable).
    cand &= clearance[r0:r1, c0:c1] >= p.goal_clearance
    if legs is not None and p.max_legs_near_goal > 0:
        cand &= legs[r0:r1, c0:c1] < p.max_legs_near_goal          # not under / among furniture
    rr, cc_ = np.nonzero(cand)
    if len(rr):
        dist = np.hypot(rr + r0 - cr, cc_ + c0 - cc) * res
        clr = clearance[rr + r0, cc_ + c0]
        ok = dist <= p.goal_search_radius
        if ok.any():
            # stand back a little from the frontier and prefer open space
            cost = np.abs(dist - 0.45) + 1.5 * np.maximum(0.0, p.preferred_clearance - clr)
            cost[~ok] = np.inf
            i = int(np.argmin(cost))
            gr, gc = int(rr[i] + r0), int(cc_[i] + c0)
            gx, gy = grid.c2w(gr, gc)
            yaw = math.atan2(centroid[1] - gy, centroid[0] - gx)
            f.goal, f.goal_cell, f.clearance = (gx, gy, yaw), (gr, gc), float(clr[i])

    # --- information gain: unknown area connected to this frontier within the sensor disc
    kg = int(p.gain_radius / res)
    r0, r1 = max(0, icr - kg), min(h, icr + kg + 1)
    c0, c1 = max(0, icc - kg), min(w, icc + kg + 1)
    _, ul = cv2.connectedComponents(unknown[r0:r1, c0:c1].astype(np.uint8), connectivity=8)
    fm = np.zeros((r1 - r0, c1 - c0), np.uint8)
    inwin = (cells[:, 0] >= r0) & (cells[:, 0] < r1) & (cells[:, 1] >= c0) & (cells[:, 1] < c1)
    fm[cells[inwin, 0] - r0, cells[inwin, 1] - c0] = 1
    touch = np.unique(ul[cv2.dilate(fm, _K3) > 0])
    touch = touch[touch > 0]
    if len(touch):
        yy, xx = np.ogrid[r0:r1, c0:c1]
        disc = (yy - cr) ** 2 + (xx - cc) ** 2 <= kg * kg
        f.gain = float((np.isin(ul, touch) & disc).sum()) * res * res
    # viewpoint fallback, only for frontiers worth a detour (small pockets behind legs are not)
    view_reach = reach if view_reach is None else view_reach
    if (f.goal is None and p.view_radius > 0 and occupied is not None and f.gain >= p.view_min_gain
            and view_reach.any()):
        _viewpoint(f, cells, grid, unknown, view_reach, clearance, occupied, legs, p)
    if f.goal is None:
        f.status = 'unreachable'
    elif f.gain < p.min_gain_m2:
        f.status = 'small'
    return f


def path_metrics(path_xy, analysis, narrow_clearance):
    """Length of a path and the share of it that runs through narrow space."""
    if len(path_xy) < 2:
        return 0.0, 0.0
    pts = np.asarray(path_xy, dtype=np.float64)
    length = float(np.hypot(*np.diff(pts, axis=0).T).sum())
    g = analysis.grid
    rows = np.clip(((pts[:, 1] - g.oy) / g.res).astype(int), 0, g.shape[0] - 1)
    cols = np.clip(((pts[:, 0] - g.ox) / g.res).astype(int), 0, g.shape[1] - 1)
    narrow = float((analysis.clearance[rows, cols] < narrow_clearance).mean())
    return length, narrow


@dataclass
class ScoreParams:
    w_eff: float = 0.40
    w_gain: float = 0.20
    w_dist: float = 0.15
    w_obs: float = 0.10
    w_diff: float = 0.10
    w_fail: float = 0.15
    w_keep: float = 0.10
    t_overhead: float = 3.0
    v_nominal: float = 0.3
    w_nominal: float = 1.0
    preferred_clearance: float = 0.50


def score_frontiers(cands, robot_pose, sp, attempts_of=lambda f: 0, current_goal=None):
    """Score candidates in place and return them best-first.

    Each candidate needs `path_length` (planner path or straight-line estimate),
    `gain`, `clearance` and `difficulty`.
    S = w_eff*E/maxE + w_gain*G/maxG - w_dist*L/maxL - w_obs*O - w_diff*N - w_fail*A + w_keep*K
    """
    if not cands:
        return []
    rx, ry, ryaw = robot_pose
    eff = []
    for f in cands:
        dyaw = abs(math.atan2(math.sin(math.atan2(f.goal[1] - ry, f.goal[0] - rx) - ryaw),
                              math.cos(math.atan2(f.goal[1] - ry, f.goal[0] - rx) - ryaw)))
        t = f.path_length / sp.v_nominal + dyaw / sp.w_nominal + sp.t_overhead
        eff.append(f.gain / t)
    max_e = max(eff) or 1.0
    max_g = max(f.gain for f in cands) or 1.0
    max_l = max(f.path_length for f in cands) or 1.0
    for f, e in zip(cands, eff):
        obs = min(1.0, max(0.0, (sp.preferred_clearance - f.clearance) / sp.preferred_clearance))
        keep = 0.0
        if current_goal is not None and math.hypot(f.goal[0] - current_goal[0],
                                                   f.goal[1] - current_goal[1]) < 0.5:
            keep = 1.0
        fail = min(attempts_of(f), 2) / 2.0
        f.terms = {'eff': e / max_e, 'gain': f.gain / max_g, 'dist': f.path_length / max_l,
                   'obs': obs, 'diff': f.difficulty, 'fail': fail, 'keep': keep}
        f.score = (sp.w_eff * f.terms['eff'] + sp.w_gain * f.terms['gain']
                   - sp.w_dist * f.terms['dist'] - sp.w_obs * obs - sp.w_diff * f.difficulty
                   - sp.w_fail * fail + sp.w_keep * keep)
    return sorted(cands, key=lambda f: f.score, reverse=True)
