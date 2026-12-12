"""Geometric room segmentation of an occupancy grid, with persistent room identities.

A "room" here is a region of free space separated from its neighbours by
constrictions narrower than `max_door_width`.  It is a geometric notion, not a
semantic one: a 2D lidar cannot tell a kitchen from a corridor.

Method: erode free space by half the maximum door width (via the distance
transform) so doorways disappear and room interiors remain as separate seeds;
grow the seeds back over free space with a wavefront; merge fragments that are
too small; keep identities stable across maps by overlap matching; freeze the
mask of rooms that are finished.

ROS-free: NumPy + OpenCV only.
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np

UNEXPLORED = 'UNEXPLORED'
EXPLORING = 'EXPLORING'
PARTIALLY_EXPLORED = 'PARTIALLY_EXPLORED'
COMPLETED = 'COMPLETED'
INACCESSIBLE = 'INACCESSIBLE'
TERMINAL = (PARTIALLY_EXPLORED, COMPLETED, INACCESSIBLE)

_K3 = np.ones((3, 3), np.uint8)


@dataclass
class RoomParams:
    max_door_width: float = 1.10
    min_room_area: float = 1.5
    close_cells: int = 1
    fill_obstacle_m2: float = 0.10      # isolated obstacles up to this size (legs, bins, poles) are
                                        # ignored: a room full of chairs is still one room


@dataclass
class Room:
    id: int
    state: str = UNEXPLORED
    centroid: tuple = (0.0, 0.0)
    area: float = 0.0
    coverage: float = 0.0
    attempts: int = 0
    open_frontiers: int = 0
    visited: bool = False
    empty_cycles: int = 0
    started_at: float = 0.0
    frozen: bool = False


def segment(free, res, p, blocked=None):
    """Label free space into regions.  Returns an int32 label image (0 = not a room).

    `blocked` marks cells that already belong to frozen rooms; they act as walls.
    """
    if p.fill_obstacle_m2 > 0:
        # small isolated non-free blobs fully surrounded by free space (chair / table legs, bins)
        # would split a furnished room into many fragments: treat them as free for segmentation
        n, lab, stats, _ = cv2.connectedComponentsWithStats((~free).astype(np.uint8), connectivity=8)
        h, w = free.shape
        max_cells = p.fill_obstacle_m2 / (res * res)
        small = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] <= max_cells
                 and stats[i, cv2.CC_STAT_LEFT] > 0 and stats[i, cv2.CC_STAT_TOP] > 0
                 and stats[i, cv2.CC_STAT_LEFT] + stats[i, cv2.CC_STAT_WIDTH] < w
                 and stats[i, cv2.CC_STAT_TOP] + stats[i, cv2.CC_STAT_HEIGHT] < h]
        if small:
            free = free | np.isin(lab, small)
    work = free.copy()
    if p.close_cells > 0:
        k = np.ones((2 * p.close_cells + 1,) * 2, np.uint8)
        # close tiny wall gaps: a free cell stays free only if it survives an opening of free space
        nonfree = cv2.morphologyEx((~free).astype(np.uint8), cv2.MORPH_CLOSE, k) > 0
        work = free & ~nonfree
    if blocked is not None:
        work = work & ~blocked
    if not work.any():
        return np.zeros(free.shape, np.int32)

    dist = cv2.distanceTransform(work.astype(np.uint8), cv2.DIST_L2, 5) * res
    seeds = (dist > p.max_door_width / 2.0).astype(np.uint8)
    n, labels = cv2.connectedComponents(seeds, connectivity=8)
    labels = labels.astype(np.int32)
    target = free if blocked is None else (free & ~blocked)
    if n <= 1:
        # no interior wide enough: fall back to plain connected components
        _, labels = cv2.connectedComponents(target.astype(np.uint8), connectivity=8)
        return _merge_small(labels.astype(np.int32), res, p.min_room_area)

    # wavefront growth of the seeds over the remaining free cells
    lab = labels.astype(np.float32)
    tgt = target.astype(np.float32)
    for _ in range(4000):
        grown = cv2.dilate(lab, _K3)
        new = np.where((lab == 0) & (tgt > 0), grown, lab)
        if np.array_equal(new, lab):
            break
        lab = new
    labels = lab.astype(np.int32)

    # free pockets no seed could reach become their own regions
    rest = target & (labels == 0)
    if rest.any():
        m, extra = cv2.connectedComponents(rest.astype(np.uint8), connectivity=8)
        labels = np.where(extra > 0, extra + labels.max(), labels).astype(np.int32)

    return _merge_small(labels, res, p.min_room_area)


def _merge_small(labels, res, min_area):
    """Merge regions below `min_area` into the neighbour sharing the longest border."""
    min_cells = min_area / (res * res)
    for _ in range(50):
        ids, counts = np.unique(labels[labels > 0], return_counts=True)
        small = [i for i, c in zip(ids, counts) if c < min_cells]
        if not small:
            break
        merged = False
        for i in small:
            mask = labels == i
            ring = (cv2.dilate(mask.astype(np.uint8), _K3) > 0) & ~mask
            neigh = labels[ring]
            neigh = neigh[(neigh > 0) & (neigh != i)]
            if len(neigh):
                vals, cnt = np.unique(neigh, return_counts=True)
                labels[mask] = vals[np.argmax(cnt)]
                merged = True
            else:
                labels[mask] = 0          # isolated speck: not a room
                merged = True
        if not merged:
            break
    return labels


def doorways(labels, res):
    """Midpoints of the borders between adjacent regions: {(a, b): (row, col, width_m)}."""
    out = {}
    for shift in ((0, 1), (1, 0)):
        a = labels[:labels.shape[0] - shift[0], :labels.shape[1] - shift[1]]
        b = labels[shift[0]:, shift[1]:]
        diff = (a != b) & (a > 0) & (b > 0)
        rr, cc = np.nonzero(diff)
        if not len(rr):
            continue
        pa, pb = a[rr, cc], b[rr, cc]
        lo, hi = np.minimum(pa, pb), np.maximum(pa, pb)
        for key in set(zip(lo.tolist(), hi.tolist())):
            sel = (lo == key[0]) & (hi == key[1])
            r, c, n = rr[sel].mean(), cc[sel].mean(), int(sel.sum())
            if key in out:
                r0, c0, n0 = out[key]
                out[key] = ((r * n + r0 * n0) / (n + n0), (c * n + c0 * n0) / (n + n0), n + n0)
            else:
                out[key] = (r, c, n)
    return {k: (v[0], v[1], v[2] * res) for k, v in out.items()}


class RoomRegistry:
    """Keeps room identities and states stable while the map grows and shifts."""

    def __init__(self, params):
        self.p = params
        self.rooms = {}
        self._next_id = 1
        self._prev = None            # (labels with persistent ids, global row0, global col0)
        self._frozen = {}            # id -> (mask, global row0, global col0)
        self.labels = None
        self.doors = {}

    @staticmethod
    def _global_origin(grid):
        return int(round(grid.oy / grid.res)), int(round(grid.ox / grid.res))

    @staticmethod
    def _paste(dst, dst_origin, src, src_origin, value=None):
        """Copy `src` (anchored at src_origin in global cells) into dst where they overlap."""
        dr, dc = src_origin[0] - dst_origin[0], src_origin[1] - dst_origin[1]
        r0, c0 = max(0, dr), max(0, dc)
        r1, c1 = min(dst.shape[0], dr + src.shape[0]), min(dst.shape[1], dc + src.shape[1])
        if r1 <= r0 or c1 <= c0:
            return
        s = src[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
        d = dst[r0:r1, c0:c1]
        if value is None:
            d[s > 0] = s[s > 0]
        else:
            d[s] = value

    def update(self, grid, free, unknown, accessible=None):
        """Re-segment and return the label image with persistent room ids.

        `accessible` marks the free cells the robot can reach.  Free space it cannot enter
        (seen through an opening that is too narrow) is segmented separately, so it never
        becomes part of the room it was seen from.
        """
        res = grid.res
        origin = self._global_origin(grid)
        frozen_lab = np.zeros(grid.shape, np.int32)
        for rid, (mask, r0, c0) in self._frozen.items():
            self._paste(frozen_lab, origin, mask, (r0, c0), value=rid)
        blocked = frozen_lab > 0
        blk = blocked if blocked.any() else None
        if accessible is None:
            raw = segment(free, res, self.p, blk)
        else:
            raw = segment(free & accessible, res, self.p, blk)
            far = segment(free & ~accessible, res, self.p, blk)
            raw = np.where(far > 0, far + raw.max(), raw).astype(np.int32)

        prev = np.zeros(grid.shape, np.int32)
        if self._prev is not None:
            self._paste(prev, origin, self._prev[0], self._prev[1:])

        out = frozen_lab.copy()
        used = set(self._frozen.keys())
        ids, counts = np.unique(raw[raw > 0], return_counts=True)
        for i in ids[np.argsort(-counts)]:           # biggest regions claim identities first
            mask = raw == i
            old = prev[mask]
            old = old[old > 0]
            rid = None
            if len(old):
                vals, cnt = np.unique(old, return_counts=True)
                for v in vals[np.argsort(-cnt)]:
                    v = int(v)
                    if v not in used and v in self.rooms:
                        rid = v
                        break
            if rid is None:
                rid = self._next_id
                self._next_id += 1
                self.rooms[rid] = Room(rid)
            used.add(rid)
            out[mask] = rid

        # rooms that vanished (merged into another region) are dropped unless frozen
        for rid in [r for r in self.rooms if r not in used]:
            del self.rooms[rid]

        unk_near = cv2.dilate(unknown.astype(np.uint8), _K3) > 0
        for rid, room in self.rooms.items():
            mask = out == rid
            n = int(mask.sum())
            if n == 0:
                continue
            rr, cc = np.nonzero(mask)
            room.centroid = grid.c2w(rr.mean(), cc.mean())
            room.area = n * res * res
            # coverage: share of the room outline that is not open towards unknown space
            edge = mask & (cv2.erode(mask.astype(np.uint8), _K3) == 0)
            e = int(edge.sum())
            room.coverage = 1.0 - (int((edge & unk_near).sum()) / e if e else 0.0)

        self._prev = (out.copy(), origin[0], origin[1])
        self.labels = out
        self.doors = doorways(out, res)
        return out

    def freeze(self, rid, grid):
        """Lock a finished room: its cells keep this id for the rest of the mission."""
        if self.labels is None or rid not in self.rooms:
            return
        mask = self.labels == rid
        if not mask.any():
            return
        rr, cc = np.nonzero(mask)
        r0, r1, c0, c1 = rr.min(), rr.max() + 1, cc.min(), cc.max() + 1
        origin = self._global_origin(grid)
        self._frozen[rid] = (mask[r0:r1, c0:c1].copy(), origin[0] + int(r0), origin[1] + int(c0))
        self.rooms[rid].frozen = True

    def unfreeze_all(self):
        self._frozen.clear()
        for room in self.rooms.values():
            room.frozen = False

    def room_at(self, cell):
        if self.labels is None:
            return 0
        r, c = cell
        if not (0 <= r < self.labels.shape[0] and 0 <= c < self.labels.shape[1]):
            return 0
        rid = int(self.labels[r, c])
        if rid:
            return rid
        # nearest labelled cell within a small window (robot standing in a doorway / near a wall)
        k = 6
        r0, c0 = max(0, r - k), max(0, c - k)
        win = self.labels[r0:r + k + 1, c0:c + k + 1]
        rr, cc = np.nonzero(win)
        if not len(rr):
            return 0
        i = np.argmin((rr + r0 - r) ** 2 + (cc + c0 - c) ** 2)
        return int(win[rr[i], cc[i]])
