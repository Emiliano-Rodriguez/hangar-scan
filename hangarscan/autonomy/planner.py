"""Next-best-view station planning and path planning, on the autonomy's own world model."""
from __future__ import annotations

import copy
import heapq
import math

import numpy as np
from scipy.spatial import cKDTree
import open3d as o3d
from scipy import ndimage

from hangarscan.common.geometry import inv_T, apply_T, dirs_to_sph

FARO_STEPS_DEG = [0.009, 0.018, 0.035, 0.044, 0.070, 0.088, 0.18]


# ---------------------------------------------------------------------- Spot ground grid
class GroundGrid:
    """2D traversability for Spot at the occupancy-grid resolution."""

    def __init__(self, wm, sys_cfg, robot_xy: list):
        sp = sys_cfg["robots"]["spot"]
        self.wm = wm
        self.v = wm.v
        layers = int(math.ceil(2.0 / wm.v))                     # 0 .. 2 m must be clear
        occ = (wm.occ[:, :, :layers] > 0).any(2)
        if getattr(wm, "hangar_obst", None) is not None:
            occ |= wm.hangar_obst
        ub = getattr(wm, "unknown_below", np.zeros((0, 2)))
        if len(ub):
            i = wm.idx(np.c_[ub, np.zeros(len(ub))])[:, :2]
            i = i[np.all((i >= 0) & (i < occ.shape), 1)]
            occ[i[:, 0], i[:, 1]] = True
        rad = (sp["clearance_m"] + sp["body_length_m"] / 2) / wm.v
        r = int(math.ceil(rad))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        occ = ndimage.binary_dilation(occ, structure=(xx ** 2 + yy ** 2) <= rad ** 2)
        # keep clear of the walls too (1.2 m)
        wall = np.ones_like(occ)
        k = int(math.ceil(1.2 / wm.v))
        wall[k:-k, k:-k] = False
        # Under the object's footprint (anything sensed, at any height), a cell is free only if
        # rays have crossed the robot's height band there (0.4-2.0 m): something hidden under a
        # wing (an engine, a gear leg) is otherwise invisible. Elsewhere, the observed floor is
        # enough, with single-cell gaps between beams closed.
        foot = ndimage.binary_dilation((wm.occ > 0).any(2), iterations=2)
        band = (wm.free[:, :, 1:layers] > 0).all(2)
        ok = wm.floor_seen & band
        closed = ndimage.binary_closing(ok, iterations=1) | ok
        seen = np.where(foot, ok, closed)
        free = seen & ~occ & ~wall
        for x, y in robot_xy:                                      # docks / current stances
            i = wm.idx(np.array([x, y, 0.0]))
            free[max(0, i[0] - 2):i[0] + 3, max(0, i[1] - 2):i[1] + 3] = True
        self.free = free

    def restricted(self, blocked):
        """A copy of this grid with extra cells blocked (another robot's working area)."""
        g = copy.copy(self)
        g.free = self.free & ~blocked
        return g

    def sector_mask(self, ctr, dock_ang, mine, radius, margin=0.8):
        """Cells, within `radius` of the object centre, that belong to another Spot's sector
        (the sector facing that Spot's dock), grown by `margin` metres. Blocking them keeps
        the Spots' routes apart near the object, not just their stations."""
        H, W = self.free.shape
        ii, jj = np.meshgrid(np.arange(H), np.arange(W), indexing="ij")
        xy = self.wm.lo[:2] + (np.stack([ii, jj], -1) + 0.5) * self.v
        d = xy - np.asarray(ctr)[:2]
        a = np.arctan2(d[..., 1], d[..., 0])
        lab = np.argmin(np.abs(np.angle(np.exp(1j * (np.asarray(dock_ang)[None, None, :] - a[..., None])))), -1)
        other = ndimage.binary_dilation(lab != mine, iterations=max(1, int(np.ceil(margin / self.v))))
        return other & (np.linalg.norm(d, axis=-1) < radius)

    def cell(self, xy):
        i = self.wm.idx(np.array([xy[0], xy[1], 0.0]))[:2]
        return tuple(np.clip(i, 0, np.array(self.free.shape) - 1))

    def center(self, c):
        return self.wm.lo[:2] + (np.array(c) + 0.5) * self.v

    def dijkstra(self, start_xy):
        H, W = self.free.shape
        dist = np.full((H, W), np.inf)
        prev = -np.ones((H, W, 2), int)
        s = self.cell(start_xy)
        dist[s] = 0
        pq = [(0.0, s)]
        nb = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414)]
        while pq:
            d, (i, j) = heapq.heappop(pq)
            if d > dist[i, j]:
                continue
            for di, dj, w in nb:
                a, b = i + di, j + dj
                if 0 <= a < H and 0 <= b < W and self.free[a, b]:
                    nd = d + w * self.v
                    if nd < dist[a, b]:
                        dist[a, b] = nd
                        prev[a, b] = (i, j)
                        heapq.heappush(pq, (nd, (a, b)))
        return dist, prev

    def path(self, prev, goal_cell):
        out = [goal_cell]
        while True:
            p = tuple(prev[out[-1]])
            if p[0] < 0:
                break
            out.append(p)
        out.reverse()
        pts = [self.center(c) for c in out]
        # line-of-sight shortcutting on the grid
        simp = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._los(pts[i], pts[j]):
                j -= 1
            simp.append(pts[j])
            i = j
        return simp

    def _los(self, a, b):
        n = int(np.linalg.norm(b - a) / (self.v / 2)) + 1
        for t in np.linspace(0, 1, n):
            c = self.cell(a + (b - a) * t)
            if not self.free[c]:
                return False
        return True


# ---------------------------------------------------------------------- sector + step
def scan_sector(T_prior, obj_pts, spacing, max_rays=55_000_000, inverted=False, rmax=40.0):
    """Azimuth/elevation window (scanner frame) covering the known object, and the step."""
    loc = apply_T(inv_T(T_prior), obj_pts)
    r = np.linalg.norm(loc, axis=1)
    loc, r = loc[(r > 0.6) & (r < rmax)], r[(r > 0.6) & (r < rmax)]
    if len(r) == 0:
        return None
    az, el = dirs_to_sph(loc)
    a = np.sort(az)
    gaps = np.diff(np.r_[a, a[0] + 2 * math.pi])
    g = int(np.argmax(gaps))
    pad = math.radians(3)
    if gaps[g] < math.radians(40):
        az0, az1 = -math.pi, math.pi
    else:
        az0 = a[(g + 1) % len(a)] - pad
        az1 = a[g] + pad
        if az1 < az0:
            az1 += 2 * math.pi
    el0 = max(el.min() - pad, -math.radians(60))
    el1 = min(el.max() + pad, math.radians(90))
    r_ref = np.percentile(r, 60)
    want = math.degrees(spacing / r_ref)
    steps = [s for s in FARO_STEPS_DEG if s <= want] or [FARO_STEPS_DEG[0]]
    step = max(steps)
    while ((az1 - az0) / math.radians(step)) * ((el1 - el0) / math.radians(step)) > max_rays:
        bigger = [s for s in FARO_STEPS_DEG if s > step]
        if not bigger:
            break
        step = bigger[0]
    return (az0, az1), (el0, el1), step


# ---------------------------------------------------------------------- NBV
def predicted_gain(wm, scene, cand: np.ndarray, rng_lim, max_inc_deg, pending: np.ndarray):
    """For each candidate scanner position, the not-done surfels it should see well."""
    S = wm.surfels
    todo = np.where(~S["done"] & ~S["gave_up"] & ~pending)[0]
    if len(todo) == 0:
        return [np.zeros(0, int) for _ in cand]
    c, n = S["c"][todo], S["n"][todo]
    cmin = math.cos(math.radians(max_inc_deg))
    out = []
    for o in cand:
        v = c - o
        r = np.linalg.norm(v, axis=1)
        cosi = -(n * v).sum(1) / np.maximum(r, 1e-6)
        m = (r > rng_lim[0]) & (r < rng_lim[1]) & (cosi > cmin)
        idx = np.where(m)[0]
        if len(idx):
            d = v[idx] / r[idx, None]
            rays = np.concatenate([np.repeat(o[None], len(idx), 0), d], 1).astype(np.float32)
            t = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            idx = idx[t >= r[idx] - wm.surf_v * 0.9]
        out.append(todo[idx])
    return out


def spot_candidates(grid: GroundGrid, wm, pad=14.0, step=None, band=(1.0, 3.0)):
    """Free floor cells where a Spot could scan from: a lattice around the object (2 m on large
    objects, down to 0.8 m on small ones) plus every other free cell in a band 1-3 m from the
    object's footprint, so a narrow gap (a part near a wall) always gets candidates."""
    blo, bhi = wm.bbox()
    diag = float(np.linalg.norm(bhi[:2] - blo[:2]))
    if step is None:
        step = float(np.clip(diag / 5.0, 0.8, 2.0))
    pad = min(pad, max(6.0, 4.0 * diag))
    lo, hi = wm.bbox(pad)
    out = set()
    for x in np.arange(lo[0], hi[0], step):
        for y in np.arange(lo[1], hi[1], step):
            c = grid.cell((x, y))
            if grid.free[c]:
                out.add(c)
    foot = (wm.occ > 0).any(2)
    if foot.any():
        d = ndimage.distance_transform_edt(~foot) * grid.v
        k = max(1, int(round(0.8 / grid.v)))
        near = grid.free & (d >= band[0]) & (d <= band[1])
        near[::k, :] &= True
        sel = np.zeros_like(near)
        sel[::k, ::k] = near[::k, ::k]
        out.update(map(tuple, np.argwhere(sel)))
    return np.array([grid.center(c) for c in sorted(out)]) if out else np.zeros((0, 2))


def crane_candidates(wm, sys_cfg, step=3.0):
    c = sys_cfg["robots"]["crane_mast"]
    cr = sys_cfg["hangar"]["crane"]
    lo, hi = wm.bbox(6.0)
    pts = wm.pts
    out = []
    for x in np.arange(max(lo[0], cr["bridge_x_range"][0]), min(hi[0], cr["bridge_x_range"][1]), step):
        for y in np.arange(max(lo[1], cr["trolley_y_range"][0]), min(hi[1], cr["trolley_y_range"][1]), step):
            near = pts[(np.abs(pts[:, 0] - x) < c["clearance_m"] + 0.5) & (np.abs(pts[:, 1] - y) < c["clearance_m"] + 0.5)]
            top = near[:, 2].max() if len(near) else 0.0
            zs = [top + 3.0] if len(near) else [3.0, 7.0, 11.0]
            for z in zs:
                if c["min_tip_z"] <= z <= c["max_tip_z"]:
                    out.append((x, y, z))
    return np.array(out)


def rover_grid(wm, sys_cfg, base: GroundGrid) -> GroundGrid:
    """Where the underside rover may drive: Spot's free floor, plus floor near and under the
    object where (1) nothing sensed below the rover's clearance height is within its turning
    radius plus margin, and (2) under anything sensed, rays have shown the 0-0.4 m band empty
    (the rover's own low scans see under an object from its edge before it drives in).
    Also keeps, for the last straight leg into a station, the cells where only the rover's
    width needs to clear (`tip_ok`) and a KD-tree of the low points."""
    rv = sys_cfg["robots"]["rover"]
    v = wm.v
    H, W = base.free.shape
    ii, jj = np.meshgrid(np.arange(H), np.arange(W), indexing="ij")
    xy = (wm.lo[:2] + (np.stack([ii, jj], -1) + 0.5) * v).reshape(-1, 2)
    foot = (wm.occ > 0).any(2)
    near = ndimage.binary_dilation(foot, iterations=int(np.ceil(2.0 / v)))
    low = wm.pts[wm.pts[:, 2] < rv["min_clearance_m"]]
    # turning on the spot about the scanner, which sits ahead of the footprint's centre
    rad = math.hypot(rv["length_m"] / 2 + rv["scanner_offset_m"], rv["width_m"] / 2) + rv["side_clearance_m"]
    tip = rv["width_m"] / 2 + rv["side_clearance_m"]
    tree = cKDTree(low[:, :2]) if len(low) else None
    d = tree.query(xy)[0].reshape(H, W) if tree is not None else np.full((H, W), np.inf)
    obst = getattr(wm, "hangar_obst", None)
    obst = ndimage.binary_dilation(obst, iterations=2) if obst is not None else np.zeros((H, W), bool)
    wall = np.ones((H, W), bool)
    k = int(math.ceil(1.2 / v))
    wall[k:-k, k:-k] = False
    band_seen = wm.free[:, :, 0] > 0
    seen = near & wm.floor_seen & ~obst & ~wall & np.where(foot, band_seen, True)
    g = copy.copy(base)
    g.free = base.free | (seen & (d > rad))
    g.tip_ok = seen & (d > tip)
    g.under = g.tip_ok & foot
    g.low_tree, g.tip = tree, tip
    return g


def rover_candidates(grid: GroundGrid, wm, reach=2.0, leg=1.2):
    """Stations for the rover: cells within `reach` of the object's footprint where its width
    clears, each with an approach cell on the drivable grid. The rover turns only on the
    approach cell, drives straight in (its body trails over floor it has just crossed) and backs
    straight out. Returns (stations xy, approach xy)."""
    foot = (wm.occ > 0).any(2)
    near = ndimage.binary_dilation(foot, iterations=int(np.ceil(reach / wm.v)))
    nav = np.argwhere(grid.free)
    if not len(nav):
        return np.zeros((0, 2)), np.zeros((0, 2))
    nav_xy = wm.lo[:2] + (nav + 0.5) * wm.v
    nav_tree = cKDTree(nav_xy)
    st, ap = [], []
    for c in np.argwhere(grid.tip_ok & near):
        p = wm.lo[:2] + (c + 0.5) * wm.v
        if grid.free[tuple(c)]:
            st.append(p); ap.append(p)
            continue
        for j in sorted(nav_tree.query_ball_point(p, leg), key=lambda j: np.linalg.norm(nav_xy[j] - p)):
            a = nav_xy[j]
            n = max(2, int(np.linalg.norm(p - a) / 0.1))
            seg = a + (p - a) * np.linspace(0, 1, n)[:, None]
            cells = np.floor((seg - wm.lo[:2]) / wm.v).astype(int)
            if not np.all(grid.tip_ok[cells[:, 0], cells[:, 1]] | grid.free[cells[:, 0], cells[:, 1]]):
                continue
            if grid.low_tree is not None and grid.low_tree.query(seg)[0].min() <= grid.tip:
                continue
            st.append(p); ap.append(a)
            break
    return np.array(st).reshape(-1, 2), np.array(ap).reshape(-1, 2)
