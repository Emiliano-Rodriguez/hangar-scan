"""The autonomy's own picture of the scene, built only from sensor returns.

* coarse object cloud (5 cm), with the origin of the sensor that saw each point,
* 3D occupancy grid (free = carved by rays, occupied = non-hangar returns, else unknown),
* surfels (0.2 m) with normals, and a per-surfel "scanned well enough" flag.
"""
from __future__ import annotations

import math

import numpy as np
from scipy import ndimage
import open3d as o3d

from hangarscan.common.geometry import voxel_mean


class WorldModel:
    n_hypotheses = 0
    n_frontiers = 0
    def __init__(self, sys_cfg: dict, occ_voxel: float = 0.4):
        h = sys_cfg["hangar"]
        self.lo = np.array([h["floor_x"][0], h["floor_y"][0], 0.0])
        self.hi = np.array([h["floor_x"][1], h["floor_y"][1], 24.0])
        self.v = occ_voxel
        self.shape = np.ceil((self.hi - self.lo) / occ_voxel).astype(int)
        self.free = np.zeros(self.shape, np.uint16)
        self.occ = np.zeros(self.shape, np.uint16)
        self.floor_seen = np.zeros(self.shape[:2], bool)
        self.pts = np.zeros((0, 3))
        self.src = np.zeros((0, 3))
        self.cfg = sys_cfg["planner"]
        self.surf_v = self.cfg["voxel_m"]
        self.done_keys: set = set()
        self.attempts: dict = {}          # surfel key -> scans that should have covered it
        self.surfels = None
        self.unknown_below = np.zeros((0, 2))

    # ------------------------------------------------------------------ grid helpers
    def idx(self, p):
        return np.floor((p - self.lo) / self.v).astype(int)

    def inside(self, i):
        return np.all((i >= 0) & (i < self.shape), axis=-1)

    # ------------------------------------------------------------------ updates
    def add_object_points(self, pts: np.ndarray, origin: np.ndarray):
        if len(pts) == 0:
            return
        allp = np.vstack([self.pts, pts])
        src = np.vstack([self.src, np.repeat(origin[None], len(pts), 0)])
        self.pts, _, self.src = voxel_mean(allp, self.surf_v / 4, src)
        i = self.idx(pts)
        i = i[self.inside(i)]
        np.add.at(self.occ, (i[:, 0], i[:, 1], i[:, 2]), 1)

    def carve(self, origin: np.ndarray, hits: np.ndarray, max_rays=150_000, step=0.3, stop=0.35):
        if len(hits) == 0:
            return
        fl = hits[np.abs(hits[:, 2]) < 0.05]          # every floor return, before subsampling
        fi = self.idx(fl)[:, :2]
        fi = fi[np.all((fi >= 0) & (fi < self.shape[:2]), 1)]
        self.floor_seen[fi[:, 0], fi[:, 1]] = True
        self._carve_band(origin, fl)
        if len(hits) > max_rays:
            hits = hits[np.random.default_rng(0).choice(len(hits), max_rays, replace=False)]
        d = hits - origin
        L = np.linalg.norm(d, axis=1)
        d /= L[:, None]
        for s in np.arange(0.5, L.max(), step):
            m = L - stop > s
            if not m.any():
                break
            p = origin + d[m] * s
            i = self.idx(p)
            i = i[self.inside(i)]
            self.free[i[:, 0], i[:, 1], i[:, 2]] = np.minimum(self.free[i[:, 0], i[:, 1], i[:, 2]] + 1, 60000)

    def set_hangar_obstacles(self, hangar_map, z_levels=(0.3, 0.7, 1.1, 1.5, 1.9)):
        """Rasterise the known hangar structure (stairs, columns, walls) below 2 m."""
        I, J = np.mgrid[0:self.shape[0], 0:self.shape[1]]
        xy = self.lo[:2] + (np.stack([I.ravel(), J.ravel()], 1) + 0.5) * self.v
        hit = np.zeros(len(xy), bool)
        for z in z_levels:
            d = hangar_map.distance_exact(np.c_[xy, np.full(len(xy), z)])
            hit |= d < self.v * 0.75
        self.hangar_obst = hit.reshape(self.shape[:2])

    def _carve_band(self, origin, floor_hits, z0=0.4, z1=2.0, dz=0.15):
        """Every floor return proves its own ray empty through the robots' height band."""
        if len(floor_hits) == 0:
            return
        oz = origin[2]
        top = min(z1, oz - 0.05)
        if top <= z0:
            return
        d = floor_hits - origin
        for z in np.arange(z0, top + 1e-9, dz):
            t = (oz - z) / (oz - floor_hits[:, 2])
            p = origin + d * t[:, None]
            i = self.idx(p)
            i = i[self.inside(i)]
            self.free[i[:, 0], i[:, 1], i[:, 2]] = np.minimum(self.free[i[:, 0], i[:, 1], i[:, 2]] + 1, 60000)

    def stereo_free(self, xy, radius=3.0):
        """Spot's five stereo pairs see the floor around it (about 3 m) at every stance."""
        i = self.idx(np.array([xy[0], xy[1], 0.0]))[:2]
        r = int(radius / self.v)
        a0, a1 = max(0, i[0] - r), min(self.shape[0], i[0] + r + 1)
        b0, b1 = max(0, i[1] - r), min(self.shape[1], i[1] + r + 1)
        A, B = np.mgrid[a0:a1, b0:b1]
        disc = (A - i[0]) ** 2 + (B - i[1]) ** 2 <= r * r
        low = (self.occ[a0:a1, b0:b1, : int(np.ceil(2.0 / self.v))] > 0).any(2)
        self.floor_seen[a0:a1, b0:b1] |= disc & ~low
        nb = int(np.ceil(2.0 / self.v))
        band = self.free[a0:a1, b0:b1, 1:nb]
        band[(disc & ~low)] = np.maximum(band[(disc & ~low)], 1)

    # ------------------------------------------------------------------ surfels
    def rebuild_surfels(self):
        if len(self.pts) < 10:
            self.surfels = None
            return
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.pts))
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=1.25 * self.surf_v, max_nn=24))
        n = np.asarray(pc.normals)
        flip = ((self.src - self.pts) * n).sum(1) < 0
        n[flip] *= -1
        key = self._skey(self.pts)
        uk, inv = np.unique(key, return_inverse=True)
        cnt = np.bincount(inv)
        c = np.stack([np.bincount(inv, self.pts[:, k]) for k in range(3)], 1) / cnt[:, None]
        nn = np.stack([np.bincount(inv, n[:, k]) for k in range(3)], 1)
        nn /= np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-9)
        # Underside hypotheses: every 0.2 m column whose lowest sensed surface hangs above the
        # floor, and where no down-facing surface has been sensed yet, probably has an underside
        # nobody has looked at. Put a down-facing surfel just below it so NBV plans a low view.
        col = (np.floor((c[:, :2] - self.lo[:2]) / self.surf_v)).astype(np.int64)
        ck = col[:, 0] * 100_000 + col[:, 1]
        order = np.lexsort((c[:, 2], ck))
        ck_s = ck[order]
        first = order[np.r_[True, ck_s[1:] != ck_s[:-1]]]
        zmin = c[first, 2]
        seen_down = np.zeros(len(first), bool)
        col_of = np.searchsorted(ck[first][np.argsort(ck[first])], ck)  # column index per surfel
        srt = np.argsort(ck[first])
        low_down = (nn[:, 2] < -0.5) & (c[:, 2] < zmin[srt][col_of] + 0.3)
        seen_down[srt[np.unique(col_of[low_down])]] = True
        hyp = first[(zmin > 0.25) & ~seen_down]
        # columns whose underside is unknown and could be low enough to hit a robot: the
        # ground planner treats them as occupied (unknown counts as occupied)
        # (lowest known surface below robot height + 1 m of sensing uncertainty, or an unseen
        # underside below 3 m)
        self.unknown_below = c[first[(zmin < 2.35) | (~seen_down & (zmin < 3.0))], :2]
        if len(hyp):
            hc = c[hyp] - [0, 0, self.surf_v * 0.75]
            hk = self._skey(hc)
            new = ~np.isin(hk, uk)
            hk, hc = hk[new], hc[new]
            hk, iu = np.unique(hk, return_index=True)
            hc = hc[iu]
            uk = np.r_[uk, hk]
            c = np.vstack([c, hc])
            nn = np.vstack([nn, np.tile([0.0, 0.0, -1.0], (len(hk), 1))])
            cnt = np.r_[cnt, np.zeros(len(hk), int)]
            o = np.argsort(uk)
            uk, c, nn, cnt = uk[o], c[o], nn[o], cnt[o]
        # Frontier hypotheses: an unobserved cell that touches both sensed object structure and
        # observed free space is probably a surface nobody has seen yet (a face toward a wall, a
        # gap the search lidars could not look into). Put a surfel there facing the free space.
        fc, fn = self._frontiers(c[:, 2].max())
        fk = np.zeros(0, np.int64)
        if len(fc):
            fk = self._skey(fc)
            new = ~np.isin(fk, uk)
            fk, iu = np.unique(fk[new], return_index=True)
            fc, fn = fc[new][iu], fn[new][iu]
            uk = np.r_[uk, fk]
            c = np.vstack([c, fc])
            nn = np.vstack([nn, fn])
            cnt = np.r_[cnt, np.zeros(len(fk), int)]
            o = np.argsort(uk)
            uk, c, nn, cnt = uk[o], c[o], nn[o], cnt[o]
        self.n_frontiers = int(len(fc))
        self.n_hypotheses = int(len(hyp))
        kl = uk.tolist()
        done = np.array([k in self.done_keys for k in kl], bool)
        gave_up = np.array([self.attempts.get(k, 0) >= 2 for k in kl], bool)
        # area each surfel stands for: a frontier stands for a whole occupancy-cell face
        w = np.full(len(uk), self.surf_v ** 2)
        if self.n_frontiers:
            w[np.isin(uk, fk)] = self.v ** 2
        self.surfels = {"key": uk, "c": c, "n": nn, "cnt": cnt, "done": done, "gave_up": gave_up, "w": w}

    def _frontiers(self, ztop):
        occ, free = self.occ > 0, self.free > 0
        unk = ~occ & ~free
        st = ndimage.generate_binary_structure(3, 1)
        # unobserved, next to observed free space, and either touching sensed structure or
        # under it (a column with something sensed above: the hidden side of a seen object)
        above = np.flip(np.maximum.accumulate(np.flip(occ, 2), 2), 2)
        front = unk & ndimage.binary_dilation(free, st) & (ndimage.binary_dilation(occ, st) | above)
        front[:, :, 0] = False                                  # the floor layer
        kz = int(np.ceil((ztop + self.v) / self.v))
        front[:, :, kz:] = False
        idx = np.argwhere(front)
        if len(idx) == 0:
            return np.zeros((0, 3)), np.zeros((0, 3))
        n = np.zeros((len(idx), 3))
        sh = np.array(free.shape)
        for d in np.vstack([np.eye(3, dtype=int), -np.eye(3, dtype=int)]):
            j = idx + d
            ok = ((j >= 0) & (j < sh)).all(1)
            hit = np.zeros(len(idx), bool)
            hit[ok] = free[j[ok, 0], j[ok, 1], j[ok, 2]]
            n[hit] += d
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
        return self.lo + (idx + 0.5) * self.v, n

    def _skey(self, p):
        q = np.floor((p - self.lo) / self.surf_v).astype(np.int64)
        return (q[:, 0] * 100_000 + q[:, 1]) * 1_000 + q[:, 2]

    def mark_scanned(self, world_pts: np.ndarray, origin: np.ndarray, step_rad: float, spacing: float):
        """Mark surfels that this scan sampled finely enough at a good angle."""
        if self.surfels is None or len(world_pts) == 0:
            return 0
        sub = world_pts[:: max(1, len(world_pts) // 2_000_000)]
        k, cnt = np.unique(self._skey(sub), return_counts=True)
        S = self.surfels
        pos = np.searchsorted(S["key"], k)
        pos = np.clip(pos, 0, len(S["key"]) - 1)
        ok = (S["key"][pos] == k) & (cnt >= 3)
        j = pos[ok]
        v = origin - S["c"][j]
        r = np.linalg.norm(v, axis=1)
        cosi = np.abs((S["n"][j] * v).sum(1)) / r
        achieved = step_rad * r / np.maximum(cosi, 0.05)
        good = (achieved <= 1.25 * spacing) & (cosi >= math.cos(math.radians(78)))
        new = 0
        for kk in S["key"][j[good]].tolist():
            if kk not in self.done_keys:
                self.done_keys.add(kk)
                new += 1
        S["done"][j[good]] = True
        return new

    def note_attempt(self, predicted_keys):
        for k in predicted_keys:
            if k not in self.done_keys:
                self.attempts[k] = self.attempts.get(k, 0) + 1

    def near_object(self, pts: np.ndarray, radius: float = 1.5) -> np.ndarray:
        """Keep returns within ~`radius` of the object seen so far (the region grows per scan).
        O(N) lookup in the dilated 0.4 m object-occupancy grid."""
        from scipy import ndimage
        if len(pts) == 0 or not self.occ.any():
            return np.ones(len(pts), bool)
        r = int(np.ceil(radius / self.v))
        g = np.mgrid[-r:r + 1, -r:r + 1, -r:r + 1]
        ball = (g ** 2).sum(0) <= r * r
        near = ndimage.binary_dilation(self.occ > 0, structure=ball)
        i = self.idx(pts)
        ok = self.inside(i)
        out = np.zeros(len(pts), bool)
        out[ok] = near[i[ok, 0], i[ok, 1], i[ok, 2]]
        return out

    def proxy_scene(self):
        """Raycasting scene of cubes over occupied surfel voxels, for visibility prediction."""
        S = self.surfels
        box = o3d.geometry.TriangleMesh.create_box(self.surf_v, self.surf_v, self.surf_v)
        bv = np.asarray(box.vertices) - self.surf_v / 2
        bf = np.asarray(box.triangles)
        c = S["c"]
        V = (c[:, None, :] + bv[None]).reshape(-1, 3)
        F = (bf[None] + (np.arange(len(c)) * len(bv))[:, None, None]).reshape(-1, 3)
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
        return sc

    # ------------------------------------------------------------------ summaries
    def bbox(self, pad=0.0):
        return self.pts.min(0) - pad, self.pts.max(0) + pad

    def done_fraction(self):
        if self.surfels is None:
            return 0.0
        return float(self.surfels["done"].mean())
