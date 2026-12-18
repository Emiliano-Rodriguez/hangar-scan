"""The hangar map: the only geometry the autonomy stack may load (the hangar STL)."""
from __future__ import annotations

import numpy as np
import open3d as o3d
import trimesh


class HangarMap:
    def __init__(self, hangar_stl: str):
        m = trimesh.load(hangar_stl, force="mesh")
        # Long sliver triangles make Embree's closest-point query wrong by centimetres;
        # subdividing to <= 1.5 m edges fixes it.
        v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=1.5)
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
        self.bounds = m.bounds
        # coarse grid of cells that come anywhere near the hangar surface; points in other
        # cells skip the exact distance query (most object returns)
        self.cell = 0.5
        self.glo = m.bounds[0] - self.cell
        shape = np.ceil((m.bounds[1] - m.bounds[0]) / self.cell).astype(int) + 2
        I = np.stack(np.meshgrid(*[np.arange(n) for n in shape], indexing="ij"), -1).reshape(-1, 3)
        c = self.glo + (I + 0.5) * self.cell
        d = self.distance_exact(c)
        self.near = (d < 0.3 + self.cell * 0.87).reshape(shape)

    def distance_exact(self, pts: np.ndarray, chunk=5_000_000) -> np.ndarray:
        out = np.empty(len(pts), np.float32)
        for s in range(0, len(pts), chunk):
            out[s:s + chunk] = self.scene.compute_distance(
                o3d.core.Tensor(pts[s:s + chunk].astype(np.float32))).numpy()
        return out

    def distance(self, pts: np.ndarray) -> np.ndarray:
        return self.distance_exact(pts)

    def not_hangar(self, pts: np.ndarray, margin: float) -> np.ndarray:
        """Mask of points farther than `margin` (<= 0.3 m) from any hangar surface."""
        assert margin <= 0.3
        m = pts[:, 2] > margin                  # the floor is z = 0 everywhere
        i = np.floor((pts - self.glo) / self.cell).astype(int)
        inside = np.all((i >= 0) & (i < self.near.shape), 1)
        check = m & ~inside
        check[inside] = m[inside] & self.near[i[inside, 0], i[inside, 1], i[inside, 2]]
        idx = np.where(check)[0]
        if len(idx):
            m[idx] = self.distance_exact(pts[idx]) > margin
        return m
