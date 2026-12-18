"""Ground-truth world. SIMULATOR SIDE ONLY.

This is the only module in the repository that loads the object STL. It uses it for three
things: raycasting (fake sensor returns), collision checks, and nothing else. Scoring loads
the object separately in hangarscan/scoring. The autonomy package never imports this module
(tests/test_boundary.py enforces that).
"""
from __future__ import annotations

import numpy as np
import open3d as o3d
import trimesh

HANGAR_ID = 0
OBJECT_ID = 1


def _to_o3d(m: trimesh.Trimesh) -> o3d.t.geometry.TriangleMesh:
    tm = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(m.vertices),
                                   o3d.utility.Vector3iVector(m.faces))
    return o3d.t.geometry.TriangleMesh.from_legacy(tm)


class World:
    def __init__(self, hangar_stl: str, object_stl: str):
        self.hangar = trimesh.load(hangar_stl, force="mesh")
        self._object = trimesh.load(object_stl, force="mesh")
        self.scene = o3d.t.geometry.RaycastingScene()
        hid = self.scene.add_triangles(_to_o3d(self.hangar))
        oid = self.scene.add_triangles(_to_o3d(self._object))
        assert (hid, oid) == (HANGAR_ID, OBJECT_ID)
        # separate scenes for distance queries (collision audit)
        self._hscene = o3d.t.geometry.RaycastingScene()
        v, f = trimesh.remesh.subdivide_to_size(self.hangar.vertices, self.hangar.faces, max_edge=1.5)
        self._hscene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
        self._oscene = o3d.t.geometry.RaycastingScene()
        self._oscene.add_triangles(_to_o3d(self._object))
        self._obj_vertices = np.asarray(self._object.vertices)

    # ---- sensing -------------------------------------------------------------------------
    def cast(self, origins: np.ndarray, dirs: np.ndarray, chunk: int = 4_000_000):
        """Returns t_hit, geometry id, primitive normals for each ray."""
        n = len(dirs)
        t = np.empty(n, np.float32)
        gid = np.empty(n, np.uint32)
        nrm = np.empty((n, 3), np.float32)
        o = np.broadcast_to(origins, dirs.shape)
        for s in range(0, n, chunk):
            r = np.concatenate([o[s:s + chunk], dirs[s:s + chunk]], 1).astype(np.float32)
            ans = self.scene.cast_rays(o3d.core.Tensor(r), nthreads=0)
            t[s:s + chunk] = ans["t_hit"].numpy()
            gid[s:s + chunk] = ans["geometry_ids"].numpy()
            nrm[s:s + chunk] = ans["primitive_normals"].numpy()
        return t, gid, nrm

    def line_of_sight(self, a: np.ndarray, b: np.ndarray, tol: float = 0.05) -> np.ndarray:
        """True where the segment a->b reaches b (within tol) unobstructed."""
        d = b - a
        L = np.linalg.norm(d, axis=-1)
        t, _, _ = self.cast(a, d / L[:, None])
        return t >= L - tol

    # ---- collision -----------------------------------------------------------------------
    def clearance(self, pts: np.ndarray):
        """Distance from points to the hangar and to the object."""
        q = o3d.core.Tensor(pts.astype(np.float32))
        return (self._hscene.compute_distance(q).numpy(),
                self._oscene.compute_distance(q).numpy())

    def object_vertices_in_box(self, T_world_box: np.ndarray, half: np.ndarray) -> int:
        """Count object vertices inside an oriented box (catches thin parts piercing a robot)."""
        R, c = T_world_box[:3, :3], T_world_box[:3, 3]
        lo = c - np.abs(R) @ half
        hi = c + np.abs(R) @ half
        v = self._obj_vertices
        m = np.all((v >= lo) & (v <= hi), 1)
        if not m.any():
            return 0
        loc = (v[m] - c) @ R
        return int(np.all(np.abs(loc) <= half, 1).sum())
