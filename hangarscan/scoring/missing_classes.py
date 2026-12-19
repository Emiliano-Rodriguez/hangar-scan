"""Why is coverage missing? SCORING SIDE ONLY (development tool, uses the object STL).

    python -m hangarscan.scoring.missing_classes data/tests/vehicle.stl out/run/scan.ply

Each uncovered surface sample (> 3 mm from the cloud) is put in one class:
  floor contact  faces down and sits on the floor: no sensor can see it
  underside      faces down, with the given clearance to the floor below it
  narrow gap     a ray along the normal hits the object or the hangar within 0.5 m
  other          open to view: a planning or occlusion loss
"""
from __future__ import annotations

import os
import sys

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from hangarscan.scoring.evaluate import open_ply

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def classify(object_stl, ply, n=300_000, seed=1):
    m = trimesh.load(object_stl, force="mesh")
    S, fi = trimesh.sample.sample_surface(m, n, seed=seed)
    N = m.face_normals[fi]
    a = open_ply(ply)
    lo, hi = S.min(0) - 0.15, S.max(0) + 0.15
    P = np.stack([a["x"], a["y"], a["z"]], 1)
    P = P[np.all((P >= lo) & (P <= hi), 1)].astype(np.float64)
    d, _ = cKDTree(P).query(S, workers=-1, distance_upper_bound=0.1)
    miss = d > 0.003
    hangar = trimesh.load(os.path.join(ROOT, "data", "Hangar_model.stl"), force="mesh")
    scene = trimesh.util.concatenate([m, hangar])
    rays = trimesh.ray.ray_triangle.RayMeshIntersector(scene)
    Sm, Nm = S[miss], N[miss]
    floor_z = 0.0
    down = Nm[:, 2] < -0.5
    contact = down & (Sm[:, 2] - floor_z < 0.01)
    under = down & ~contact
    # gap test along the normal, from just off the surface
    o = Sm + Nm * 0.005
    hit = np.full(len(Sm), np.inf)
    idx_tri, idx_ray, locs = rays.intersects_id(o, Nm, multiple_hits=False, return_locations=True)
    hit[idx_ray] = np.linalg.norm(locs - o[idx_ray], axis=1)
    gap = ~down & (hit < 0.5)
    other = ~down & ~gap
    tot = n
    out = {"covered": 1 - miss.mean(), "floor contact": contact.sum() / tot}
    clr = Sm[under, 2] - floor_z
    for lo_, hi_ in ((0.01, 0.2), (0.2, 0.4), (0.4, 1.0), (1.0, 99)):
        out[f"underside {lo_:g}-{hi_:g} m"] = ((clr >= lo_) & (clr < hi_)).sum() / tot
    out["narrow gap"] = gap.sum() / tot
    out["other (open)"] = other.sum() / tot
    return out


if __name__ == "__main__":
    for k, v in classify(sys.argv[1], sys.argv[2]).items():
        print(f"{k:22s} {100 * v:6.1f} %")
