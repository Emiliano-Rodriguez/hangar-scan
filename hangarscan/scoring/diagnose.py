"""Where is coverage missing? SCORING SIDE ONLY (development tool, uses the object STL).

    python -m hangarscan.scoring.diagnose data/b787_10.stl out/run/scan.ply

Breaks coverage down by surface orientation and height, and by distance band, and writes
missing.ply (uncovered surface samples) for inspection.
"""
from __future__ import annotations

import sys

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from hangarscan.scoring.evaluate import open_ply


def diagnose(object_stl, ply, n=1_000_000, seed=1):
    m = trimesh.load(object_stl, force="mesh")
    S, fi = trimesh.sample.sample_surface(m, n, seed=seed)
    N = m.face_normals[fi]
    a = open_ply(ply)
    lo, hi = S.min(0) - 0.15, S.max(0) + 0.15
    P = np.stack([a["x"], a["y"], a["z"]], 1)
    P = P[np.all((P >= lo) & (P <= hi), 1)].astype(np.float64)
    d, _ = cKDTree(P).query(S, workers=-1, distance_upper_bound=0.1)
    bands = [("<=3mm", d <= 0.003), ("3-10mm", (d > 0.003) & (d <= 0.01)),
             ("10-100mm", (d > 0.01) & (d <= 0.1)), ("none", d > 0.1)]
    print(f"samples {n}, cloud {len(a)}")
    print("overall   " + "  ".join(f"{k} {v.mean()*100:5.1f}%" for k, v in bands))
    groups = {"faces up": N[:, 2] > 0.5, "faces down": N[:, 2] < -0.5,
              "faces side": np.abs(N[:, 2]) <= 0.5}
    zs = np.percentile(S[:, 2], [0, 33, 66, 100])
    for i in range(3):
        groups[f"z {zs[i]:.1f}-{zs[i+1]:.1f} m"] = (S[:, 2] >= zs[i]) & (S[:, 2] <= zs[i + 1])
    for g, mk in groups.items():
        print(f"{g:16s} share {mk.mean()*100:4.0f}%  " + "  ".join(f"{k} {v[mk].mean()*100:5.1f}%" for k, v in bands))
    miss = S[d > 0.003]
    trimesh.PointCloud(miss).export(ply.replace("scan.ply", "missing.ply"))
    return d


if __name__ == "__main__":
    diagnose(sys.argv[1], sys.argv[2])
