"""Truth-side scoring, the way the judges describe it. SCORING SIDE ONLY.

Loads the object STL (allowed here: this is the judge's view, run after the mission ends).
* coverage@3mm  : share of surface samples with a cloud point within 3 mm
* coverage@100mm: same within 100 mm
* RMS           : RMS distance of cloud points to the surface, over points within 100 mm
* pose error    : estimated vs true scanner pose per scan (from the simulator log)

The cloud is memory-mapped and processed in 4 m tiles, so 10^8-point clouds fit in RAM.
"""
from __future__ import annotations

import math

import numpy as np
import open3d as o3d
import trimesh
from scipy.spatial import cKDTree

TMAP = {"float": "<f4", "double": "<f8", "uchar": "u1", "ushort": "<u2", "int": "<i4", "uint": "<u4"}


def open_ply(path):
    """Memory-mapped vertex array of a binary little-endian PLY."""
    with open(path, "rb") as f:
        hdr = b""
        while not hdr.endswith(b"end_header\n"):
            hdr += f.readline()
    lines = hdr.decode().splitlines()
    n = int([l for l in lines if l.startswith("element vertex")][0].split()[-1])
    dt = np.dtype([(p.split()[2], TMAP[p.split()[1]]) for p in lines if p.startswith("property")])
    return np.memmap(path, dt, "r", offset=len(hdr), shape=(n,))


def read_ply_xyz(path):
    a = open_ply(path)
    return np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64)


def evaluate(object_stl, ply, sim_log=None, n_samples=2_000_000, seed=0, tile=4.0):
    m = trimesh.load(object_stl, force="mesh")
    a = open_ply(ply)
    rng = np.random.default_rng(seed)
    n = int(min(n_samples, max(20000, m.area / 1e-4)))
    S, _ = trimesh.sample.sample_surface(m, n, seed=seed)
    out = {"surface_area_m2": float(m.area), "samples": n, "cloud_points": int(len(a))}
    if len(a) == 0:
        out.update(coverage_3mm=0.0, coverage_100mm=0.0, rms_mm=None)
        return out
    # nearest cloud point for each surface sample, tile by tile
    lo = S.min(0) - 0.2
    def tkey(p):
        t = np.floor((p - lo) / tile).astype(np.int64)
        return (t[:, 0] * 1000 + t[:, 1]) * 1000 + t[:, 2]
    skey = tkey(S)
    d = np.full(n, np.inf)
    chunk = 20_000_000
    # bucket cloud points by tile (with 0.1 m overlap handled by querying neighbours' margin)
    buckets: dict = {}
    for s in range(0, len(a), chunk):
        c = a[s:s + chunk]
        P = np.stack([c["x"], c["y"], c["z"]], 1).astype(np.float64)
        k = tkey(P)
        order = np.argsort(k, kind="stable")
        k, P = k[order], P[order]
        cuts = np.flatnonzero(np.diff(k)) + 1
        for kk, part in zip(k[np.r_[0, cuts]], np.split(P, cuts)):
            buckets.setdefault(int(kk), []).append(part.astype(np.float32))
    for kk in np.unique(skey):
        si = np.where(skey == kk)[0]
        i, j, l = kk // 1_000_000, (kk // 1000) % 1000, kk % 1000
        parts = []
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                for dl in (-1, 0, 1):
                    parts += buckets.get(int(((i + di) * 1000 + (j + dj)) * 1000 + (l + dl)), [])
        if not parts:
            continue
        P = np.concatenate(parts).astype(np.float64)
        tlo = S[si].min(0) - 0.1
        thi = S[si].max(0) + 0.1
        P = P[np.all((P >= tlo) & (P <= thi), 1)]
        if len(P):
            d[si], _ = cKDTree(P).query(S[si], workers=-1, distance_upper_bound=0.1)
    out["coverage_3mm"] = float((d <= 0.003).mean())
    out["coverage_10mm"] = float((d <= 0.010).mean())
    out["coverage_100mm"] = float((d <= 0.1).mean())
    idx = np.sort(rng.choice(len(a), min(len(a), 3_000_000), replace=False))
    sub = np.stack([a["x"][idx], a["y"][idx], a["z"][idx]], 1)
    # subdivide: Embree's closest-point query is inaccurate on long sliver triangles
    v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=0.5)
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
    e = sc.compute_distance(o3d.core.Tensor(sub.astype(np.float32))).numpy()
    ok = e <= 0.1
    out["rms_mm"] = float(np.sqrt((e[ok] ** 2).mean()) * 1e3) if ok.any() else None
    out["median_err_mm"] = float(np.median(e[ok]) * 1e3) if ok.any() else None
    out["points_beyond_100mm"] = float((~ok).mean())
    if sim_log:
        tr, rot = [], []
        for s in sim_log["scans"]:
            if "T_est" not in s:
                continue
            A, B = np.array(s["T_true"]), np.array(s["T_est"])
            tr.append(np.linalg.norm(A[:3, 3] - B[:3, 3]))
            R = A[:3, :3].T @ B[:3, :3]
            rot.append(math.degrees(math.acos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
        if tr:
            out["pose_err_mm_rms"] = float(np.sqrt(np.mean(np.square(tr))) * 1e3)
            out["pose_err_deg_rms"] = float(np.sqrt(np.mean(np.square(rot))))
        out["collisions"] = len(sim_log["collisions"])
    return out
