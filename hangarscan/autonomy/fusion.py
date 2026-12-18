"""Merging registered scans into one cloud, and PLY output.

Scans are reduced to one point per output-spacing voxel and spilled to disk in 8 m tiles, so
memory stays bounded for aircraft-sized objects (a 787 at 4 mm is ~10^8 points). The final
merge averages all scans' points that share a voxel, one tile at a time.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import tempfile

import numpy as np

from hangarscan.common.geometry import voxel_mean

TILE = 8.0
QUANT = 1e-4
PLY_DTYPE = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("scan", "<u2")])   # tiles
OUT_DTYPE = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("sensor", "u1")])   # final PLY


class Accumulator:
    def __init__(self, spacing: float, workdir: str | None = None):
        self.s = spacing
        self.dir = tempfile.mkdtemp(prefix="tiles-", dir=workdir)
        self.n_in = 0

    def add(self, world_pts: np.ndarray, tag: int):
        if len(world_pts) == 0:
            return
        p, _, _ = voxel_mean(world_pts, self.s)
        self.n_in += len(p)
        t = np.floor(p / TILE).astype(np.int64)
        key = (t[:, 0] + 64) * 10_000 + (t[:, 1] + 64) * 100 + (t[:, 2] + 8)
        order = np.argsort(key, kind="stable")
        key, p = key[order], p[order]
        cuts = np.flatnonzero(np.diff(key)) + 1
        for k, chunk in zip(key[np.r_[0, cuts]], np.split(p, cuts)):
            d = os.path.join(self.dir, str(int(k)))
            os.makedirs(d, exist_ok=True)
            a = np.zeros(len(chunk), PLY_DTYPE)
            a["x"], a["y"], a["z"] = chunk[:, 0], chunk[:, 1], chunk[:, 2]
            a["scan"] = tag
            a.tofile(os.path.join(d, f"{tag:05d}.bin"))

    def write_ply(self, path: str, sensor_of: dict | None = None, preview: str | None = None,
                  preview_n: int = 600_000) -> int:
        """Final merge. The PLY carries x, y, z (float32, metres) and a one-byte sensor id
        (which robot's scanner), like GMR's sample. `preview` gets a random subsample with the
        scan index, for the viewer's replay."""
        body = path + ".body"
        n = 0
        total = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(self.dir) for f in fs) // PLY_DTYPE.itemsize
        keep_p = min(1.0, preview_n / max(1, total) * 1.6)
        rng = np.random.default_rng(0)
        prev = []
        lut = np.zeros(65536, np.uint8)
        for k, v in (sensor_of or {}).items():
            lut[k] = v
        with open(body, "wb") as f:
            for k in sorted(os.listdir(self.dir)):
                d = os.path.join(self.dir, k)
                parts = [np.fromfile(os.path.join(d, x), PLY_DTYPE) for x in sorted(os.listdir(d))]
                a = np.concatenate(parts)
                P = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64)
                p, _, tag = voxel_mean(P, self.s, a["scan"])
                out = np.zeros(len(p), OUT_DTYPE)
                # 0.1 mm grid: far below the scanner noise (~1 mm), and the zeroed low bits
                # let the .zst copy compress to ~40 %
                q = np.round(p / QUANT) * QUANT
                out["x"], out["y"], out["z"] = q[:, 0], q[:, 1], q[:, 2]
                out["sensor"] = lut[tag]
                f.write(out.tobytes())
                n += len(out)
                m = rng.random(len(p)) < keep_p
                prev.append(np.c_[p[m], tag[m]].astype(np.float32))
        hdr = ("ply\nformat binary_little_endian 1.0\n"
               "comment hangar-scan stitched cloud, hangar world frame, metres\n"
               "comment sensor: 1-4 = FARO Focus on Spot 1-4, 5 = FARO Focus on the crane mast\n"
               f"element vertex {n}\nproperty float x\nproperty float y\nproperty float z\n"
               "property uchar sensor\nend_header\n").encode()
        if preview:
            pv = np.concatenate(prev) if prev else np.zeros((0, 4), np.float32)
            if len(pv) > preview_n:
                pv = pv[rng.choice(len(pv), preview_n, replace=False)]
            pv.tofile(preview)
        with open(path, "wb") as out, open(body, "rb") as f:
            out.write(hdr)
            shutil.copyfileobj(f, out, 1 << 24)
        os.remove(body)
        if shutil.which("zstd"):   # smaller download; `zstd -d scan.ply.zst` gives the same PLY
            subprocess.run(["zstd", "-q", "-f", "-T0", "-9", path, "-o", path + ".zst"], check=False)
        return n

    def cleanup(self):
        shutil.rmtree(self.dir, ignore_errors=True)
