"""Scanner pose estimation from survey spheres (the standard TLS target-registration workflow).

Input: unlabelled sphere centres measured in the scanner frame, the surveyed sphere map, and
a coarse pose prior (Spot odometry or crane encoders). Output: the scanner pose in the hangar
frame. No simulator truth is used.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from hangarscan.common.geometry import apply_T, kabsch, rot_z


def estimate_pose(meas: np.ndarray, target_map: np.ndarray, T_prior: np.ndarray):
    tree = cKDTree(target_map)
    T = T_prior.copy()
    info = {"n_targets": 0, "rms_m": None, "method": "prior"}
    if len(meas) < 3:
        return T, info
    rng = np.linalg.norm(meas, axis=1)
    # Coarse yaw search first: odometry yaw (~1 deg) moves a sphere 40 m away by ~0.7 m, more
    # than half the gate. Try yaws within +/-6 deg about the scanner and keep the one that
    # lines up the most spheres.
    best, best_n = T, -1
    for dyaw in np.radians(np.arange(-6, 6.01, 0.25)):
        Rz = rot_z(dyaw)
        Tc = T.copy()
        Tc[:3, :3] = Rz @ T[:3, :3]
        d, _ = tree.query(apply_T(Tc, meas))
        n_ok = int((d < 0.25).sum())
        if n_ok > best_n:
            best, best_n = Tc, n_ok
    T = best
    # near spheres first: any residual yaw error moves far spheres the most
    for gate in (1.2, 0.3, 0.05, 0.02):
        w = apply_T(T, meas)
        d, j = tree.query(w)
        use = d < gate
        if gate == 1.2:
            use &= rng < np.percentile(rng, 70) + 1e-6
        # one-to-one association
        _, first = np.unique(j[use], return_index=True)
        sel = np.where(use)[0][first]
        if len(sel) < 3:
            continue
        T = kabsch(meas[sel], target_map[j[sel]], 1.0 / (1e-6 + (0.0006 ** 2 + (1e-4 * rng[sel]) ** 2)))
        res = np.linalg.norm(apply_T(T, meas[sel]) - target_map[j[sel]], axis=1)
        info = {"n_targets": int(len(sel)), "rms_m": float(np.sqrt((res ** 2).mean())), "method": "spheres"}
    return T, info
