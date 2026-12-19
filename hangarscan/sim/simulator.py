"""Simulator. SIMULATOR SIDE ONLY.

`Simulator` owns the ground truth (true robot poses, the object mesh through `World`) and
exposes to the autonomy stack only what real hardware would give it:

* search-lidar returns in each sensor's own frame, with the installed (surveyed) mount pose,
* odometry / encoder pose priors with noise,
* TLS returns in the scanner frame, with noise,
* survey-sphere centres measured by the TLS, in the scanner frame, unlabelled.

Every call advances simulated time and is written to the run log, which the viewer replays.
The collision audit checks every motion against the truth meshes and the other robots.
"""
from __future__ import annotations

import math
import time as _time
from dataclasses import dataclass, field

import numpy as np

from hangarscan.common.geometry import (apply_T, inv_T, make_T, rot_rpy, rot_z, sph_dirs)
from hangarscan.sim.world import OBJECT_ID, World

ARCSEC = math.pi / 180 / 3600


def survey_targets(sys_cfg: dict) -> np.ndarray:
    """Sphere-target layout on the hangar walls and catwalk railings (installed, surveyed)."""
    h = sys_cfg["hangar"]
    st = sys_cfg["survey_targets"]
    x0, x1 = h["floor_x"]
    y0, y1 = h["floor_y"]
    pts = []
    for z, inset in zip(st["wall_heights_m"], st["inset_m"]):
        for x in np.arange(x0 + 4, x1 - 3, st["spacing_m"]):
            pts += [[x, y0 + inset, z], [x, y1 - inset, z]]
        for y in np.arange(y0 + 4, y1 - 3, st["spacing_m"]):
            pts += [[x0 + inset, y, z], [x1 - inset, y, z]]
    return np.array(pts, float)


@dataclass
class RobotState:
    id: str
    kind: str                     # "spot" | "crane" | "rover"
    T: np.ndarray                 # true scanner pose (world <- scanner)
    base: np.ndarray              # spot: x, y, yaw ; crane: x, y, z_tip
    clock: float = 0.0
    battery: float = 1.0
    dock: tuple | None = None
    path: list = field(default_factory=list)       # true executed path [(t, x, y, z, yaw)]
    planned: list = field(default_factory=list)    # planned waypoints [(x, y, z)]


class Simulator:
    def __init__(self, hangar_stl: str, object_stl: str, sensors_cfg: dict, sys_cfg: dict,
                 seed: int = 0):
        self.world = World(hangar_stl, object_stl)
        self.sensors = sensors_cfg["sensors"]
        self.sys = sys_cfg
        self.rng = np.random.default_rng(seed)
        self.targets_true = survey_targets(sys_cfg)
        sig = sensors_cfg["survey_targets"]["survey_sigma_m"]
        self.targets_surveyed = self.targets_true + self.rng.normal(0, sig, self.targets_true.shape)
        self.log = {"events": [], "scans": [], "collisions": [], "robots": {}, "search": []}
        self.robots: dict[str, RobotState] = {}
        self._init_robots()
        self.wall_t0 = _time.time()

    # ------------------------------------------------------------------ setup
    def _init_robots(self):
        sp = self.sys["robots"]["spot"]
        for i, d in enumerate(sp["docks"][: sp["count"]]):
            yaw = math.atan2(-d[1], -d[0])
            st = RobotState(f"spot{i + 1}", "spot", np.eye(4), np.array([d[0], d[1], yaw]),
                            dock=tuple(d))
            st.T = self._spot_T(st.base)
            st.path.append((0.0, d[0], d[1], 0.0, yaw))
            self.robots[st.id] = st
        cr = self.sys["hangar"]["crane"]
        st = RobotState("crane", "crane", np.eye(4), np.array([-12.0, 6.0, 18.5]))
        st.T = self._crane_T(st.base)
        st.path.append((0.0, -12.0, 6.0, 18.5, 0.0))
        self.robots["crane"] = st
        rv = self.sys["robots"].get("rover", {})
        for i in range(rv.get("count", 0)):
            d = rv["dock"]
            st = RobotState(f"rover{i + 1}", "rover", np.eye(4), np.array([d[0], d[1], math.pi / 2]),
                            dock=tuple(d))
            st.T = self._rover_T(st.base)
            st.path.append((0.0, d[0], d[1], 0.0, math.pi / 2))
            self.robots[st.id] = st

    def _spot_T(self, base, stance="stand"):
        sp = self.sys["robots"]["spot"]
        h = sp["scanner_height_m"] if stance == "stand" else sp["scanner_height_sit_m"]
        roll, pitch = self.rng.normal(0, math.radians(0.4), 2)   # stance is not perfectly level
        return make_T(rot_rpy(roll, pitch, base[2]), [base[0], base[1], h])

    def _rover_T(self, base):
        rv = self.sys["robots"]["rover"]
        roll, pitch = self.rng.normal(0, math.radians(0.3), 2)   # floor is not perfectly flat
        return make_T(rot_rpy(roll, pitch, base[2]), [base[0], base[1], rv["scanner_height_m"]])

    def _crane_T(self, base):
        sway = self.rng.normal(0, math.radians(0.02), 2)
        # inverted scanner: scanner z axis points down
        R = rot_rpy(math.pi + sway[0], sway[1], 0.0)
        return make_T(R, base)

    # ------------------------------------------------------------------ public API
    def public_config(self) -> dict:
        """What the autonomy stack may know: specs, docks, surveyed targets. No truth."""
        return {
            "robots": {rid: {"kind": r.kind, "dock": r.dock} for rid, r in self.robots.items()},
            "survey_targets": self.targets_surveyed.copy(),
        }

    def search_scan(self):
        cfg = self.sensors["livox_avia"]["sim"]
        out = []
        n = int(cfg["point_rate_hz"] * cfg["integration_s"])
        hfov, vfov = np.radians(cfg["fov_deg"])
        for m in self.sys["search_lidars"]["mounts"]:
            pos = np.array(m["pos"], float)
            fwd = np.array(m["aim"], float) - pos
            yaw = math.atan2(fwd[1], fwd[0])
            pitch = -math.atan2(fwd[2], np.linalg.norm(fwd[:2]))
            T_true = make_T(rot_rpy(0, pitch, yaw), pos)
            # surveyed mount pose, with calibration error
            T_cal = make_T(rot_rpy(*self.rng.normal(0, math.radians(0.01), 3)) @ T_true[:3, :3],
                           pos + self.rng.normal(0, 0.002, 3))
            # non-repetitive rosette ~ uniform over an elliptical cone
            u = self.rng.random(n)
            th = self.rng.random(n) * 2 * math.pi
            rr = np.sqrt(u)
            az = rr * np.cos(th) * hfov / 2
            el = rr * np.sin(th) * vfov / 2
            d_s = sph_dirs(az, el)
            d_w = d_s @ T_true[:3, :3].T
            t, gid, _ = self.world.cast(pos[None], d_w.astype(np.float32))
            ok = np.isfinite(t) & (t > cfg["min_range_m"]) & (t < cfg["max_range_m"])
            r = t[ok] + self.rng.normal(0, cfg["range_sigma_m"], ok.sum())
            a = math.radians(cfg["angle_sigma_deg"])
            p = r[:, None] * sph_dirs(az[ok] + self.rng.normal(0, a, ok.sum()),
                                      el[ok] + self.rng.normal(0, a, ok.sum()))
            out.append({"id": m["id"], "T_mount": T_cal, "points": p.astype(np.float32)})
            self.log["search"].append({"id": m["id"], "T": T_true.tolist(),
                                       "object_hits": int((gid[ok] == OBJECT_ID).sum())})
        dur = cfg["integration_s"] + 5.0
        for r in self.robots.values():
            r.clock += dur
        self._event(0.0, "search", f"4 x Livox Avia integrated {cfg['integration_s']} s")
        return out

    def pose_prior(self, rid: str) -> np.ndarray:
        """Odometry (Spot GraphNav) or crane encoder estimate of the scanner pose."""
        r = self.robots[rid]
        if r.kind == "spot":
            c = self.sensors["bd_spot_stereo"]["sim"]
            dx, dy = self.rng.normal(0, c["odometry_sigma_xy_m"], 2)
            dyaw = math.radians(self.rng.normal(0, c["odometry_sigma_yaw_deg"]))
            dtilt = np.radians(self.rng.normal(0, c["imu_tilt_sigma_deg"], 2))
            # yaw and xy from GraphNav, roll and pitch from the body IMU, each with its own noise
            R = rot_z(dyaw) @ r.T[:3, :3] @ rot_rpy(dtilt[0], dtilt[1], 0.0)
            return make_T(R, r.T[:3, 3] + [dx, dy, self.rng.normal(0, c["height_sigma_m"])])
        if r.kind == "rover":
            rv = self.sys["robots"]["rover"]
            dx, dy = self.rng.normal(0, rv["odometry_sigma_xy_m"], 2)
            dyaw = math.radians(self.rng.normal(0, rv["odometry_sigma_yaw_deg"]))
            dtilt = np.radians(self.rng.normal(0, rv["imu_tilt_sigma_deg"], 2))
            R = rot_z(dyaw) @ r.T[:3, :3] @ rot_rpy(dtilt[0], dtilt[1], 0.0)
            return make_T(R, r.T[:3, 3] + [dx, dy, self.rng.normal(0, 0.005)])
        R = r.T[:3, :3] @ rot_rpy(*self.rng.normal(0, math.radians(0.05), 3))
        return make_T(R, r.T[:3, 3] + self.rng.normal(0, 0.005, 3))

    def clock(self, rid: str) -> float:
        return self.robots[rid].clock

    def battery(self, rid: str) -> float:
        return self.robots[rid].battery

    # ------------------------------------------------------------------ motion
    def move_spot(self, rid: str, waypoints: list, stance: str = "stand") -> dict:
        """Walk through 2D waypoints [(x, y), ...]; final yaw faces along the last leg.
        stance "sit" lowers the scanner for views under the object (Spot sit command)."""
        r = self.robots[rid]
        sp = self.sys["robots"]["spot"]
        pts = [r.base[:2].copy()] + [np.array(w[:2], float) for w in waypoints]
        r.planned.append([[float(p[0]), float(p[1]), 0.0] for p in pts])
        yaw = r.base[2]
        for a, b in zip(pts[:-1], pts[1:]):
            seg = b - a
            L = float(np.linalg.norm(seg))
            if L < 1e-6:
                continue
            new_yaw = math.atan2(seg[1], seg[0])
            dyaw = abs((new_yaw - yaw + math.pi) % (2 * math.pi) - math.pi)
            r.clock += math.degrees(dyaw) / sp["yaw_rate_dps"]
            yaw = new_yaw
            nstep = max(1, int(L / 0.25))
            for k in range(1, nstep + 1):
                p = a + seg * k / nstep
                r.clock += L / nstep / sp["speed_mps"]
                r.path.append((r.clock, float(p[0]), float(p[1]), 0.0, yaw))
                self._audit_spot(r, p, yaw)
        # execution error at the final stance
        end = pts[-1] + self.rng.normal(0, 0.02, 2)
        yaw += math.radians(self.rng.normal(0, 0.5))
        r.base = np.array([end[0], end[1], yaw])
        r.clock += sp["stand_settle_s"] + (4.0 if stance == "sit" else 0.0)
        r.T = self._spot_T(r.base, stance)
        r.path.append((r.clock, float(end[0]), float(end[1]), 0.0, yaw))
        dist = sum(float(np.linalg.norm(b - a)) for a, b in zip(pts[:-1], pts[1:]))
        r.battery -= (dist / sp["speed_mps"] + sp["stand_settle_s"]) / (sp["battery_runtime_min"] * 60)
        return {"distance_m": dist, "clock": r.clock}

    def move_rover(self, rid: str, waypoints: list, reverse_first: bool = False) -> dict:
        """Drive the underside rover through 2D waypoints (skid steer: turn on the spot, then drive).
        reverse_first: back straight out to the first waypoint without turning."""
        r = self.robots[rid]
        rv = self.sys["robots"]["rover"]
        pts = [r.base[:2].copy()] + [np.array(w[:2], float) for w in waypoints]
        r.planned.append([[float(p[0]), float(p[1]), 0.0] for p in pts])
        yaw = r.base[2]
        for a, b in zip(pts[:-1], pts[1:]):
            seg = b - a
            L = float(np.linalg.norm(seg))
            if L < 1e-6:
                continue
            if reverse_first and a is pts[0]:
                new_yaw = yaw                      # backing out: keep the heading
            else:
                new_yaw = math.atan2(seg[1], seg[0])
            dyaw = abs((new_yaw - yaw + math.pi) % (2 * math.pi) - math.pi)
            r.clock += math.degrees(dyaw) / rv["yaw_rate_dps"]
            for f in np.linspace(0, 1, max(2, int(math.degrees(dyaw) / 10) + 1)):
                self._audit_rover(r, a, yaw + f * ((new_yaw - yaw + math.pi) % (2 * math.pi) - math.pi))
            yaw = new_yaw
            nstep = max(1, int(L / 0.1))
            for k in range(1, nstep + 1):
                p = a + seg * k / nstep
                r.clock += L / nstep / rv["speed_mps"]
                r.path.append((r.clock, float(p[0]), float(p[1]), 0.0, yaw))
                self._audit_rover(r, p, yaw)
        end = pts[-1] + self.rng.normal(0, 0.02, 2)
        yaw += math.radians(self.rng.normal(0, 0.5))
        r.base = np.array([end[0], end[1], yaw])
        r.clock += rv["settle_s"]
        r.T = self._rover_T(r.base)
        r.path.append((r.clock, float(end[0]), float(end[1]), 0.0, yaw))
        return {"distance_m": sum(float(np.linalg.norm(b - a)) for a, b in zip(pts[:-1], pts[1:])),
                "clock": r.clock}

    def wait_until(self, rid: str, t: float) -> float:
        """Hold a robot (parked) until simulated time t."""
        r = self.robots[rid]
        if t > r.clock:
            r.clock = float(t)
            r.path.append((r.clock, float(r.base[0]), float(r.base[1]), 0.0, float(r.base[2])))
        return r.clock

    def dock_and_charge(self, rid: str):
        r = self.robots[rid]
        sp = self.sys["robots"]["spot"]
        r.clock += (1 - r.battery) * sp["charge_time_min"] * 60
        r.battery = 1.0
        self._event(r.clock, rid, "charged on Spot Dock")

    def move_crane(self, rid: str, target_xyz, travel_z: float | None = None) -> dict:
        """Raise the mast to travel_z (default: fully up), travel bridge + trolley together,
        lower the mast."""
        r = self.robots[rid]
        c = self.sys["robots"]["crane_mast"]
        x0, y0, z0 = r.base
        x1, y1, z1 = target_xyz
        top = c["max_tip_z"] if travel_z is None else float(np.clip(travel_z, max(z0, z1), c["max_tip_z"]))
        legs = [((x0, y0, z0), (x0, y0, top), c["mast_speed_mps"]),
                ((x0, y0, top), (x1, y1, top), None),
                ((x1, y1, top), (x1, y1, z1), c["mast_speed_mps"])]
        r.planned.append([[x0, y0, z0], [x0, y0, top], [x1, y1, top], [x1, y1, z1]])
        for a, b, v in legs:
            a, b = np.array(a, float), np.array(b, float)
            if v is None:
                dur = max(abs(b[0] - a[0]) / c["bridge_speed_mps"], abs(b[1] - a[1]) / c["trolley_speed_mps"])
            else:
                dur = abs(b[2] - a[2]) / v
            L = float(np.linalg.norm(b - a))
            nstep = max(1, int(L / 0.5))
            for k in range(1, nstep + 1):
                p = a + (b - a) * k / nstep
                r.clock += dur / nstep
                r.path.append((r.clock, float(p[0]), float(p[1]), float(p[2]), 0.0))
                self._audit_crane(r, p)
        r.clock += c["settle_s"]
        r.base = np.array([x1, y1, z1]) + np.r_[self.rng.normal(0, 0.005, 2), self.rng.normal(0, 0.003)]
        r.T = self._crane_T(r.base)
        return {"clock": r.clock}

    # ------------------------------------------------------------------ collision audit
    def _box_samples(self, T, half, n=5):
        g = np.linspace(-1, 1, n)
        X, Y, Z = np.meshgrid(g, g, g, indexing="ij")
        P = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
        P = P[np.any(np.abs(P) == 1, 1)] * half
        return apply_T(T, P)

    def _audit_spot(self, r, p, yaw):
        sp = self.sys["robots"]["spot"]
        half = np.array([sp["body_length_m"] / 2, sp["body_width_m"] / 2, 0.6])
        T = make_T(rot_z(yaw), [p[0], p[1], 0.15 + 0.6])
        self._audit(r, T, half, "Spot body + FARO Trek")

    def _audit_rover(self, r, p, yaw):
        rv = self.sys["robots"]["rover"]
        half = np.array([rv["length_m"] / 2, rv["width_m"] / 2, rv["height_m"] / 2 - 0.01])
        back = rv["scanner_offset_m"] * np.array([math.cos(yaw), math.sin(yaw)])
        T = make_T(rot_z(yaw), [p[0] - back[0], p[1] - back[1], rv["height_m"] / 2 + 0.02])
        self._audit(r, T, half, "rover + FARO")

    def _audit_crane(self, r, p):
        top = self.sys["hangar"]["crane"]["runway_z"] - 0.2
        zc = (p[2] + top) / 2
        half = np.array([0.25, 0.25, max(0.3, (top - p[2]) / 2 + 0.25)])
        T = make_T(np.eye(3), [p[0], p[1], zc])
        self._audit(r, T, half, "crane mast + scanner head", hangar=False)

    def _audit(self, r, T, half, part, hangar=True):
        P = self._box_samples(T, half)
        dh, do = self.world.clearance(P)
        hit_obj = (do.min() < 0.01) or self.world.object_vertices_in_box(T, half) > 0
        low = P[:, 2] > 0.05     # feet on the floor are planned contact
        hit_hangar = hangar and dh[low].min() < 0.01
        hit_robot = None          # robot-robot contact is audited time-synced in finish()
        for what, flag in (("object", hit_obj), ("hangar", hit_hangar), (hit_robot, hit_robot)):
            if flag:
                rec = {"t": r.clock, "robot": r.id, "part": part, "with": what,
                       "pos": [float(v) for v in T[:3, 3]]}
                if not self.log["collisions"] or self.log["collisions"][-1]["robot"] != r.id or \
                        abs(self.log["collisions"][-1]["t"] - r.clock) > 2:
                    self.log["collisions"].append(rec)

    # ------------------------------------------------------------------ TLS
    def tls_scan(self, rid: str, az_range, el_range, step_deg: float, max_rays=60_000_000) -> dict:
        r = self.robots[rid]
        c = self.sensors["faro_focus_premium_max"]["sim"]
        step = math.radians(step_deg)
        az = np.arange(az_range[0], az_range[1], step)
        el = np.arange(max(el_range[0], -math.radians(60)), min(el_range[1], math.radians(90)), step)
        if len(az) * len(el) > max_rays:
            raise ValueError("scan too large")
        T = r.T
        o = T[:3, 3].astype(np.float32)
        bias = self.rng.normal(0, c["per_scan_range_bias_m"])
        sa = c["angle_sigma_arcsec"] * ARCSEC
        cos_max = math.cos(math.radians(c["max_incidence_deg"]))
        pts_out, obj_hits = [], 0
        rows = max(1, 3_000_000 // max(1, len(az)))
        for i in range(0, len(el), rows):
            E, A = np.meshgrid(el[i:i + rows], az, indexing="ij")
            A, E = A.ravel(), E.ravel()
            d_w = (sph_dirs(A, E) @ T[:3, :3].T).astype(np.float32)
            t, gid, nrm = self.world.cast(o[None], d_w)
            cosi = np.abs((nrm * d_w).sum(1))
            ok = np.isfinite(t) & (t > c["min_range_m"]) & (t < c["max_range_m"]) & (cosi > cos_max)
            n = int(ok.sum())
            if n == 0:
                continue
            tt = t[ok]
            sig = (c["range_sigma_m"] + c["range_sigma_per_m"] * tt) / np.sqrt(np.maximum(cosi[ok], 0.2))
            rr = tt + bias + self.rng.normal(0, 1, n) * sig
            p = rr[:, None] * sph_dirs(A[ok] + self.rng.normal(0, sa, n), E[ok] + self.rng.normal(0, sa, n))
            pts_out.append(p.astype(np.float32))
            obj_hits += int((gid[ok] == OBJECT_ID).sum())
        pts = np.concatenate(pts_out) if pts_out else np.zeros((0, 3), np.float32)
        nrays = len(az) * len(el)
        dur = nrays / c["effective_point_rate_hz"] + c["scan_overhead_s"]
        # survey spheres, found in a quick low-res dome scan included in the overhead
        tg = self.targets_true
        d = tg - o
        rng_ = np.linalg.norm(d, axis=1)
        cand = rng_ < c["target_max_range_m"]
        vis = np.zeros(len(tg), bool)
        if cand.any():
            # aim at the sphere centre, accept if the ray hits within the sphere radius
            vis[cand] = self.world.line_of_sight(np.repeat(o[None], cand.sum(), 0).astype(np.float32),
                                                 tg[cand].astype(np.float32), tol=0.08)
        Rinv = T[:3, :3].T
        meas = (tg[vis] - o) @ Rinv.T
        rv = rng_[vis][:, None]
        meas = meas + self.rng.normal(0, 1, meas.shape) * np.sqrt(c["target_center_sigma_m"] ** 2 + (sa * rv) ** 2)
        meas = meas[self.rng.permutation(len(meas))]
        # level compensator reading (roll, pitch of the scanner)
        tilt = np.array([math.atan2(T[2, 1], T[2, 2]), -math.asin(np.clip(T[2, 0], -1, 1))])
        tilt = tilt + self.rng.normal(0, c["angle_sigma_arcsec"] * ARCSEC, 2)
        r.clock += dur
        if r.kind == "spot":
            r.battery -= dur / (self.sys["robots"]["spot"]["battery_runtime_min"] * 60)
        rec = {"robot": rid, "t_end": r.clock, "duration_s": dur, "T_true": T.tolist(),
               "az": [float(az_range[0]), float(az_range[1])], "el": [float(el[0]), float(el[-1])],
               "step_deg": step_deg, "rays": nrays, "returns": int(len(pts)), "object_returns": obj_hits,
               "targets_seen": int(vis.sum())}
        self.log["scans"].append(rec)
        self._event(r.clock, rid, f"TLS scan {len(self.log['scans'])}: {nrays/1e6:.1f} M rays, "
                                  f"{vis.sum()} spheres, {dur:.0f} s")
        return {"points": pts, "targets": meas, "tilt": tilt, "duration_s": dur, "scan_index": len(self.log["scans"]) - 1}

    # ------------------------------------------------------------------ log
    def _event(self, t, who, msg):
        self.log["events"].append({"t": float(t), "who": who, "msg": msg})

    def record_estimate(self, scan_index: int, T_est: np.ndarray):
        """Store the autonomy's pose estimate next to the truth, for the truth-side report."""
        self.log["scans"][scan_index]["T_est"] = T_est.tolist()

    def _audit_robot_pairs(self, min_sep=1.0):
        """Time-synced check of every pair of mobile robots' true trajectories."""
        spots = [r for r in self.robots.values() if r.kind in ("spot", "rover")]
        tmax = max(r.clock for r in self.robots.values())
        ts = np.arange(0.0, tmax, 0.5)
        tr = {}
        for r in spots:
            P = np.array(r.path)
            tr[r.id] = np.c_[np.interp(ts, P[:, 0], P[:, 1]), np.interp(ts, P[:, 0], P[:, 2])]
        ids = list(tr)
        for i in range(len(ids)):
            for j in range(i + 1, len(ids)):
                d = np.linalg.norm(tr[ids[i]] - tr[ids[j]], axis=1)
                bad = np.where(d < min_sep)[0]
                if len(bad):
                    k = bad[0]
                    self.log["collisions"].append({"t": float(ts[k]), "robot": ids[i], "with": ids[j],
                                                   "part": "Spot body", "pos": [*map(float, tr[ids[i]][k]), 0.5]})
        self.log["min_robot_separation_m"] = float(min(
            (np.linalg.norm(tr[a] - tr[b], axis=1).min() for a in ids for b in ids if a < b), default=-1))

    def finish(self) -> dict:
        self._audit_robot_pairs()
        for r in self.robots.values():
            self.log["robots"][r.id] = {"kind": r.kind, "path": r.path, "planned": r.planned,
                                        "battery": r.battery, "clock": r.clock}
        self.log["targets"] = self.targets_true.tolist()
        self.log["wall_time_s"] = _time.time() - self.wall_t0
        return self.log
