"""The autonomous mission: search -> plan -> scan -> localise -> fuse, until coverage stalls.

AUTONOMY SIDE. Inputs: the hangar STL, sensor/system configs and a `SimClient`. It never
receives the object STL path; the simulator runs in another process.
"""
from __future__ import annotations

import json
import math
import time

import numpy as np
import open3d as o3d

from hangarscan.autonomy.hangar_map import HangarMap
from hangarscan.autonomy.localization import estimate_pose, level_prior
from hangarscan.autonomy.planner import (GroundGrid, crane_candidates, predicted_gain, scan_sector,
                                         rover_grid, rover_candidates,
                                         spot_candidates)
from hangarscan.autonomy.world_model import WorldModel
from hangarscan.autonomy import fusion
from hangarscan.common.geometry import apply_T


_T0 = time.time()


def log(progress, msg):
    msg = f"[{time.time() - _T0:6.0f}s] {msg}"
    print(msg, flush=True)
    if progress:
        progress(msg)


def run_mission(sim, hangar_stl, sensors_cfg, sys_cfg, out_dir, progress=None):
    t0 = time.time()
    P = sys_cfg["planner"]
    spacing = P["output_spacing_m"]
    hm = HangarMap(hangar_stl)
    pub = sim.public_config()
    targets = pub["survey_targets"]
    wm = WorldModel(sys_cfg)
    wm.set_hangar_obstacles(hm)
    acc = fusion.Accumulator(spacing, out_dir)
    report = {"rounds": [], "scans": []}

    # ---------------------------------------------------------------- 1. search
    log(progress, "search: integrating the 4 catwalk Livox Avia lidars")
    scans = sim.search_scan()
    obj_all = []
    for s in scans:
        T = s["T_mount"]
        w = apply_T(T, s["points"].astype(np.float64))
        wm.carve(T[:3, 3], w)
        keep = hm.not_hangar(w, 0.25) & (w[:, 2] < 20.0)
        obj_all.append((T[:3, 3], w[keep]))
    keep_obj = _clusters(obj_all, eps=0.6, min_pts=15)
    method = "lidar"
    if not keep_obj:
        # Nothing convincing (a small part, or one hidden from the catwalks): every scanner does
        # one fast, coarse full-dome sweep from where it stands. Docked Spots in the four corners
        # plus the crane head above the floor see all of it at ~5 cm spacing.
        log(progress, "search: lidars found no dense cluster; full-dome TLS sweep from all scanners")
        method = "tls sweep"
        sweep = []
        for rid in pub["robots"]:
            T_prior = sim.pose_prior(rid)
            res = sim.tls_scan(rid, (-math.pi, math.pi), (-math.radians(60), math.radians(90)), 0.07)
            if rid != "crane":
                T_prior = level_prior(T_prior, res["tilt"])
            T_est, _ = estimate_pose(res["targets"], targets, T_prior)
            sim.record_estimate(res["scan_index"], T_est)
            w = apply_T(T_est, res["points"].astype(np.float64))
            wm.carve(T_est[:3, 3], w)
            keep = hm.not_hangar(w, 0.05) & (w[:, 2] < 20.0)
            sweep.append((T_est[:3, 3], w[keep]))
            acc.add(w[keep], res["scan_index"])
            report["scans"].append({"robot": rid, "index": res["scan_index"], "sweep": True})
        keep_obj = _clusters(sweep, eps=0.3, min_pts=25)
    if not keep_obj:
        raise RuntimeError("search found nothing outside the hangar map")
    n_found = 0
    for o, p in keep_obj:
        wm.add_object_points(p, o)
        n_found += len(p)
    lo, hi = wm.bbox()
    # surfel size follows the object: 0.2 m on an aircraft, down to 5 cm on a small part
    wm.surf_v = float(np.clip(np.linalg.norm(hi - lo) / 30.0, 0.05, P["voxel_m"]))
    log(progress, f"search ({method}): object found, {n_found} points, box {np.round(lo,1).tolist()} .. {np.round(hi,1).tolist()}")
    report["search"] = {"method": method, "points": int(n_found), "bbox": [lo.tolist(), hi.tolist()]}
    wm.rebuild_surfels()

    all_robots = [rid for rid, r in pub["robots"].items()]
    rovers = [r for r in all_robots if pub["robots"][r]["kind"] == "rover"]
    robots = [r for r in all_robots if r not in rovers]      # rounds: Spots + crane
    spots = [r for r in robots if pub["robots"][r]["kind"] == "spot"]
    pos = {r: (np.array(pub["robots"][r]["dock"], float) if pub["robots"][r]["dock"] else None) for r in robots}
    pos["crane"] = np.array([-12.0, 6.0, sys_cfg["robots"]["crane_mast"]["max_tip_z"]])
    rng_lim = P["scan_range_m"]

    # ---------------------------------------------------------------- 2. rounds
    for s in spots:
        wm.stereo_free(pos[s][:2])
    for rnd in range(P["max_rounds"]):
        wm.rebuild_surfels()
        S = wm.surfels
        grid = GroundGrid(wm, sys_cfg, [tuple(pos[s][:2]) for s in spots])
        scene = wm.proxy_scene()
        sc_spot = spot_candidates(grid, wm)
        sc_crane = crane_candidates(wm, sys_cfg)
        if len(sc_spot):
            sp = sys_cfg["robots"]["spot"]
            spot_xyz = np.vstack([np.c_[sc_spot, np.full(len(sc_spot), sp["scanner_height_m"])],
                                  np.c_[sc_spot, np.full(len(sc_spot), sp["scanner_height_sit_m"])]])
        else:
            spot_xyz = np.zeros((0, 3))
        # a station is only useful if the scanner will see enough survey spheres to register
        n_raw = (len(spot_xyz), len(sc_crane))
        spot_xyz = spot_xyz[_sees_spheres(scene, spot_xyz, targets)] if len(spot_xyz) else spot_xyz
        sc_crane = sc_crane[_sees_spheres(scene, sc_crane, targets)] if len(sc_crane) else sc_crane
        pending = np.zeros(len(S["c"]), bool)
        g_spot = predicted_gain(wm, scene, spot_xyz, rng_lim, P["max_incidence_deg"], pending)
        g_crane = predicted_gain(wm, scene, sc_crane, rng_lim, P["max_incidence_deg"], pending) if len(sc_crane) else []
        area = wm.surf_v ** 2
        # a station must add at least this much: 0.5 m2 on big objects, 1 % of the area on smaller ones
        min_gain = min(P["min_gain_m2"], 0.01 * S["w"][S["cnt"] > 0].sum())
        plan = {r: [] for r in robots}
        used = []
        # deconfliction: each Spot works only in its own angular sector around the object's
        # centre (the sector facing its dock: quadrants with 4 Spots, halves with 2), so two
        # Spots never share floor space
        blo, bhi = wm.bbox()
        ctr = (blo[:2] + bhi[:2]) / 2
        dock_ang = np.array([np.arctan2(*(np.array(pub["robots"][s]["dock"], float) - ctr)[::-1]) for s in spots])
        def zone(xy):
            a = np.arctan2(xy[1] - ctr[1], xy[0] - ctr[0])
            return int(np.argmin(np.abs(np.angle(np.exp(1j * (dock_ang - a))))))
        my_zone = {s: i for i, s in enumerate(spots)}
        # routes as well as stations stay in each Spot's sector near the object
        R = 0.5 * float(np.linalg.norm(bhi[:2] - blo[:2])) + 8.0
        grids = {s: grid.restricted(grid.sector_mask(ctr, dock_ang, my_zone[s], R)) if len(spots) > 1 else grid
                 for s in spots}
        dmaps = {s: grids[s].dijkstra(pos[s][:2]) for s in spots}
        cand_zone = np.array([zone(c) for c in spot_xyz]) if len(spot_xyz) else np.zeros(0, int)
        for k in range(P["stations_per_round_per_robot"]):
            for rid in robots:
                best, bu = None, 0.0
                if rid == "crane":
                    for i, (c, g) in enumerate(zip(sc_crane, g_crane)):
                        gain = S["w"][g][~pending[g]].sum()
                        if gain < min_gain or any(np.linalg.norm(c - u) < 2.5 for u in used):
                            continue
                        last = plan[rid][-1]["xyz"] if plan[rid] else pos[rid]
                        tz = _crane_travel_z(wm, last, c, sys_cfg)
                        tt = (max(abs(c[0] - last[0]) / 0.5, abs(c[1] - last[1]) / 0.33)
                              + (abs(tz - last[2]) + abs(tz - c[2])) / 0.15 + 120)
                        u = gain / tt
                        if u > bu:
                            best, bu = ("crane", i, c, gain), u
                else:
                    dist, _ = dmaps[rid]
                    for i, (c, g) in enumerate(zip(spot_xyz, g_spot)):
                        if cand_zone[i] != my_zone[rid]:
                            continue
                        gain = S["w"][g][~pending[g]].sum()
                        if gain < min_gain or any(np.linalg.norm(c - u) < 2.5 for u in used):
                            continue
                        d = dist[grid.cell(c[:2])]
                        if not np.isfinite(d):
                            continue
                        if plan[rid]:
                            d = 1.3 * np.linalg.norm(c[:2] - plan[rid][-1]["xyz"][:2])
                        u = gain / (d / 1.0 + 120)
                        if u > bu:
                            best, bu = ("spot", i, c, gain), u
                if best:
                    kind, i, c, gain = best
                    g = (g_crane if kind == "crane" else g_spot)[i]
                    pending[g] = True
                    used.append(c)
                    plan[rid].append({"xyz": c, "gain_m2": gain, "keys": S["key"][g].tolist()})
        n_planned = sum(len(v) for v in plan.values())
        gs = [S["w"][g].sum() for g in list(g_spot) + list(g_crane)]
        reach = sum(np.isfinite(dmaps[s][0][grid.cell(c[:2])]) for s in spots for c in spot_xyz) if spots else 0
        log(progress, f"  candidates: spot {n_raw[0]} -> {len(spot_xyz)} with spheres ({reach} reachable), "
                      f"crane {n_raw[1]} -> {len(sc_crane)}; best predicted gain {max(gs, default=0):.2f} m2, "
                      f"min {min_gain:.2f} m2; free floor {grid.free.mean()*100:.0f}%")
        log(progress, f"round {rnd + 1}: {len(S['c'])} surfels, {S['done'].mean()*100:.1f}% scanned well, "
                      f"{n_planned} stations planned, {wm.n_hypotheses} underside and {wm.n_frontiers} frontier hypotheses")
        if n_planned == 0:
            break

        # ------------------------------------------------------------ execute
        for rid in robots:
            for st in plan[rid]:
                c = st["xyz"]
                if rid == "crane":
                    sim.move_crane(rid, c.tolist(), _crane_travel_z(wm, pos[rid], c, sys_cfg))
                else:
                    g_r = grids[rid]
                    if sim.battery(rid) < 0.2:
                        _go_dock(sim, g_r, rid, pos, pub)
                    dist, prev = g_r.dijkstra(pos[rid][:2])
                    gc = g_r.cell(c[:2])
                    if not np.isfinite(dist[gc]):
                        continue
                    way = g_r.path(prev, gc)[1:] + [c[:2]]
                    stance = "sit" if c[2] < sys_cfg["robots"]["spot"]["scanner_height_m"] - 0.1 else "stand"
                    sim.move_spot(rid, [w.tolist() for w in way], stance)
                pos[rid] = np.array(c, float)
                if rid != "crane":
                    wm.stereo_free(c[:2])
                T_prior = sim.pose_prior(rid)
                sec = scan_sector(T_prior, wm.pts, spacing, rmax=rng_lim[1] * 1.8)
                if sec is None:
                    continue
                (az, el, step) = sec
                res = sim.tls_scan(rid, az, el, step)
                if rid != "crane":
                    T_prior = level_prior(T_prior, res["tilt"])
                T_est, info = estimate_pose(res["targets"], targets, T_prior)
                sim.record_estimate(res["scan_index"], T_est)
                wm.note_attempt(st["keys"])
                if info["n_targets"] < 4:
                    # odometry alone is ~5 cm: these points would smear the cloud. Drop them.
                    log(progress, f"  {rid} scan {res['scan_index']}: only {info['n_targets']} spheres, scan discarded")
                    report["scans"].append({"robot": rid, "index": res["scan_index"], "discarded": True})
                    continue
                w = apply_T(T_est, res["points"].astype(np.float64))
                o = T_est[:3, 3]
                wm.carve(o, w)
                keep = (w[:, 2] < 20.0) & (w[:, 2] > 0.02)
                idx = np.where(keep)[0]
                keep[idx] = wm.near_object(w[idx])
                idx = np.where(keep)[0]
                keep[idx] = hm.not_hangar(w[idx], 0.02)
                obj = w[keep]
                acc.add(obj, res["scan_index"])
                wm.add_object_points(obj, o)
                wm.rebuild_surfels()
                newly = wm.mark_scanned(obj, o, math.radians(step), spacing)
                report["scans"].append({"robot": rid, "index": res["scan_index"], "step_deg": step,
                                        "object_points": int(len(obj)), "targets": info["n_targets"],
                                        "target_rms_mm": None if info["rms_m"] is None else info["rms_m"] * 1e3,
                                        "new_surfels": newly})
                log(progress, f"  {rid} scan {res['scan_index']}: {len(obj)/1e6:.2f} M object pts, "
                              f"{info['n_targets']} spheres (rms {1e3*(info['rms_m'] or 0):.2f} mm), +{newly} surfels")
        report["rounds"].append({"planned": n_planned, "done_fraction": wm.done_fraction()})

    # ---------------------------------------------------------------- 3. output
    for s in spots:
        if pos[s] is not None:
            dock = np.array(pub["robots"][s]["dock"], float)
            grid = GroundGrid(wm, sys_cfg, [tuple(pos[x][:2]) for x in spots])
            g_r = grids.get(s, grid) if "grids" in dir() else grid
            dist, prev = g_r.dijkstra(pos[s][:2])
            if not np.isfinite(dist[g_r.cell(dock)]):
                g_r = grid
                dist, prev = grid.dijkstra(pos[s][:2])
            grid = g_r
            gc = grid.cell(dock)
            if np.isfinite(dist[gc]):
                sim.move_spot(s, [w.tolist() for w in grid.path(prev, gc)[1:]] + [dock.tolist()])
    # ---------------------------------------------------------------- 2b. underside rover
    # Runs after the Spots are back on their docks, so it never shares floor with them. It only
    # goes where its own grid allows: under an object only once rays have shown that space empty.
    for rid in rovers:
        rv = sys_cfg["robots"]["rover"]
        pos[rid] = np.array(pub["robots"][rid]["dock"], float)
        sim.wait_until(rid, max([sim.clock(s) for s in spots] + [0.0]))
        n_rover = 0
        cur_ap = pos[rid][:2].copy()            # where the rover can turn: its approach cell
        for rnd in range(rv["max_rounds"]):
            wm.rebuild_surfels()
            S = wm.surfels
            base = GroundGrid(wm, sys_cfg, [tuple(pos[s][:2]) for s in spots] + [tuple(pos[rid][:2])])
            g = rover_grid(wm, sys_cfg, base)
            scene = wm.proxy_scene()
            xy, apx = rover_candidates(g, wm)
            cand = np.c_[xy, np.full(len(xy), rv["scanner_height_m"])] if len(xy) else np.zeros((0, 3))
            n_raw = len(cand)
            if len(cand):
                ok = _sees_spheres(scene, cand, targets)
                cand, apx = cand[ok], apx[ok]
            pending = np.zeros(len(S["c"]), bool)
            gains = predicted_gain(wm, scene, cand, (0.7, rng_lim[1]), 78, pending)
            min_gain = min(P["min_gain_m2"], 0.01 * S["w"][S["cnt"] > 0].sum())
            dist, _ = g.dijkstra(cur_ap)
            plan, last = [], cur_ap
            for k in range(rv["stations_per_round"]):
                best, bu = None, 0.0
                for i, (c, gi) in enumerate(zip(cand, gains)):
                    gain = S["w"][gi][~pending[gi]].sum()
                    if gain < min_gain or any(np.linalg.norm(c[:2] - u["xyz"][:2]) < 1.0 for u in plan):
                        continue
                    d = dist[g.cell(apx[i])]
                    if not np.isfinite(d):
                        continue
                    if plan:
                        d = 1.3 * np.linalg.norm(apx[i] - last)
                    d += 2 * np.linalg.norm(c[:2] - apx[i])
                    u = gain / (d / rv["speed_mps"] + 100)
                    if u > bu:
                        best, bu = (i, c, gain), u
                if not best:
                    break
                i, c, gain = best
                pending[gains[i]] = True
                plan.append({"xyz": c, "ap": apx[i], "gain_m2": gain, "keys": S["key"][gains[i]].tolist()})
                last = apx[i]
            log(progress, f"rover round {rnd + 1}: {n_raw} -> {len(cand)} candidates with spheres, "
                          f"{int(g.under.sum())} cells under the object open to it, {len(plan)} stations planned")
            if not plan:
                break
            round_new = 0
            for st in plan:
                c, ap = st["xyz"], st["ap"]
                dist, prev = g.dijkstra(cur_ap)
                gc = g.cell(ap)
                if not np.isfinite(dist[gc]):
                    continue
                rev = np.linalg.norm(pos[rid][:2] - cur_ap) > 0.05
                way = ([cur_ap.tolist()] if rev else []) + [w.tolist() for w in g.path(prev, gc)[1:]] + [ap.tolist()]
                if np.linalg.norm(c[:2] - ap) > 0.05:
                    way.append(c[:2].tolist())
                sim.move_rover(rid, way, reverse_first=rev)
                pos[rid] = np.array(c, float)
                cur_ap = np.array(ap, float)
                T_prior = sim.pose_prior(rid)
                # undersides are seen at grazing angles from 0.16 m: halve the angular step
                sec = scan_sector(T_prior, wm.pts, spacing / 2, rmax=rng_lim[1] * 1.8)
                if sec is None:
                    continue
                (az, el, step) = sec
                res = sim.tls_scan(rid, az, el, step)
                T_prior = level_prior(T_prior, res["tilt"])
                T_est, info = estimate_pose(res["targets"], targets, T_prior)
                sim.record_estimate(res["scan_index"], T_est)
                wm.note_attempt(st["keys"])
                if info["n_targets"] < 4:
                    log(progress, f"  {rid} scan {res['scan_index']}: only {info['n_targets']} spheres, scan discarded")
                    report["scans"].append({"robot": rid, "index": res["scan_index"], "discarded": True})
                    continue
                w = apply_T(T_est, res["points"].astype(np.float64))
                o = T_est[:3, 3]
                wm.carve(o, w)
                keep = (w[:, 2] < 20.0) & (w[:, 2] > 0.02)
                idx = np.where(keep)[0]
                keep[idx] = wm.near_object(w[idx])
                idx = np.where(keep)[0]
                keep[idx] = hm.not_hangar(w[idx], 0.02)
                obj = w[keep]
                acc.add(obj, res["scan_index"])
                wm.add_object_points(obj, o)
                wm.rebuild_surfels()
                newly = wm.mark_scanned(obj, o, math.radians(step), spacing)
                round_new += newly
                n_rover += 1
                report["scans"].append({"robot": rid, "index": res["scan_index"], "step_deg": step,
                                        "object_points": int(len(obj)), "targets": info["n_targets"],
                                        "target_rms_mm": None if info["rms_m"] is None else info["rms_m"] * 1e3,
                                        "new_surfels": newly})
                log(progress, f"  {rid} scan {res['scan_index']}: {len(obj)/1e6:.2f} M object pts, "
                              f"{info['n_targets']} spheres (rms {1e3*(info['rms_m'] or 0):.2f} mm), +{newly} surfels")
            if round_new == 0:
                break                              # the last round found nothing new: stop
        # back to its dock
        base = GroundGrid(wm, sys_cfg, [tuple(pos[s][:2]) for s in spots] + [tuple(pos[rid][:2])])
        g = rover_grid(wm, sys_cfg, base)
        dock = np.array(pub["robots"][rid]["dock"], float)
        dist, prev = g.dijkstra(cur_ap)
        if np.linalg.norm(pos[rid][:2] - dock) > 0.5 and np.isfinite(dist[g.cell(dock)]):
            rev = np.linalg.norm(pos[rid][:2] - cur_ap) > 0.05
            sim.move_rover(rid, ([cur_ap.tolist()] if rev else []) +
                           [w.tolist() for w in g.path(prev, g.cell(dock))[1:]] + [dock.tolist()], reverse_first=rev)
        report["rover_scans"] = n_rover
    robots = all_robots
    clocks = {r: sim.clock(r) for r in robots}
    ply = f"{out_dir}/scan.ply"
    robot_ids = {r: i + 1 for i, r in enumerate(robots)}
    sensor_of = {sc["index"]: robot_ids[sc["robot"]] for sc in report["scans"] if not sc.get("discarded")}
    n_pts = acc.write_ply(ply, sensor_of, preview=f"{out_dir}/preview.bin")
    report["sensor_ids"] = robot_ids
    acc.cleanup()
    report.update({"points": int(n_pts), "sim_time_s": max(clocks.values()), "clocks": clocks,
                   "wall_time_s": time.time() - t0, "done_fraction": wm.done_fraction(), "ply": ply})
    log(progress, f"done: {n_pts/1e6:.2f} M points, sim time {max(clocks.values())/3600:.2f} h")
    return report


def _crane_travel_z(wm, a, b, sys_cfg, corridor=2.5):
    """Lowest safe mast height for a straight crane move a -> b: the known object under the
    corridor, plus the mast's clearance and 0.5 m of margin. Unknown space is not an issue up
    here: the catwalk lidars and earlier scans see the object's top from above."""
    c = sys_cfg["robots"]["crane_mast"]
    a, b = np.asarray(a, float), np.asarray(b, float)
    P = wm.pts
    ab = b[:2] - a[:2]
    L2 = max(float(ab @ ab), 1e-9)
    t = np.clip(((P[:, :2] - a[:2]) @ ab) / L2, 0, 1)
    d = np.linalg.norm(P[:, :2] - (a[:2] + t[:, None] * ab), axis=1)
    near = P[d < corridor, 2]
    top = (near.max() if len(near) else 0.0) + c["clearance_m"] + 0.5
    return float(np.clip(max(top, a[2], b[2]), 0, c["max_tip_z"]))


def _sees_spheres(scene, cand, targets, need=6, rmax=42.0):
    """Predict how many survey spheres each candidate sees past the sensed object."""
    ok = np.zeros(len(cand), bool)
    for i, c in enumerate(cand):
        d = targets - c
        r = np.linalg.norm(d, axis=1)
        m = r < rmax
        if m.sum() < need:
            continue
        rays = np.concatenate([np.repeat(c[None], m.sum(), 0), d[m] / r[m, None]], 1).astype(np.float32)
        t = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        ok[i] = (t >= r[m] - 0.1).sum() >= need
    return ok


def _clusters(parts, eps, min_pts):
    """DBSCAN over all candidate returns; keep dense clusters (a real object), drop specks."""
    cand = np.vstack([p for _, p in parts]) if parts else np.zeros((0, 3))
    if len(cand) < min_pts:
        return []
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cand))
    lab = np.array(pc.cluster_dbscan(eps=eps, min_points=6))
    good = lab >= 0
    if not good.any():
        return []
    sizes = np.bincount(lab[good])
    keep = np.where(sizes >= max(min_pts, 0.002 * sizes.sum()))[0]
    mask = np.isin(lab, keep)
    out, off = [], 0
    for o, p in parts:
        m = mask[off:off + len(p)]
        off += len(p)
        if m.any():
            out.append((o, p[m]))
    return out


def _go_dock(sim, grid, rid, pos, pub):
    dock = np.array(pub["robots"][rid]["dock"], float)
    dist, prev = grid.dijkstra(pos[rid][:2])
    gc = grid.cell(dock)
    if np.isfinite(dist[gc]):
        sim.move_spot(rid, [w.tolist() for w in grid.path(prev, gc)[1:]] + [dock.tolist()])
        sim.dock_and_charge(rid)
        pos[rid] = np.r_[dock, 0.0]
