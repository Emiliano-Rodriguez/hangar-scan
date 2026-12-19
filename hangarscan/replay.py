"""Builds the viewer's replay files from a finished run (sim log + report + PLY)."""
from __future__ import annotations

import json
import os

import numpy as np



def _lidars():
    import yaml
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config/system.yaml")))
    return [{"id": m["id"], "pos": m["pos"], "aim": m["aim"]} for m in cfg["search_lidars"]["mounts"]]


def build(out_dir: str, preview_points: int = 600_000):
    log = json.load(open(os.path.join(out_dir, "sim_log.json")))
    rep = json.load(open(os.path.join(out_dir, "report.json")))
    robots = {}
    for rid, r in log["robots"].items():
        path = r["path"]
        step = max(1, len(path) // 4000)
        robots[rid] = {"kind": r["kind"], "path": path[::step] + [path[-1]], "planned": r["planned"]}
    scans = []
    for s in log["scans"]:
        T = np.array(s["T_true"])
        scans.append({"robot": s["robot"], "t_end": s["t_end"], "duration": s["duration_s"],
                      "pos": T[:3, 3].tolist(), "R": T[:3, :3].tolist(), "az": s["az"], "el": s["el"],
                      "step": s["step_deg"], "returns": s["returns"], "targets": s["targets_seen"]})
    replay = {"robots": robots, "scans": scans, "collisions": log["collisions"],
              "events": sorted(log["events"], key=lambda e: e["t"]),
              "targets": log["targets"], "search": log["search"], "report": rep,
              "lidars": _lidars(), "docks": [r["path"][0][1:3] for r in log["robots"].values() if r["kind"] in ("spot", "rover")],
              "t_end": max(r["clock"] for r in log["robots"].values())}
    json.dump(replay, open(os.path.join(out_dir, "replay.json"), "w"))
    # preview.bin (x, y, z, scan index) is written by the fusion step
    return replay
