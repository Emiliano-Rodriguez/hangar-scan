#!/usr/bin/env python3
"""Run the full simulation locally: object STL in, stitched PLY out.

    python run_local.py --object data/b787_10.stl --out out/run1

The object STL goes only to the simulator process (and to scoring after the run, if
--score is given). The autonomy stack in this process never opens it.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import yaml

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--object", required=True, help="object STL (simulator + scoring only)")
    ap.add_argument("--hangar", default=os.path.join(ROOT, "data/Hangar_model.stl"))
    ap.add_argument("--out", default=os.path.join(ROOT, "out", time.strftime("run-%Y%m%d-%H%M%S")))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--spacing", type=float, help="override output point spacing (m)")
    ap.add_argument("--rounds", type=int, help="override max planning rounds")
    ap.add_argument("--score", action="store_true", help="score against the object STL after the run")
    ap.add_argument("--spots", type=int, help="number of Spots (default 2, from config/system.yaml)")
    a = ap.parse_args(argv)
    run(a.object, a.hangar, a.out, a.seed, a.spacing, a.rounds, a.score, spots=a.spots)


def run(object_stl, hangar_stl, out, seed=0, spacing=None, rounds=None, score=True, progress=None, spots=None):
    from hangarscan.sim.process import SimClient
    from hangarscan.autonomy.mission import run_mission

    os.makedirs(out, exist_ok=True)
    sensors = yaml.safe_load(open(os.path.join(ROOT, "config/sensors.yaml")))
    system = yaml.safe_load(open(os.path.join(ROOT, "config/system.yaml")))
    if spacing:
        system["planner"]["output_spacing_m"] = spacing
    if rounds:
        system["planner"]["max_rounds"] = rounds
    if spots:
        sp = system["robots"]["spot"]
        sp["count"] = spots
    sim = SimClient(hangar_stl, object_stl, sensors, system, seed)
    try:
        report = run_mission(sim, hangar_stl, sensors, system, out, progress)
        simlog = sim.finish()
    finally:
        sim.close()
    json.dump(simlog, open(os.path.join(out, "sim_log.json"), "w"))
    if score:
        from hangarscan.scoring.evaluate import evaluate
        report["score"] = evaluate(object_stl, report["ply"], simlog)
        if progress:
            progress("score: " + json.dumps(report["score"]))
    json.dump(report, open(os.path.join(out, "report.json"), "w"), indent=1, default=float)
    print(json.dumps(report.get("score", {}), indent=1))
    return report


if __name__ == "__main__":
    main()
