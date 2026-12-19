# Hangar Scan

An autonomous system that finds an unknown object in an 80 × 72 m aircraft hangar, scans every surface
it can reach, and outputs one stitched point cloud (PLY) in the hangar frame. Everything runs in
simulation. Every robot and sensor is a real commercial product with its real specifications, and
the noise is set worse than the datasheet's best case.

## Demo

https://github.com/user-attachments/assets/682dcc72-33aa-4e7f-99dd-689323e940ba

The web app replaying the 787 run at 100×: the catwalk lidars find the aircraft, then two Spots and the
crane mast scan it (this clip is an earlier run of the same system: 96.9% within 3 mm, 1.04 h simulated,
0 collisions; the final code scores 97.2%, see Results). The same clip is in `docs/demo.mp4`.

## The hard boundary: no object STL in autonomy

```
hangarscan/
  sim/        SIMULATOR: the only code that loads the object STL (raycasting + collision audit).
              Runs in its own process; see sim/process.py.
  autonomy/   AUTONOMY: search, planning, localisation, registration, fusion.
              Loads only the hangar STL. Never imports sim/ or scoring/.
  scoring/    JUDGE VIEW: coverage and RMS against the object STL, run after the mission ends.
  common/     Pure geometry helpers, with no mesh access.
```

The autonomy process never receives the object path. It talks to the simulator child process
through `SimClient`, which forwards a fixed list of calls: search-lidar returns, TLS returns,
unlabelled survey-sphere measurements, and odometry priors. Each of these comes back in the
sensor's own frame, with noise. `tests/test_boundary.py` checks this statically.

## Run it locally

```bash
uv venv -p 3.12 .venv && uv pip install -p .venv -r requirements.txt
# put Hangar_model.stl (and any object STL) in data/
.venv/bin/python run_local.py --object data/b787_10.stl --out out/787 --score
```

Outputs in `--out`: `scan.ply` (the stitched cloud), `report.json` (stations, timing, pose fits,
and the self-check score with `--score`), and `sim_log.json` (true poses, collisions, scans; used by
the viewer).

The web app (the shareable link) lets you upload an STL, watch the run progress, download the PLY,
and play back the run in 3D. Its run list shows only the demo run and the runs your own browser uploaded;
any other run is reachable only by its id.

```bash
.venv/bin/uvicorn server.app:app --host 0.0.0.0 --port 8150
# or in Docker, as deployed:
docker build -t hangar-scan .
docker run -d --name hangar-scan --restart unless-stopped --user 1000:1000 -e HOME=/tmp \
  --memory 26g --pids-limit 1024 -p 8150:8150 \
  -v $PWD/data:/app/data:ro -v $PWD/jobs:/app/jobs hangar-scan
```

Because the app can be public, it limits uploads to 100 MB, allows 3 queued runs, and refuses uploads when the
disk has under 50 GB free (`HANGARSCAN_MAX_UPLOAD_MB`, `HANGARSCAN_MAX_QUEUE`, `HANGARSCAN_MIN_FREE_GB`).

## System (current)

| Role | Product | Qty |
|---|---|---|
| Search, coarse shape, free-space map | Livox Avia lidar on the catwalk railings (12.4 m) | 4 |
| Metrology scan, ground | Boston Dynamics Spot + FARO Trek + FARO Focus Premium Max | 2 |
| Metrology scan, overhead | FARO Focus Premium Max, inverted on a telescopic mast under the existing crane trolley | 1 |
| Pose reference | FARO 145 mm spheres on the walls and catwalk railings, surveyed once with a total station | ~140 |

That is 9 perception sensors out of the 20 allowed. Sensor specs and datasheet links are in
`config/sensors.yaml`, and the layout and platform specs are in `config/system.yaml`.

## Pipeline

1. **Search.** The four Avias integrate their non-repetitive patterns for 3 s. Returns within
   25 cm of the hangar map are removed, the rest is DBSCAN-clustered, and sparse specks are
   dropped. If no dense cluster remains (a small part, or one hidden from the catwalks), every
   scanner does one coarse full-dome sweep from where it stands (Spots at their docks, the crane
   head over the floor), and those returns are clustered instead. Every ray carves free space.
2. **World model.** This is surfels (0.2 m on an aircraft, down to 5 cm on a small part) with
   normals built from all sensed points. *Underside hypotheses* are down-facing surfels placed
   below every column whose underside nobody has seen yet, so the planner goes and looks.
   *Frontier hypotheses* do the same for sides: an unobserved cell next to observed free space,
   under or beside sensed structure (a face toward a wall, a gap the catwalk lidars cannot see
   into), gets a surfel facing the free space, weighted by the area it stands for.
3. **Next-best-view.** Candidates are Spot standing at 1.05 m or sitting at 0.65 m (for views under
   wings and stands) on the verified-free floor, plus crane-mast poses above or beside the object.
   A candidate is kept only if it should see at least 6 survey spheres, so it can register. Each
   candidate is scored by the not-yet-well-scanned area it should see (range, incidence ≤ 70°,
   occlusion tested against the sensed geometry), divided by travel plus scan time. Each Spot works
   only in its own sector around the object (stations and routes), so the Spots never share floor. Surfels that two
   scans failed to improve are dropped.
4. **Motion.** Spot runs Dijkstra on a 0.4 m grid. A cell is free only if its floor was seen
   *and* rays crossed the 0.4–2 m band above it (unknown counts as occupied). The hangar STL's own
   stairs and columns are rasterized in, and so is every column whose lowest known surface is
   below 2.35 m. The crane raises the mast, travels, and lowers it.
5. **Scan.** The FARO scans only the azimuth/elevation window that covers the known object. Its
   angular step is set to one of the scanner's real settings, picked to meet a 4 mm spacing.
6. **Pose.** The starting guess uses only what the robot itself would know: Spot's GraphNav odometry
   (simulated with 5 cm and 1° error) and body IMU (0.5° tilt error), or the crane's position. For Spot
   scans, the tilt is then replaced by the FARO's own dual-axis compensator reading (19″, which the scanner
   reports with every scan). A coarse yaw search (±6°) lines up the unlabelled sphere measurements with the
   surveyed map. Then gated nearest-neighbour association and a weighted rigid fit follow (the
   standard TLS target-registration workflow). Scans with fewer than 4 spheres are discarded rather
   than registered on odometry.
7. **Fusion.** Points near the hangar map are removed (with exact distances, on a subdivided mesh),
   and the rest are cropped to the region grown from the object seen so far. Each scan is reduced
   to 4 mm voxels and spilled to disk in 8 m tiles. The final merge averages voxels across scans,
   tile by tile, so memory stays bounded.

## Results (self-check against the object STL; see `hangarscan/scoring/`)

Final code on `main`. Every run has 0 collisions.

| Object | Within 3 mm | RMS | Sim time | Notes |
|---|---|---|---|---|
| Boeing 787-10 (GMR sample) | 97.2 % | 1.8 mm | 1.11 h | 2 Spots + crane; GMR's sample PLY: 0.13 % |
| 787 turned 188 deg, shifted (< 2 m from a wall) | 97.0 % | 1.7 mm | 1.04 h | unfamiliar layout test (run on the code before the tilt-prior change) |
| Wing section on stands | 98.7 % | 1.3 mm | 0.20 h | |
| 15 m launch stage under the crane's parking spot | 94.3 % | 1.8 mm | 0.17 h | crane parks above it |
| 30 m pipe on saddles, at 23 deg | 92.7 % | | 0.17 h | (run on the code before the tilt-prior change) |
| Vehicle, 0.35 m clearance | 77.5 % | 1.6 mm | 0.11 h | the underside is out of reach |
| Generator unit 3.3 m from the east wall | 76.6 % | 1.3 mm | 0.12 h | 12.4 % of its surface rests on the floor |
| `test_part.stl` (GMR) | 73.8 % | 1.4 mm | 0.10 h | undersides at 0.4–1.3 m |
| Small part on a cart, north-west corner | 68.8 % | 1.2 mm | 0.11 h | cart deck underside at 0.42 m |
| Small bracket (0.4 m, corner) | 65.6 % | 1.0 mm | 0.08 h | 25 % of its surface rests on the floor |

Layout tests are built by `tools/make_test_objects.py`.

### Limits: where the missing coverage is

`python -m hangarscan.scoring.missing_classes <object.stl> <scan.ply>` sorts every surface sample
that is more than 3 mm from the cloud. Share of each object's total surface:

| Object | Covered | Rests on the floor | Underside 0–0.4 m above floor | Underside 0.4–1 m | Underside > 1 m | Narrow gap (< 0.5 m) | Other |
|---|---|---|---|---|---|---|---|
| Vehicle | 77.5 % | 0.4 % | 21.0 % | 0.0 % | 0.0 % | 0.1 % | 0.9 % |
| Generator near wall | 76.8 % | 12.4 % | 0.0 % | 5.2 % | 0.0 % | 4.0 % | 1.6 % |
| `test_part.stl` | 73.5 % | 0.0 % | 0.0 % | 15.5 % | 6.7 % | 2.2 % | 2.2 % |
| Cart, corner | 68.8 % | 0.9 % | 0.0 % | 28.4 % | 0.0 % | 0.0 % | 1.9 % |
| Small bracket | 65.9 % | 25.1 % | 0.9 % | 0.0 % | 0.0 % | 1.0 % | 7.1 % |
| Launch stage | 94.2 % | 0.2 % | 0.0 % | 0.0 % | 5.4 % | 0.0 % | 0.2 % |

- **Faces resting on the floor cannot be scanned by any sensor.** They cap the bracket at about 75 %
  and the generator at about 88 %.
- **Undersides are the rest.** A sitting Spot holds the scanner at 0.65 m, so a face that looks down
  from 0.4–1.3 m is seen edge-on or not at all. The vehicle's 0.35 m clearance would need a crawler.
- **Planning losses are small:** "other" is 0.2–7 % per object.

## Tested, not shipped: underside rover

Branch [`rover`](https://github.com/Emiliano-Rodriguez/hangar-scan/tree/rover) adds an AgileX Scout Mini
carrying a fourth FARO with its scanner 0.16 m off the floor. It runs after the Spots dock and scans
undersides from below. On the corner cart it raised coverage within 3 mm from 68.8 % to 98.0 %
(test_part 73.8 % to 87.5 %, launch stage 94.3 % to 99.6 %). It is not merged because it did not pass
our merge rule: Spot 1 passed within 1 m of the parked rover at the start of three runs, the rover
touched the generator near the wall twice, and the wing, vehicle and bracket scored slightly lower. Its
787 runs were not finished by the submission cutoff.

## Robot and sensor models (viewer)

- **Boston Dynamics Spot:** URDF and visual meshes from
  [rai-opensource/spot_description](https://github.com/rai-opensource/spot_description) (MIT,
  licence in `web/models/spot/LICENSE`), flattened to plain URDF. The viewer trots the legs with
  two-link inverse kinematics while Spot walks, and sits it for low scans.
- **FARO Focus Premium Max, Livox Avia, crane mast:** no vendor publishes these, so
  `tools/make_models.py` builds URDFs to the datasheet dimensions with the real axes: scanner pan
  and mirror spin, and the 8 prismatic stages of the mast.

## Deliverables

| Requirement | Where |
|---|---|
| BOM with prices, sources and justification, plus the system write-up | `docs/BOM.pdf` (built by `docs/build_bom.py` from the configs and a run's `report.json`) |
| Sensor configuration | `config/sensors.yaml` (sensors, datasheet and simulated values), `config/system.yaml` (mounts, robots, targets, planner) |
| Source code | this repository |
| Web app: upload an STL, download the PLY | `server/` + `web/`, Docker image from `Dockerfile` (port 8150) |
| Stitched point cloud | `scan.ply` per run: x, y, z float32 in metres (hangar frame, 0.1 mm grid) and a `sensor` byte; `scan.ply.zst` is the same file compressed |
| Public link | https://hangarscanner.emiliano-rodriguez.com, switched with `tools/public_link.sh on` / `off` / `status` (a Cloudflare named tunnel to the app on :8150; off unless needed) |
| Demo video | top of this README, and `docs/demo.mp4`; `tools/record_demo.py` re-records it (needs `playwright` and Chrome) |
| Collision detection and log | `sim_log.json` per run (`collisions`, `min_robot_separation_m`), summarised in `report.json` |

## Assumptions

- **The hangar crane is free to use.** The brief does not say whether the system may use the overhead
  crane. The design assumes it is available and free to use
  as installed equipment; its price is not in the BOM. Without it, the mast scanner drops out, and the tops the Spots cannot see from the floor go unscanned.
- **The crane mast mount is custom-built.** The mast itself is a catalogue product (Will-Burt Clark
  series electric locking mast). Hanging it upside down under the trolley on a fabricated adapter, with a
  cable reel and a load test, is the one custom-built part of the system, and the vendor would have to
  rate the mast for that (see `docs/BOM.pdf`).
- **No ground-truth poses reach the autonomy.** Every scanner pose in the PLY comes from that scan's
  survey spheres (at least 4). The prior only seeds the sphere matching, and it carries explicit sensor
  noise (`config/sensors.yaml`, `bd_spot_stereo`).
- **Where Spot's tilt estimate comes from.** Roll and pitch in Spot's prior come from its body IMU,
  simulated with 0.5° of error (`imu_tilt_sigma_deg`). Before the sphere fit, the autonomy replaces them
  with the tilt the FARO's dual-axis compensator reports with every scan (19″, simulated with noise;
  `level_prior` in `hangarscan/autonomy/localization.py`). Yaw and position come from GraphNav odometry
  (5 cm, 1°).

## Licence

All rights reserved; GMR may clone, run and evaluate it for the challenge. See `LICENSE`.

## Status

Submitted. The underside rover is on its own branch (see above).
