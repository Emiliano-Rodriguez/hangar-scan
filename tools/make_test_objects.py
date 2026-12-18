"""Unfamiliar layouts for robustness tests (scoring side only; the autonomy never reads them).

    .venv/bin/python tools/make_test_objects.py      -> data/tests/layout_*.stl
"""
import os

import numpy as np
import trimesh
from trimesh.creation import box, cone, cylinder

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "data/tests")
WALL_X, WALL_Y, CLEAR = 40.0, 36.0, 2.0


def T(xyz=(0, 0, 0), rz=0.0, rx=0.0, ry=0.0):
    M = trimesh.transformations.euler_matrix(rx, ry, rz, "sxyz")
    M[:3, 3] = xyz
    return M


def union(parts):
    import manifold3d  # noqa: F401  (trimesh uses it for booleans)
    return trimesh.boolean.union(parts, engine="manifold")


def save(name, m):
    lo, hi = m.bounds
    assert lo[0] > -WALL_X + CLEAR and hi[0] < WALL_X - CLEAR and lo[1] > -WALL_Y + CLEAR and hi[1] < WALL_Y - CLEAR, (name, m.bounds)
    m.export(os.path.join(OUT, f"{name}.stl"))
    print(f"{name:22s} bounds {np.round(lo, 2)} .. {np.round(hi, 2)}  area {m.area:8.1f} m2  watertight {m.is_watertight}")


# 1. the 787 turned to face the other way, yawed as far as the walls allow and shifted
b787 = trimesh.load(os.path.join(ROOT, "data/b787_10.stl"))
for deg in (8, 6, 5, 4, 3, 2):
    m = b787.copy().apply_transform(T(rz=np.radians(180 + deg)))
    lo, hi = m.bounds
    shift = np.array([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, 0.0])
    slack = np.array([WALL_X - CLEAR - (hi[0] - lo[0]) / 2, WALL_Y - CLEAR - (hi[1] - lo[1]) / 2])
    if (slack > 0).all():
        shift[:2] += np.minimum(slack * 0.8, [1.5, 1.0]) * [1, -1]
        m.apply_translation(shift)
        save(f"layout_787_yaw{180 + deg}", m)
        break

# 2. a generator-like unit tucked against the east wall, under the catwalks
gen = union([cylinder(radius=1.0, height=3.2, sections=48, transform=T((0, 0, 1.6), ry=np.pi / 2)),
             box((3.6, 1.6, 0.25), transform=T((0, 0, 0.125))),
             box((0.6, 2.2, 0.9), transform=T((1.9, 0, 0.85)))])
save("layout_near_wall", gen.apply_transform(T((34.5, -6.0, 0))))

# 3. a tall launch-vehicle stage on a stand, right under the crane's parked position (-12, 6)
stage = union([cylinder(radius=1.6, height=11.0, sections=64, transform=T((0, 0, 1.2 + 5.5))),
               cone(radius=1.6, height=3.0, sections=64, transform=T((0, 0, 12.2))),
               *[box((0.3, 0.3, 1.3), transform=T((1.2 * np.cos(a), 1.2 * np.sin(a), 0.65))) for a in np.arange(4) * np.pi / 2 + np.pi / 4],
               cylinder(radius=1.4, height=0.15, sections=48, transform=T((0, 0, 1.25)))])
save("layout_tall_under_crane", stage.apply_transform(T((-12.0, 6.0, 0))))

# 4. a long thin pipe spool on two saddles, at an angle
pipe = union([cylinder(radius=0.3, height=30.0, sections=40, transform=T((0, 0, 1.0), ry=np.pi / 2)),
              *[box((0.4, 0.8, 0.85), transform=T((x, 0, 0.425))) for x in (-10.0, 10.0)],
              cylinder(radius=0.45, height=0.1, sections=40, transform=T((15.05, 0, 1.0), ry=np.pi / 2)),
              cylinder(radius=0.45, height=0.1, sections=40, transform=T((-15.05, 0, 1.0), ry=np.pi / 2))])
save("layout_long_pipe", pipe.apply_transform(T((4.0, -8.0, 0), rz=np.radians(23))))

# 5. a small part on a low cart near a corner, partly under the north-west catwalks
cart = union([box((1.2, 0.8, 0.06), transform=T((0, 0, 0.45))),
              *[cylinder(radius=0.05, height=0.42, sections=16, transform=T((sx * 0.5, sy * 0.3, 0.21))) for sx in (-1, 1) for sy in (-1, 1)],
              box((0.5, 0.3, 0.25), transform=T((0.1, 0, 0.605))),
              cylinder(radius=0.08, height=0.3, sections=24, transform=T((-0.3, 0.1, 0.63)))])
save("layout_corner_cart", cart.apply_transform(T((-33.0, 29.0, 0), rz=np.radians(-35))))
