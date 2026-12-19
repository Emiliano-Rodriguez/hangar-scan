"""Build the viewer models that no vendor publishes: FARO Focus Premium Max, Livox Avia and the
crane mast. Each is a URDF with OBJ meshes made to the datasheet dimensions and with the real
moving axes (scanner pan and mirror spin, mast telescoping). Spot's URDF comes from
rai-opensource/spot_description (MIT), in web/models/spot.

    .venv/bin/python tools/make_models.py
"""
import os

import numpy as np
import trimesh
from trimesh.creation import box, cylinder, annulus

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "web/models")


def rounded_box(ext, r, sections=8):
    """Box with rounded vertical edges (a hull of four cylinders)."""
    x, y, z = np.asarray(ext) / 2 - [r, r, 0]
    parts = [cylinder(radius=r, height=ext[2], sections=sections * 4,
                      transform=trimesh.transformations.translation_matrix([sx * x, sy * y, 0]))
             for sx in (-1, 1) for sy in (-1, 1)]
    return trimesh.util.concatenate(parts).convex_hull


def T(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    M = trimesh.transformations.euler_matrix(*rpy, "sxyz")
    M[:3, 3] = xyz
    return M


def colored(mesh, rgb):
    mesh.visual.face_colors = np.r_[rgb, 255]
    return mesh


def save(name, meshes):
    d = os.path.join(OUT, name, "meshes")
    os.makedirs(d, exist_ok=True)
    for k, parts in meshes.items():
        m = trimesh.util.concatenate(parts)
        m.export(os.path.join(d, f"{k}.obj"), include_texture=False)
    return d


def link(name, mesh=None, rgba="0.8 0.8 0.8 1", xyz="0 0 0", rpy="0 0 0"):
    if mesh is None:
        return f'  <link name="{name}"/>\n'
    return (f'  <link name="{name}">\n    <visual>\n      <origin xyz="{xyz}" rpy="{rpy}"/>\n'
            f'      <geometry><mesh filename="meshes/{mesh}.obj"/></geometry>\n'
            f'      <material name="{name}_m"><color rgba="{rgba}"/></material>\n    </visual>\n  </link>\n')


def joint(name, typ, parent, child, xyz="0 0 0", rpy="0 0 0", axis="0 0 1", lo=None, hi=None):
    s = f'  <joint name="{name}" type="{typ}">\n    <parent link="{parent}"/>\n    <child link="{child}"/>\n'
    s += f'    <origin xyz="{xyz}" rpy="{rpy}"/>\n'
    if typ != "fixed":
        s += f'    <axis xyz="{axis}"/>\n'
    if lo is not None:
        s += f'    <limit lower="{lo}" upper="{hi}" effort="100" velocity="1"/>\n'
    return s + "  </joint>\n"


def write_urdf(name, body, comment):
    with open(os.path.join(OUT, name, f"{name}.urdf"), "w") as f:
        f.write(f'<?xml version="1.0"?>\n<!-- {comment} -->\n<robot name="{name}">\n{body}</robot>\n')


# ------------------------------------------------------------------ FARO Focus Premium Max
# Datasheet: 230 x 183 x 103 mm, 4.4 kg. Two side housings carry a mirror unit that spins about
# the horizontal axis; the whole body pans about the vertical axis on its base.
# Frame: origin at the mirror centre (the scan origin), z up.
W, D, H = 0.183, 0.103, 0.230         # across, depth, height
side_w = 0.055
gap = W - 2 * side_w
dark, grey, light = [40, 44, 52], [90, 96, 105], [215, 218, 222]
base = [colored(cylinder(radius=0.05, height=0.03, sections=32, transform=T((0, 0, -0.115))), dark)]
housing = []
for s in (-1, 1):
    housing.append(colored(rounded_box((side_w, D, H - 0.02), 0.012).apply_transform(
        T((s * (gap / 2 + side_w / 2), 0, -0.005))), light))
housing.append(colored(box((gap, D, 0.035), transform=T((0, 0, -0.0825))), grey))      # bottom bridge
housing.append(colored(cylinder(radius=0.012, height=0.006, sections=16,                 # display
                                transform=T((W / 2 + 0.001, 0, 0.04), (0, np.pi / 2, 0))), dark))
mirror = [colored(cylinder(radius=0.034, height=gap - 0.006, sections=32,
                           transform=T((0, 0, 0), (0, np.pi / 2, 0))), grey),
          colored(box((gap - 0.01, 0.062, 0.004), transform=T((0, 0, 0), (np.pi / 4, 0, 0))), [150, 190, 230])]
save("faro_focus", {"base": base, "housing": housing, "mirror": mirror})
write_urdf("faro_focus",
           link("base", "base", "0.16 0.17 0.2 1") + link("housing", "housing", "0.84 0.85 0.87 1") +
           link("mirror", "mirror", "0.6 0.74 0.9 1") +
           joint("pan", "continuous", "base", "housing") +
           joint("spin", "continuous", "housing", "mirror", axis="1 0 0"),
           "FARO Focus Premium Max, modelled to the datasheet envelope (230 x 183 x 103 mm). "
           "Joints: pan (vertical) and mirror spin (horizontal), as on the real scanner.")

# ------------------------------------------------------------------ Livox Avia
# Datasheet: 91 x 61.2 x 64.8 mm, 498 g. Round optical window on the front face, finned back.
# Frame: origin at the optical centre, looking along +x.
avia_body = [colored(rounded_box((0.0648, 0.091, 0.0612), 0.008).apply_transform(T((-0.03, 0, 0))), [30, 32, 36])]
for i in range(6):
    avia_body.append(colored(box((0.012, 0.004, 0.05), transform=T((-0.068, -0.035 + i * 0.014, 0))), [55, 58, 64]))
window = [colored(cylinder(radius=0.024, height=0.004, sections=40, transform=T((0.003, 0, 0), (0, np.pi / 2, 0))), [20, 40, 70]),
          colored(annulus(r_min=0.024, r_max=0.029, height=0.004, sections=40).apply_transform(T((0.003, 0, 0), (0, np.pi / 2, 0))), [120, 124, 130])]
clamp = [colored(cylinder(radius=0.02, height=0.12, sections=24, transform=T((-0.03, 0, -0.09))), [70, 74, 80]),
         colored(box((0.08, 0.06, 0.012), transform=T((-0.03, 0, -0.036))), [70, 74, 80])]
save("livox_avia", {"body": avia_body, "window": window, "clamp": clamp})
write_urdf("livox_avia",
           link("clamp", "clamp", "0.27 0.29 0.31 1") + link("body", "body", "0.12 0.13 0.14 1") +
           link("window", "window", "0.1 0.18 0.3 1") +
           joint("tilt", "fixed", "clamp", "body") + joint("window_fix", "fixed", "body", "window"),
           "Livox Avia, modelled to the datasheet envelope (91 x 61.2 x 64.8 mm) on a rail clamp.")

# ------------------------------------------------------------------ crane mast
# Clark-series style telescopic mast hung under the crane trolley: a trolley carriage on the
# bridge, nine nested tube sections (prismatic joints), and the FARO head mount at the tip.
# Frame: origin at the trolley's underside, z up; sections extend downwards.
SEC, SEC_LEN = 9, 2.1
carriage = [colored(box((1.4, 1.0, 0.45), transform=T((0, 0, 0.225))), [230, 180, 40]),
            colored(box((1.6, 0.25, 0.2), transform=T((0, 0.55, 0.35))), [60, 60, 60]),
            colored(box((1.6, 0.25, 0.2), transform=T((0, -0.55, 0.35))), [60, 60, 60]),
            colored(cylinder(radius=0.25, height=0.3, sections=32, transform=T((0, 0, -0.15))), [70, 74, 80])]
parts = {"carriage": carriage}
for i in range(SEC):
    r = 0.2 - i * 0.018
    parts[f"tube{i}"] = [colored(annulus(r_min=r - 0.012, r_max=r, height=SEC_LEN, sections=36)
                                 .apply_transform(T((0, 0, -SEC_LEN / 2))), [200, 204, 210]),
                         colored(annulus(r_min=r - 0.012, r_max=r + 0.012, height=0.06, sections=36)
                                 .apply_transform(T((0, 0, -SEC_LEN + 0.03))), [60, 64, 70])]
parts["head_mount"] = [colored(box((0.25, 0.2, 0.03), transform=T((0, 0, -0.015))), [60, 64, 70]),
                       colored(cylinder(radius=0.03, height=0.1, sections=24, transform=T((0, 0, -0.08))), [60, 64, 70])]
save("crane_mast", parts)
body = link("carriage", "carriage", "0.9 0.7 0.16 1")
prev = "carriage"
for i in range(SEC):
    body += link(f"tube{i}", f"tube{i}", "0.8 0.81 0.83 1")
    body += joint(f"stage{i}", "fixed" if i == 0 else "prismatic", prev, f"tube{i}",
                  xyz="0 0 -0.02", axis="0 0 -1",
                  lo=None if i == 0 else 0, hi=None if i == 0 else SEC_LEN - 0.15)
    prev = f"tube{i}"
body += link("head_mount", "head_mount", "0.24 0.25 0.27 1")
body += joint("tip", "fixed", prev, "head_mount", xyz=f"0 0 {-SEC_LEN}")
write_urdf("crane_mast", body,
           "Telescopic mast under the crane trolley (Clark-series style, 9 sections, 8 prismatic "
           "stages). The FARO Focus hangs inverted from head_mount.")
print("models written to", OUT)

# ------------------------------------------------------------------ AgileX Scout Mini underside rover
# Datasheet: 612 x 580 x 245 mm, 115 mm ground clearance, four in-hub wheels (skid steer).
# A low plate on the front carries the FARO with its base 0.03 m off the floor.
# Frame: origin on the floor directly under the scanner (the scan position), x forward.
OFF = 0.30                                   # scanner ahead of the footprint centre (system.yaml)
cx = -0.75 + 0.306
chassis = [colored(rounded_box((0.612, 0.40, 0.13), 0.03).apply_transform(T((cx, 0, 0.18))), [235, 235, 238]),
           colored(box((0.50, 0.30, 0.012), transform=T((cx, 0, 0.251))), [40, 44, 52])]
wheels = []
for sx in (-1, 1):
    for sy in (-1, 1):
        wheels.append(colored(cylinder(radius=0.0875, height=0.09, sections=32,
                                       transform=T((cx + sx * 0.21, sy * 0.245, 0.0875), (np.pi / 2, 0, 0))), [30, 30, 32]))
plate = [colored(box((0.30, 0.26, 0.012), transform=T((0.0, 0, 0.024))), [70, 74, 80]),
         colored(box((0.04, 0.24, 0.16), transform=T((-0.15, 0, 0.10))), [70, 74, 80])]
save("scout_mini", {"chassis": chassis, "wheels": wheels, "plate": plate})
write_urdf("scout_mini",
           link("base", None) + link("chassis", "chassis", "0.92 0.92 0.93 1") +
           link("wheels", "wheels", "0.12 0.12 0.13 1") + link("plate", "plate", "0.27 0.29 0.31 1") +
           joint("chassis_fixed", "fixed", "base", "chassis") + joint("wheels_fixed", "fixed", "base", "wheels") +
           joint("plate_fixed", "fixed", "base", "plate"),
           "AgileX Scout Mini (612 x 580 x 245 mm, 115 mm ground clearance) with a low front plate for a "
           "FARO Focus; the scan origin is 0.16 m above the floor at this model's origin.")
