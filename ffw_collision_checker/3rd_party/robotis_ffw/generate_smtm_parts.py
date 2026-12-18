#!/usr/bin/env python3
"""Live SMTM parts for the teleop viewer: parts/smtm_base_connector.xml -> smtm_parts_live.xml (included by
scene_inverse_kinematic_smtm.xml, see generate_smtm_ik.py).

The detection system (smmt_live_bundle: live_ekf.py) publishes part poses in the wrist D405 colour-camera frame;
ffw_ik_solver_teleop places these bodies from them (camera FK x detection pose x the fixed offset below) so the parts
show up in the viewer. Every body here is a MOCAP body with VISUAL-ONLY geoms (contype = conaffinity = 0, no joints):
the IK solver's nv, its collision pairs and the planner are unchanged. Unused slots are parked at z = -10 m.

  live_male                       the male connector   (source body "connector")
  live_F<i>_base, live_F<i>_latch female base + latch  (source bodies "base", "latch"), i = 1..N_FEMALE

Detection frame -> MuJoCo body frame (constant, from the live system's own output in the 2026-12-05 example snapshot,
identical for every female to 1e-7 m, rotation 0): body origin in the detection frame =
  female base (0, -9.0075, +0.0888) mm,  male (0, -14.15, -4.45) mm,  latch (0, 0, 0).
These numbers are written into the model as <numeric> so the C++ side reads them from the model.

Part frame. The CAD (FreeCAD export, also the detector's frame) has x across the width, y up, z back toward the
male's pins. The bodies here use the operator's convention instead, the same for male and female (they mate in one
frame):  x = forward = insertion direction (CAD -z),  y = left (CAD -x),  z = up (CAD +y).  With the rail as set
up on 2026-12-05 that is about the world axes. Meshes keep CAD vertices: each geom carries quat R_part_cad.
  world_body = world_detection * offset * R_cad_part   (<numeric smtm_live_cad_to_part_quat>, wxyz)

In that frame (ffw_smtm_controller):
  - male: two orange aiming rods along +x at y = +-SLOT_HALF (the female opening's edges), housing mid height, from
    the back face to GUIDE_EXT past the front face, 50 % opaque; the viewer casts the same two lines from the front
    face (<numeric smtm_live_guide_rays>) onto the female / latch geoms and puts a red ball where each hits, and a
    fan of rays in the plane of the two draws a green line where that plane cuts the female.
  - each female: three view cameras looking at its origin, image up = +z: live_F<i>_view_a at VIEW_A, _view_b at
    VIEW_B and _view_c at VIEW_C (= A mirrored across y = 0). The viewer drives a (left), b (middle) and c
    (right, mirror of the left) as a 3-way split bottom view; keys 1..6 pick the female in ffw_smtm_controller.
Re-run after the part model changes:  python3 generate_smtm_parts.py   (then generate_smtm_ik.py)"""
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE / "parts/smtm_base_connector.xml"
OUT = HERE / "smtm_parts_live.xml"
N_FEMALE = 6
# aiming guides on the male (ffw_smtm_controller): two thin orange bars along the male x axis on its two edges
# (z min / z max of the housing meshes horn + brace = the detection CAD's 28 mm, at the mid thickness y), reaching GUIDE_EXT beyond each end, 50 % opaque.
GUIDE_EXT = 0.10
GUIDE_R = 0.0006
GUIDE_RGBA = "1 0.5 0 0.5"
VIEW_A = (-0.2, 0.2, 0.2)
VIEW_B = (-0.025, -0.05, 0.1)
VIEW_C = (-VIEW_A[0], -VIEW_A[1], VIEW_A[2])   # mirror of view A across the female's y = 0 plane (other side)
VIEW_FOVY = 45
HIT_R = 0.0012
# rod spacing = the female's front opening: ray scan of the female mesh from -x (2026-12-05) gives a 35.0 mm wide
# opening, y -17.5 .. +17.5 mm, at heights z 13 .. 16 mm (part frame); the rods sit at mid height of the male housing
# (14.5 mm), inside that band.
SLOT_HALF = 0.0175
# part (x fwd, y left, z up) in CAD axes: columns = (-z, -x, +y)
Q_CAD_PART = (0.5, -0.5, 0.5, 0.5)     # wxyz, R_cad_part
Q_PART_CAD = "0.5 0.5 -0.5 -0.5"       # wxyz, R_part_cad (geom quat)
P_OF_CAD = lambda v: (-v[2], -v[0], v[1])
OFFSET = {"female": (0.0, -0.0090075, 0.0000888), "male": (0.0, -0.01415, -0.00445), "latch": (0.0, 0.0, 0.0)}

src = ET.parse(SRC).getroot()
meshes = {m.get("name"): m for m in src.iter("mesh")}
mats = {m.get("name"): m for m in src.iter("material")}
bodies = {b.get("name"): b for b in src.iter("body")}
# The latch is a hinged child of the base (parts/smtm_base_connector.xml: body latch, hinge on the base pivot
# holes). At the assembled pose (hinge at its ref, fully open) its frame is the base frame translated by the body's
# pos and NOT rotated relative to the base (pos quat 31.29 deg = -ref). The generated latch body below carries only
# the latch mesh, so the viewer's simulated rack (smtm_sim) needs this offset to put the latch on its pivot:
#   latch_body = female_body * translation(LATCH_IN_FEMALE).  Live detections report it directly (the bundle's
#   latch/F1 sits here to 1.6 mm).
LATCH_IN_FEMALE = P_OF_CAD([float(v) for v in bodies["latch"].get("pos", "0 0 0").split()])

# Viewer colours. The CAD materials are near-white (mat_horn 0.88, mat_brace 0.70) and glossy, so the male next to
# the white gripper read as a ghostly white blob; the latch (0.30) was too light next to the black base (0.05).
# Display only: the geometry is unchanged. Base stays black, latch just above it so it is still visible on the base,
# male housing a neutral grey.
MAT_RGBA = {
    "mat_latch": "0.15 0.15 0.16 1",   # a little lighter than the base (0.05 0.05 0.05) to tell it apart
    "mat_horn": "0.42 0.43 0.45 1",    # male housing, upper half
    "mat_brace": "0.34 0.35 0.37 1",   # male housing, lower half (slightly darker)
    # the male's parallel pin/wire array: the real harness is green; translucent so it does not hide the parts
    "mat_pins_silver": "0.15 0.70 0.30 0.5",   # the pins themselves
    "mat_pins_coord": "0.15 0.70 0.30 0.5",    # their guide/solder row (reads as the same wire bundle)
}
MAT_SPECULAR = {"mat_horn": "0.10", "mat_brace": "0.10"}  # no glossy white hot spots
MAT_EMISSION = {"mat_pins_silver": "0", "mat_pins_coord": "0"}  # no glow on the green wires


def visual_geoms(body):   # the body's own class="visual" mesh geoms (not its children's)
    return [g for g in body.findall("geom") if g.get("class") == "visual"]


used_meshes, used_mats = [], []
for bn in ("base", "latch", "connector"):
    for g in visual_geoms(bodies[bn]):
        if g.get("mesh") not in used_meshes: used_meshes.append(g.get("mesh"))
        if g.get("material") not in used_mats: used_mats.append(g.get("material"))

L = ['<!-- AUTO-GENERATED by generate_smtm_parts.py from parts/smtm_base_connector.xml: live detected SMTM parts',
     '     (mocap, visual only; placed by ffw_ik_solver_teleop from the detection system). Do not edit. -->',
     '<mujoco model="smtm parts live">', '  <asset>']
for n in used_meshes:
    m = meshes[n]; L.append(f'    <mesh name="smtmp_{n}" file="smtm/{Path(m.get("file")).name}" scale="{m.get("scale")}"/>')
for n in used_mats:
    at = dict(mats[n].attrib); at.pop("name", None)
    if n in MAT_RGBA: at["rgba"] = MAT_RGBA[n]
    if n in MAT_SPECULAR: at["specular"] = MAT_SPECULAR[n]
    if n in MAT_EMISSION: at["emission"] = MAT_EMISSION[n]
    a = " ".join(f'{k}="{v}"' for k, v in at.items()); L.append(f'    <material name="smtmp_{n}" {a}/>')
L.append('  </asset>')
L.append('  <custom>')
for k, v in OFFSET.items(): L.append(f'    <numeric name="smtm_live_offset_{k}" data="{v[0]:.7f} {v[1]:.7f} {v[2]:.7f}"/>')
L.append(f'    <numeric name="smtm_live_n_female" data="{N_FEMALE}"/>')
L.append(f'    <numeric name="smtm_live_cad_to_part_quat" data="{" ".join(f"{v:g}" for v in Q_CAD_PART)}"/>')
L.append(f'    <numeric name="smtm_live_latch_in_female" data="{" ".join(f"{v:.6f}" for v in LATCH_IN_FEMALE)}"/>'
         '  <!-- latch hinge in the female frame (x fwd, y left, z up), assembled/fully-open pose; smtm_sim -->')
CUSTOM_AT = len(L)   # guide rays numeric goes here (needs the mesh bbox, below)
L += ['  </custom>', '  <worldbody>']


def _stl_bbox(paths, scale):   # binary or ascii STL -> (lo, hi) in metres
    import struct
    lo, hi = [1e9] * 3, [-1e9] * 3
    for p in paths:
        b = Path(p).read_bytes()
        if b[:5] == b"solid" and b"facet" in b[:300]:
            vs = [tuple(map(float, l.split()[1:4])) for l in b.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
        else:
            n = struct.unpack("<I", b[80:84])[0]
            vs = [struct.unpack("<3f", b[84 + 50 * k + 12 * (1 + v):84 + 50 * k + 12 * (2 + v)]) for k in range(n) for v in range(3)]
        for v in vs:
            for a in range(3):
                lo[a] = min(lo[a], v[a] * scale); hi[a] = max(hi[a], v[a] * scale)
    return lo, hi


def _xyaxes(eye, up=(0.0, 0.0, 1.0)):   # camera at eye looking at the origin, image up ~ up
    import math
    z = [c / math.sqrt(sum(v * v for v in eye)) for c in eye]
    x = [up[1] * z[2] - up[2] * z[1], up[2] * z[0] - up[0] * z[2], up[0] * z[1] - up[1] * z[0]]
    n = math.sqrt(sum(v * v for v in x)); x = [v / n for v in x]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return " ".join(f"{v:.6f}" for v in x + y)


def body(name, src_body, hint, extra=()):
    out = [f'    <!-- {hint} -->', f'    <body name="{name}" mocap="true" pos="0 0 -10">'] + list(extra)
    for g in visual_geoms(src_body):
        out.append(f'      <geom name="{name}_{g.get("name")}" type="mesh" mesh="smtmp_{g.get("mesh")}" material="smtmp_{g.get("material")}"'
                   f' quat="{Q_PART_CAD}" contype="0" conaffinity="0" group="2" mass="0"/>')
    return out + ['    </body>']


_mm = [meshes[g.get("mesh")] for g in visual_geoms(bodies["connector"]) if g.get("mesh") in ("horn", "brace")]   # housing, not the pins
_lo, _hi = _stl_bbox([HERE / "assets/smtm" / Path(m.get("file")).name for m in _mm], float(_mm[0].get("scale").split()[0]))
# housing in the part frame
_plo = [min(a, b) for a, b in zip(P_OF_CAD(_lo), P_OF_CAD(_hi))]; _phi = [max(a, b) for a, b in zip(P_OF_CAD(_lo), P_OF_CAD(_hi))]
_z = 0.5 * (_plo[2] + _phi[2])
_guides = [f'      <!-- aiming rods: along +x (forward) at y = +-{SLOT_HALF * 1e3:g} mm (female opening edges), mid height, back face to {GUIDE_EXT * 100:g} cm past the front face -->']
for _k, _yy in (("left", SLOT_HALF), ("right", -SLOT_HALF)):
    _guides.append(f'      <geom name="live_male_guide_{_k}" type="capsule" size="{GUIDE_R}" fromto="{_plo[0]:.5f} {_yy:.5f} {_z:.5f} '
                   f'{_phi[0] + GUIDE_EXT:.5f} {_yy:.5f} {_z:.5f}" rgba="{GUIDE_RGBA}" contype="0" conaffinity="0" group="2" mass="0"/>')
L.insert(CUSTOM_AT, f'    <numeric name="smtm_live_guide_rays" data="{_phi[0]:.5f} {SLOT_HALF:.5f} {_z:.5f} {_phi[0]:.5f} {-SLOT_HALF:.5f} {_z:.5f} {GUIDE_EXT:g}"/>'
                    '  <!-- front-face origins (left, right) in the male frame, then the max length; direction +x -->')
L += body("live_male", bodies["connector"], "male connector (detection key: male)", _guides)
for i in range(1, N_FEMALE + 1):
    _cams = [f'      <camera name="live_F{i}_view_{t}" pos="{" ".join(f"{v:g}" for v in e)}" xyaxes="{_xyaxes(e)}" fovy="{VIEW_FOVY}"/>'
             for t, e in (("a", VIEW_A), ("b", VIEW_B), ("c", VIEW_C))]
    L += body(f"live_F{i}_base", bodies["base"], f"female base F{i} (detection key: female/F{i})", _cams)
    L += body(f"live_F{i}_latch", bodies["latch"], f"its latch (detection key: latch/F{i})")
for k in (1, 2):
    L += [f'    <!-- where aiming rod {("left", "right")[k - 1]} hits a female (placed by the viewer) -->',
          f'    <body name="live_hit_{k}" mocap="true" pos="0 0 -10">',
          f'      <geom name="live_hit_{k}" type="sphere" size="{HIT_R}" rgba="1 0 0 1" contype="0" conaffinity="0" group="1" mass="0"/>',
          '    </body>']
# keep-out zones (include/smtm_zones.hpp): world boxes the IK node moves + resizes from the live female row; parked.
# conaffinity 126 = the arm / gripper collision groups (never torso / head / floor), like right_wall.
N_ZONE = 4
for k in range(1, N_ZONE + 1):
    L.append(f'    <geom name="zone_{k}" type="box" pos="0 0 -10" size="0.001 0.001 0.001" rgba="1 0.35 0 0.18"'
             f' contype="0" conaffinity="126" group="1" mass="0"/>')
L += ['  </worldbody>', '</mujoco>', '']
OUT.write_text("\n".join(L))
print(f"wrote {OUT.name}: male + {N_FEMALE} female (base + latch), meshes {used_meshes}")
