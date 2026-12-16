"""Add a wood-grain modifier to a Bambu Studio project (.3mf) made by the assembly viewer.

The modifier is a set of tilted, tapering, slightly wobbly "growth rings" (thin tubes) standing outside each of the
4 sides of the part, so that every side wall is cut by a few rings. Inside the rings the outer wall gets fuzzy skin
(contour only), outside it stays smooth -> light/dark wood fibres along the sides. Works with any filament
(wood PLA or matte brown PLA look best). The project counts as customised afterwards (its Print button turns green).

usage: .venv/bin/python tools/wood_grain.py print/08_sleeve.3mf [--seed 3]
"""
import argparse, math, random, re, shutil, zipfile
import numpy as np
from manifold3d import CrossSection, Manifold

ap = argparse.ArgumentParser()
ap.add_argument("project"); ap.add_argument("--seed", type=int, default=3)
ap.add_argument("--fuzzy-thickness", default="0.3"); ap.add_argument("--fuzzy-point-distance", default="0.8")
a = ap.parse_args()
rnd = random.Random(a.seed)

zin = zipfile.ZipFile(a.project)
files = {n: zin.read(n) for n in zin.namelist()}
zin.close()
obj = files["3D/Objects/object_1.model"].decode()
if "Wood grain" in files["Metadata/model_settings.config"].decode():
    raise SystemExit("this project already has a wood-grain modifier")
v = np.array([[float(x), float(y), float(z)] for x, y, z in re.findall(r'<vertex x="([-\d.]+)" y="([-\d.]+)" z="([-\d.]+)"/>', obj)])
lo, hi = v.min(0), v.max(0); cx, cy = (lo[:2] + hi[:2]) / 2; half = (hi[:2] - lo[:2]).max() / 2; H = hi[2] - lo[2]


def ring(r0, w, phase):
    """one growth ring: wobbly annulus outline, extruded with a taper (the log narrows going up)"""
    n = 256
    pts = lambda r: [((r * (1 + 0.018 * math.sin(3 * t + phase) + 0.01 * math.sin(7 * t + 2 * phase))) * math.cos(t),
                      (r * (1 + 0.018 * math.sin(3 * t + phase) + 0.01 * math.sin(7 * t + 2 * phase))) * math.sin(t))
                     for t in (2 * math.pi * k / n for k in range(n))]
    cs = CrossSection([pts(r0 + w)]) - CrossSection([pts(r0)])
    return cs.extrude(H + 20, scale_top=(0.93, 0.93)).translate((0, 0, -10))


mods = []
D = 150.0                                         # log axis this far outside each side
for side in range(4):
    r_min, r_max = D - 2, math.hypot(D, half) + 2
    r = r_min + rnd.uniform(0, 4)
    phase = rnd.uniform(0, 6.28)
    log = None
    while r < r_max:
        w = rnd.uniform(1.6, 3.2)                 # ring (fuzzy band) thickness
        m = ring(r, w, phase)
        log = m if log is None else log + m
        r += w + rnd.uniform(3.5, 7.5)            # gap to the next ring (smooth band)
    tilt = rnd.uniform(-4, 4)
    log = log.rotate((tilt, 0, 0)).translate((half + D, 0, lo[2])).rotate((0, 0, 90 * side + rnd.uniform(-3, 3)))
    mods.append(log.translate((cx, cy, 0)))
mod = Manifold.batch_boolean(mods, __import__("manifold3d").OpType.Add)
part_box = Manifold.cube((hi[0] - lo[0] + 4, hi[1] - lo[1] + 4, H + 2)).translate((lo[0] - 2, lo[1] - 2, lo[2] - 1))
mod = mod ^ part_box                              # keep only what overlaps the part (+2 mm)
mm = mod.to_mesh(); mv = np.asarray(mm.vert_properties)[:, :3]; mt = np.asarray(mm.tri_verts)
print(f"modifier: {len(mt)} triangles, rings cut all 4 sides; part {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {H:.0f} mm")

vs = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in mv)
ts = "".join(f'<triangle v1="{p}" v2="{q}" v3="{s}"/>' for p, q, s in mt)
new_obj = (f'  <object id="3" p:UUID="00000003-0001-4c03-9d28-80fed5dfa1dc" type="model">\n   <mesh>\n    <vertices>{vs}</vertices>\n'
           f'    <triangles>{ts}</triangles>\n   </mesh>\n  </object>\n')
files["3D/Objects/object_1.model"] = obj.replace(" </resources>", new_obj + " </resources>", 1).encode()
root = files["3D/3dmodel.model"].decode()
comp = '    <component p:path="/3D/Objects/object_1.model" objectid="3" p:UUID="00000003-0010-4c03-9d28-80fed5dfa1dc" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
files["3D/3dmodel.model"] = root.replace("   </components>", comp + "   </components>", 1).encode()
cfg = files["Metadata/model_settings.config"].decode()
part = ('    <part id="3" subtype="modifier_part">\n      <metadata key="name" value="Wood grain"/>\n'
        '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
        '      <metadata key="fuzzy_skin" value="external"/>\n'
        f'      <metadata key="fuzzy_skin_thickness" value="{a.fuzzy_thickness}"/>\n'
        f'      <metadata key="fuzzy_skin_point_distance" value="{a.fuzzy_point_distance}"/>\n    </part>\n')
files["Metadata/model_settings.config"] = cfg.replace("    </part>\n  </object>", "    </part>\n" + part + "  </object>", 1).encode()
tmp = a.project + ".tmp"
with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
    for n, b in files.items():
        z.writestr(n, b)
shutil.move(tmp, a.project)
print("wrote", a.project)
