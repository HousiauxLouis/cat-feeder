"""
Adapter that carries the DIY PCB (pcb/make_pcb.py) in the feeder base, on the two M3 inserts that held the
ESP32 cradle. No change to the base. Feeder coordinates as in full_feeder_v2.
  - two caps sit over the floor bosses; the PCB's two top screws go through them into the inserts (M3 x 12)
  - two posts carry the PCB's two bottom screws (M3 x 10 into the plastic)
The module ends up exactly where it was in the cradle, so its USB-C port still faces the hole in the back wall.
"""
import sys, math
import numpy as np, trimesh
import os; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "pcb"))
import make_pcb as P
import full_feeder_v2 as F
from full_feeder_v2 import cyl, box
from manifold3d import Manifold

HDR_PLASTIC = 2.54                           # plastic spacer of the module's pin headers (0 if soldered flush)
Z_MOD = F.ESP_LEDGE_Z                        # underside of the module PCB (same as in the cradle): 17.4
Z_MALE_OUT = Z_MOD - HDR_PLASTIC             # outer face of the male plate (module side, faces up)
Z_PCB_BOT = Z_MALE_OUT - P.BASE_T - P.FEMALE_T   # outer face of the cover (faces down)
X_TOP = F.x_pcb0 - P.MOD_TOP_MARGIN          # feeder x of the board's top (USB) edge


def b2f(xb, yb):                             # board (cover-side view) -> feeder floor plan
    return (X_TOP + (P.H - yb), F.ESP_Y + P.cx - xb)


mounts = [b2f(x, y) for x, y in P.MOUNT]     # 2 over the bosses, 2 on posts
bosses = [(F.ESP_BOLT_X, F.ESP_Y + s * F.ESP_BOLT_DY) for s in (1, -1)]
for m, bpos in zip(mounts[:2], bosses):
    assert math.dist(m, bpos) < 0.05, (m, bpos)          # the top holes of the PCB sit over the inserts

FL = F.FLOOR_T
BOSS_TOP = FL + 5.0
adapter = None
for (x, y) in mounts[:2]:                    # caps over the bosses
    c = cyl(Z_PCB_BOT - FL, 7.0, z=FL, x=x, y=y) - cyl(BOSS_TOP + 0.1 - FL + 1, 4.8, z=FL - 1, x=x, y=y) - cyl(30, 1.75, z=0, x=x, y=y)
    adapter = c if adapter is None else adapter + c
for (x, y) in mounts[2:]:                    # posts for the two bottom screws
    adapter += cyl(Z_PCB_BOT - FL, 4.5, z=FL, x=x, y=y) - cyl(9.0, 1.3, z=Z_PCB_BOT - 8.5, x=x, y=y)
(xa, ya), (xb_, yb_), (xc, yc), (xd, yd) = mounts          # a,b = caps (+y, -y); c,d = posts (+y, -y)
adapter += box(xa + 4.9, xc - 2.0, ya - 3.0, ya + 3.0, FL, FL + 2.4)                     # +y side rail, on the floor
adapter += box(xb_ + 4.9, xd - 2.0, yb_ + 0.0, yb_ + 4.0, 6.6, 9.4)                      # -y side rail: a bridge over the plinth bolt
adapter += box(xc - 3.0, xc + 3.0, yd + 2.0, yc - 2.0, FL, FL + 2.4)                     # cross rail between the posts
for (x, y) in mounts[2:]:
    adapter -= cyl(9.0, 1.3, z=Z_PCB_BOT - 8.5, x=x, y=y)

# stand-ins for checks
board = box(X_TOP, X_TOP + P.H, F.ESP_Y - P.W / 2, F.ESP_Y + P.W / 2, Z_PCB_BOT, Z_MALE_OUT)
module = box(F.x_pcb0, F.x_pcb0 + P.MOD_L, F.ESP_Y - 9, F.ESP_Y + 9, Z_MOD, Z_MOD + 1.2)
cap_xy = b2f(*P.parts[0][3].centroid.coords[0])
capacitor = cyl(20.0, P.CAP_D / 2, z=Z_MALE_OUT, x=cap_xy[0], y=cap_xy[1])
legbolt = cyl(3.0, 7.0, z=FL, x=-F.LEG_POS, y=-F.LEG_POS) + cyl(4.2, 3.6, z=FL + 3.0, x=-F.LEG_POS, y=-F.LEG_POS)   # floor boss + M4 head of the plinth bolt
pins = None                                                               # everything that sticks out under the cover
for pos in list(P.pin.values()) + [l[0] for pt in P.parts for l in pt[2]] + [c[1] for c in P.connections]:
    x, y = b2f(*pos)
    p = cyl(3.0, 1.2, z=Z_PCB_BOT - 3.0, x=x, y=y)
    pins = p if pins is None else pins + p

if __name__ == "__main__":
    print("heights: module underside %.2f | male outer face %.2f | cover bottom %.2f | boss top %.2f | cap spacer %.2f" % (Z_MOD, Z_MALE_OUT, Z_PCB_BOT, BOSS_TOP, Z_PCB_BOT - BOSS_TOP))
    print("board in the feeder: x %.1f..%.1f  y %.1f..%.1f" % (X_TOP, X_TOP + P.H, F.ESP_Y - P.W / 2, F.ESP_Y + P.W / 2))
    print("adapter bodies", len(adapter.decompose()))
    for k, (a, b) in {"adapter x base": (adapter, F.base), "adapter x plinth bolt": (adapter, legbolt), "adapter x solder pins": (adapter, pins),
                      "adapter x board": (adapter, board), "board x base": (board, F.base), "board x plinth bolt": (board, legbolt),
                      "pins x plinth bolt": (pins, legbolt), "pins x base": (pins, F.base),
                      "board x shelf housing": (board, F.SM.housing), "capacitor x shelf housing": (capacitor, F.SM.housing),
                      "capacitor x hopper": (capacitor, F.hopper_asm), "capacitor x bracket": (capacitor, F.SM.bracket), "module x base": (module, F.base)}.items():
        print(f"  {k:26s} overlap {(a ^ b).volume():7.2f}  gap {a.min_gap(b, 30):6.2f}")
    print("  screw lengths: top M3 through %.1f mm of plates+cap -> M3 x 12 leaves %.1f mm in the insert | bottom M3 x 10 -> %.1f mm in the post" %
          (Z_MALE_OUT - BOSS_TOP, 12 - (Z_MALE_OUT - BOSS_TOP), 10 - (Z_MALE_OUT - Z_PCB_BOT)))
    m = adapter
    b = m.bounding_box()
    mm = m.translate((-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2])).to_mesh()
    t = trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
    t.export("pcb/feeder_pcb_adapter.stl")
    n = t.face_normals; c = t.triangles_center; a = t.area_faces
    d = (n[:, 2] < -0.7072) & (c[:, 2] > 0.3); fl = d & (n[:, 2] < -0.999)
    print("adapter STL", t.extents.round(1), "watertight", t.is_watertight, "| bridges", round(a[fl].sum()), np.unique(np.round(c[fl][:, 2], 1)), "steep", round(a[d & ~fl].sum()))
