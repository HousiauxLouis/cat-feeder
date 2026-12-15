"""
Scale plate cover: replaces the bowl ring / clip-on ring.
  - screwed onto the scale plate through its 4 former overload-stop holes (pegs go into the wells, M2 screws
    from the top thread into the plate's holes)
  - covers the gap between plate and pan, with a skirt that goes down to just above the floor
  - straight back edge parallel to the plinth: no corners where the round pan meets the plinth
  - a bowl seat (separate ring, pressed into a groove) for a bowl 130 mm at the bottom, as close to the plinth
    as the bowl's wider top allows
Pan-local coordinates of base_v3: origin = pan centre, z = 0 floor, -x = toward the feeder.
Printed as two parts: the cover upside down (top face on the bed), the ring upside down too.
"""
import math
import numpy as np, trimesh
import base_v3 as B
import full_feeder_v2 as F
from full_feeder_v2 import cyl, box
from manifold3d import Manifold, CrossSection, OpType

# ---------------- parameters ----------------
BOWL_BOT_D, BOWL_TOP_D, BOWL_H = 130.0, 145.0, 37.0   # your bowl: 130 at the bottom, 145 at the top (assumed), 37 tall
DECK_T = 2.5                 # cover thickness on top of the plate
SKIRT_T = 2.0
SKIRT_CLR = 1.5              # skirt to pan wall
FLOOR_GAP = 1.5              # skirt bottom above the floor (the plate moves < 0.5 mm; the skirt also acts as an overload stop)
PLINTH_GAP = 1.0             # to the plinth face and to the bay wall
RIM_CLR = 2.4                # bowl top rim to the plinth bay wall
SEAT_CLR = 1.0               # bowl bottom to the seat ring
EDGE_H = 5.0                 # height of the bowl edge
EDGE_W = 3.0                 # wall of the bowl edge at its top
PEG_R, PEG_L = 2.95, 5.0     # pegs into the plate's wells (wells are 6.2 x 5.4)
M2_CLR_R, M2_HEAD_R, M2_HEAD_H = 1.15, 2.2, 2.0

Z_PLATE_TOP = B.Z_FREE + F.PL_T                 # 25.2
Z_DECK_TOP = Z_PLATE_TOP + DECK_T
X_FACE = F.BODY / 2 - B.CX                      # plinth front face in pan coordinates (-58.5)
X_BACK = X_FACE + PLINTH_GAP
R_SKIRT_IN = B.PAN_R + SKIRT_CLR
R_OUT = R_SKIRT_IN + SKIRT_T
R_BAY_LIMIT = B.BAY_R - PLINTH_GAP
# bowl as far toward the plinth as its top rim allows
BOWL_DX = -(B.BAY_R - RIM_CLR - BOWL_TOP_D / 2)  # bowl centre x (negative = toward the feeder)
R_SEAT_IN0 = BOWL_BOT_D / 2 + SEAT_CLR          # seat inner radius at the deck
R_SEAT_IN1 = BOWL_BOT_D / 2 + (BOWL_TOP_D - BOWL_BOT_D) / 2 * EDGE_H / BOWL_H + 1.5   # at the top of the edge (follows the flare)
R_SEAT_OUT = R_SEAT_IN1 + EDGE_W
GROOVE_R0, GROOVE_R1, GROOVE_D = R_SEAT_IN1 + 0.6, R_SEAT_OUT - 0.4, 1.5
TONGUE_CLR = 0.15

big = 400.0
# ---------------- outline (top view) ----------------
# A "D": the round front plus straight sides running back to the plinth; everything the plinth occupies
# (its rounded corners included) is cut away with PLINTH_GAP of clearance, so the back edge follows the plinth's
# own outline: straight across the front face, curved around its rounded corners, round inside the bay.
from full_feeder_v2 import rsq
plinth_cs = rsq(F.BODY, F.BODY_R).translate((-B.CX, 0)) - CrossSection.circle(B.BAY_R, 256)
blank = CrossSection.circle(R_OUT, 256) + CrossSection.square((big, 2 * R_OUT)).translate((-big, -R_OUT))
outline = blank - plinth_cs.offset(PLINTH_GAP, join_type=__import__('manifold3d').JoinType.Round, circular_segments=128)
outline = outline - CrossSection.square((big, 2 * big)).translate((-big - F.BODY + 0.0 - B.CX + F.BODY / 2, -big))   # nothing behind the plinth
_parts = outline.decompose()
outline = max(_parts, key=lambda c: c.area())          # keep the piece around the pan


def prism(cs, z0, z1):
    return cs.extrude(z1 - z0).translate((0, 0, z0))


cover = prism(outline, Z_PLATE_TOP, Z_DECK_TOP)
# skirt: all along the outline (front arc, sides, and the edge that follows the plinth), clear of the pan
ring_out = outline - outline.offset(-SKIRT_T, join_type=__import__('manifold3d').JoinType.Miter)
ring_out = ring_out - CrossSection.circle(R_SKIRT_IN, 256)
cover += prism(ring_out, FLOOR_GAP, Z_PLATE_TOP + 0.01)
# pegs + M2 holes with counterbores (head sunk in the deck)
SCREWS = B.STOPS
for (x, y) in SCREWS:
    cover += cyl(PEG_L + 0.01, PEG_R, z=Z_PLATE_TOP - PEG_L, x=x, y=y)
    cover -= cyl(PEG_L + DECK_T + 2, M2_CLR_R, z=Z_PLATE_TOP - PEG_L - 1, x=x, y=y)
    cover -= cyl(M2_HEAD_H + 1, M2_HEAD_R, z=Z_DECK_TOP - M2_HEAD_H, x=x, y=y)
# groove for the bowl edge ring
cover -= (cyl(GROOVE_D + 1, GROOVE_R1, x=BOWL_DX, z=Z_DECK_TOP - GROOVE_D) - cyl(GROOVE_D + 3, GROOVE_R0, x=BOWL_DX, z=Z_DECK_TOP - GROOVE_D - 1))

# bowl edge ring (separate part): conical inside that follows the bowl's flare, tongue underneath
edge = Manifold.cylinder(EDGE_H, R_SEAT_OUT, R_SEAT_OUT, 256) - Manifold.cylinder(EDGE_H + 0.02, R_SEAT_IN0, R_SEAT_IN1 + 0.01, 256).translate((0, 0, -0.01))
edge += Manifold.cylinder(GROOVE_D - 0.2, GROOVE_R1 - TONGUE_CLR, GROOVE_R1 - TONGUE_CLR, 256).translate((0, 0, -(GROOVE_D - 0.2))) \
    - Manifold.cylinder(GROOVE_D + 1, GROOVE_R0 + TONGUE_CLR, GROOVE_R0 + TONGUE_CLR, 256).translate((0, 0, -GROOVE_D - 0.5))
edge = edge.translate((BOWL_DX, 0, Z_DECK_TOP))
for (x, y) in SCREWS:                         # relief over any screw head the ring sits on
    edge -= cyl(GROOVE_D + 2.2, M2_HEAD_R + 0.4, z=Z_DECK_TOP - GROOVE_D - 0.2, x=x, y=y)

# stand-ins
bowl = Manifold.cylinder(BOWL_H, BOWL_BOT_D / 2, BOWL_TOP_D / 2, 256) - Manifold.cylinder(BOWL_H, BOWL_BOT_D / 2 - 2, BOWL_TOP_D / 2 - 2, 256).translate((0, 0, 2))
bowl = bowl.translate((BOWL_DX, 0, Z_DECK_TOP))
floor = box(-300, 300, -300, 300, -5, 0)
plinth_l = B.plinth.translate((-B.CX, 0, B.PL_H))
base_l = F.base.translate((-B.CX, 0, B.PL_H))
flap_l = F.flap.translate((-B.CX, 0, B.PL_H))


def export(m, name, rot=None):
    if rot is not None:
        m = m.rotate(rot)
    b = m.bounding_box()
    mm = m.translate((-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2])).to_mesh()
    t = trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
    t.export(f"out_v2/{name}.stl")
    n = t.face_normals; c = t.triangles_center; a = t.area_faces
    d = (n[:, 2] < -0.7072) & (c[:, 2] > 0.3); fl = d & (n[:, 2] < -0.999)
    print(f"{name:26s} watertight={t.is_watertight} size={np.round(t.extents, 1)} bridges={a[fl].sum():.0f} mm2 steep={a[d & ~fl].sum():.0f} mm2")


if __name__ == "__main__":
    print(f"bowl centre {BOWL_DX:.1f} mm toward the plinth | seat r {R_SEAT_IN0:.1f}->{R_SEAT_IN1:.1f}, edge outer r {R_SEAT_OUT:.1f}")
    print("bodies cover/edge", len(cover.decompose()), len(edge.decompose()))
    plate = B.plate
    checks = {
        "cover x plate": (cover, plate), "cover x pan": (cover, B.pan), "cover x plinth": (cover, plinth_l), "cover x floor": (cover, floor),
        "cover x bar": (cover, B.cell), "cover x HX711": (cover, B.hx711), "cover x lock screw head": (cover, B.lock_head),
        "edge x cover": (edge, cover), "edge x plinth": (edge, plinth_l), "bowl x edge": (bowl, edge), "bowl x cover": (bowl, cover),
        "bowl x plinth": (bowl, plinth_l), "bowl x feeder base": (bowl, base_l), "bowl x flap": (bowl, flap_l),
    }
    for k, (a, b) in checks.items():
        print(f"  {k:24s} overlap {(a ^ b).volume():8.2f}  gap {a.min_gap(b, 20):6.2f}")
    # the plate (and the cover with it) moves down under load: check 1 mm of travel
    for dz in (0.5, 1.0):
        c2 = cover.translate((0, 0, -dz))
        print(f"  cover {dz} mm lower: x pan {(c2 ^ B.pan).volume():.2f}  x plinth {(c2 ^ plinth_l).volume():.2f}  floor gap {c2.min_gap(floor, 5):.2f}")
    print(f"  M2 screw: head underside z {Z_DECK_TOP - M2_HEAD_H:.1f}, well bottom {Z_PLATE_TOP - B.STOP_WELL:.1f}, plate hole down to {B.Z_FREE - B.STOP_BOSS:.1f}"
          f" -> M2 x 10 bites {10 - (Z_DECK_TOP - M2_HEAD_H - (Z_PLATE_TOP - B.STOP_WELL)):.1f} mm, M2 x 12 bites {12 - (Z_DECK_TOP - M2_HEAD_H - (Z_PLATE_TOP - B.STOP_WELL)):.1f} mm")
    export(cover, "18_scale_plate_cover", rot=(180, 0, 0))     # top face on the bed
    export(edge, "18b_bowl_edge_ring", rot=(180, 0, 0))        # top face on the bed, tongue up
