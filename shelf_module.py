"""
Tilting-shelf dispenser module ("angle of repose" feeder).

Kibble comes down a wide duct and runs out onto a shelf through a 20 mm gap under the duct's front
lip. At rest it forms a small heap at its natural slope (~30 deg) that stops well before the shelf's
front edge: the flow stops by geometry. The SG90 (on the hinge axis at the back of the shelf) tilts
the shelf forward 10-18 deg and shakes it: kibble walks off the front edge onto a 40 deg chute to
the outlet. Back to level -> the heap re-forms and the flow stops again.

Moving parts only ever move AWAY from fixed kibble surfaces when dispensing; the smallest gap to
kibble is the 20 mm lip gap at rest (3-4 x kibble size). Sides: 0.8 mm (too thin for kibble).

Coordinates = feeder base coordinates (mm): x forward, y to the right, z up from the base bottom.
"""
import math, os
import numpy as np, trimesh
from manifold3d import Manifold, CrossSection, OpType, FillRule, set_circular_segments

set_circular_segments(128)

W, T = 56.0, 2.4                 # inner width, wall thickness
Y0, Y1 = -W / 2, W / 2
SIDE_GAP = 0.8

# duct (kibble column)
DUCT_BACK_IN = -14.0             # inner face of the back wall
DUCT_FRONT_IN = 24.0             # inner face of the front lip wall  (duct 38 x 56 inside)
LIP_Z = 90.0                     # bottom edge of the front lip
MOD_TOP = 96.0                   # top of the module duct (test hopper / final hopper sits here)

# shelf
SHELF_TOP = 70.0                 # shelf surface at rest (lip gap 20 mm)
SHELF_T = 3.0
SHELF_FRONT = 70.0               # front edge x
HX, HZ = -15.0, 62.0             # hinge axis (8 mm below the shelf surface)
TILT_MAX = 18.0                  # dispensing tilt (deg), checked with +4 deg margin

# chute
OUT = (87.0, 8.0)                # chute exit at the inside face of the base front wall
CHUTE_DEG = 45.0                 # 45 deg: kibble slides well and it prints without supports
CHUTE_X0 = 66.0                  # chute starts here
FLOOR_Z = 3.0


def prism_xz(pts, y0, y1):
    cs = CrossSection([[(x, z) for x, z in pts]], FillRule.EvenOdd)
    return cs.extrude(y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cylY(r, y0, y1, x=HX, z=HZ):
    return Manifold.cylinder(y1 - y0, r, r).rotate((-90, 0, 0)).translate((x, y0, z))


def tearY(r, y0, y1, x, z):
    """Cylinder along y with a 45 deg point underneath: prints without overhang when the housing stands upright."""
    k = 0.7071
    cs = CrossSection.circle(r, 48) + CrossSection([[(-r * k, -r * k), (0.0, -r * 1.4142), (r * k, -r * k)]])
    return cs.translate((x, z)).extrude(y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))


def rotY(m, deg, cx=HX, cz=HZ):
    """Tilt forward by deg (front goes down) about the hinge axis."""
    return m.translate((-cx, 0, -cz)).rotate((0, deg, 0)).translate((cx, 0, cz))


def chute_z(x):
    return OUT[1] + (OUT[0] - x) * math.tan(math.radians(CHUTE_DEG))


# =====================================================================
# Fixed housing
# =====================================================================
parts = []
parts.append(box(DUCT_BACK_IN - T, DUCT_BACK_IN, Y0, Y1, SHELF_TOP + 1.0, MOD_TOP))       # back wall, 1 mm over the shelf
# The front lip is NOT in the housing: it is the front wall of the hopper's plug (test hopper now,
# real hopper later). Printed upside down with the hopper it has no overhang at all.
parts.append(box(DUCT_FRONT_IN - 2.4, DUCT_FRONT_IN - 0.4, Y0 + 0.4, Y1 - 0.4, LIP_Z, LIP_Z + 0.01).translate((0, 0, -1000)))  # placeholder (keeps indices)
cz0 = chute_z(CHUTE_X0)
chute = prism_xz([(CHUTE_X0, cz0), (OUT[0], OUT[1]), (OUT[0], OUT[1] - T / math.cos(math.radians(CHUTE_DEG))),
                  (CHUTE_X0, cz0 - T / math.cos(math.radians(CHUTE_DEG)))], Y0, Y1)
parts.append(chute)
# back stop under the chute top so nothing falls behind it
parts.append(box(CHUTE_X0 - T, CHUTE_X0, Y0, Y1, FLOOR_Z, cz0))
housing = Manifold.batch_boolean([parts[0], parts[2], parts[3]], OpType.Add)   # parts[1] = placeholder for the lip

side_pts = [(DUCT_BACK_IN - T, FLOOR_Z), (DUCT_BACK_IN - T, MOD_TOP), (DUCT_FRONT_IN + T, MOD_TOP),
            (DUCT_FRONT_IN + T, LIP_Z + 2), (SHELF_FRONT + 2, 86.0), (OUT[0], 62.0), (OUT[0], FLOOR_Z)]
side_cs = CrossSection([side_pts], FillRule.EvenOdd)
# back extension behind the hinge so the servo bracket sits fully over the housing
BACK_X = -26.0
side_cs = side_cs + CrossSection.square((DUCT_BACK_IN - T - BACK_X + 0.01, 92.0 - FLOOR_Z)).translate((BACK_X, FLOOR_Z))


def side_wall(y0, y1):
    return side_cs.extrude(y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))


housing += side_wall(Y1, Y1 + T) + side_wall(Y0 - T, Y0)
housing += box(BACK_X, BACK_X + T, Y0 - T + 0.01, Y1 + T - 0.01, FLOOR_Z, 92.0)  # back wall joining both side walls
# Fill between the back wall and the duct wall, with an underside that prints without support:
# a 45 deg slope from the back wall up to the hinge area, then an arc 1 mm outside the shelf's hinge tube.
_R = 8.5                                          # arc radius (shelf parts behind the duct stay within 8.0)
_tan = (HX - _R * 0.7071, HZ + _R * 0.7071)       # 45 deg tangent point on the arc
_xw = BACK_X + T                                  # inner face of the back wall
_under = [(_xw, _tan[1] - (_tan[0] - _xw))] + [(HX + _R * math.cos(math.radians(a)), HZ + _R * math.sin(math.radians(a)))
                                                  for a in [135 - i * (135 - 99.5) / 12 for i in range(13)]]
_fill = _under + [(DUCT_BACK_IN - T, SHELF_TOP + 1.0), (DUCT_BACK_IN - T, 92.0), (_xw, 92.0)]
housing += prism_xz(_fill, Y0 - 0.01, Y1 + 0.01)

# hinge holes: +y hub bushing, -y M4 pivot bolt
HUB_R = 7.5                      # hinge tube radius on the shelf
SHAFT_R, KEY = 6.0, 8.0          # key shaft: round 12 mm in the wall, square 8 mm in shelf and coupler
# bearing hole with a 45 deg roof (teardrop) so it prints cleanly with the housing upright
_tear = CrossSection.circle(SHAFT_R + 0.6, 64) + CrossSection([[(-(SHAFT_R + 0.6) * 0.7071, (SHAFT_R + 0.6) * 0.7071),
                                                              ((SHAFT_R + 0.6) * 0.7071, (SHAFT_R + 0.6) * 0.7071),
                                                              (0.0, (SHAFT_R + 0.6) * 1.4142)]])
housing -= cylY(SHAFT_R + 0.6, Y1 - 1, Y1 + T + 1)          # round bearing hole (use support if needed)
housing -= cylY(2.25, Y0 - T - 1, Y0 + 1)

# servo bracket on 4 standoffs (same SG90 layout as the scoop module)
SERVO_L, SERVO_W, SERVO_OFF, SERVO_SPACING = 23.2, 12.8, 5.4, 27.5
Y_SPLINE = 35.0
# SG90: bracket face (under the tabs) to the top of the horn arm is about 12.5-13.5 mm.
# The bracket sits 13.8 mm out, and the horn slot is 6 mm deep, so any horn between 9.3 and 13.8 mm engages.
HORN_SLOT = 6.0
BR_OUT = Y_SPLINE + 13.8
BR_IN = BR_OUT - 4.0
# Servo mounted upright (long side vertical, body below the shaft) so the bracket sits over the side
# wall; 3 standoffs, all on the wall and clear of the coupler, the lever, the stop and the band.
STANDOFFS = [(24.0, 14.0), (24.0, -14.0), (3.0, 27.0)]          # (dx, dz) from the hinge axis
# Housing: only short 3 mm pads (teardrop underneath) with an M3 pilot hole through pad + wall.
PAD_R, PAD_T = 5.0, 3.0
for (sx, sz) in STANDOFFS:
    housing += cylY(PAD_R, Y1 + T - 0.01, Y1 + T + PAD_T, x=HX + sx, z=HZ + sz)
    housing -= cylY(1.25, Y1 - 1, Y1 + T + PAD_T + 1, x=HX + sx, z=HZ + sz)
# Bracket: plate + 3 pillars reaching back to the pads. Printed flat, pillars pointing up.
bracket = box(HX - 8.5, HX + 28.0, BR_IN, BR_OUT, HZ - 24.0, HZ + 33.0)
for (sx, sz) in STANDOFFS:
    bracket += cylY(3.5, Y1 + T + PAD_T + 0.2, BR_IN + 0.01, x=HX + sx, z=HZ + sz)
bracket -= box(HX - SERVO_W / 2, HX + SERVO_W / 2, BR_IN - 1, BR_OUT + 1,
               HZ - SERVO_OFF - SERVO_L / 2, HZ - SERVO_OFF + SERVO_L / 2)
for sz in (-SERVO_OFF - SERVO_SPACING / 2, -SERVO_OFF + SERVO_SPACING / 2):
    bracket -= cylY(0.85, BR_IN - 1, BR_OUT + 1, x=HX, z=HZ + sz)
for (sx, sz) in STANDOFFS:
    bracket -= cylY(1.7, Y1, BR_OUT + 1, x=HX + sx, z=HZ + sz)

# mounting ears on the base floor (M3), all outside the walls so a screwdriver reaches them from above
MOUNT = [(BACK_X - 5.5, 18.0), (BACK_X - 5.5, -18.0), (76.0, Y1 + T + 5.0), (76.0, Y0 - T - 5.0)]
for (mx, my) in MOUNT:
    if mx < 0:
        ear = box(BACK_X - 11.0, BACK_X + 0.01, my - 6, my + 6, FLOOR_Z, FLOOR_Z + 4)
    else:
        ya, yb = (Y1 + T - 0.01, my + 5.0) if my > 0 else (my - 5.0, Y0 - T + 0.01)
        ear = box(mx - 6, mx + 6, ya, yb, FLOOR_Z, FLOOR_Z + 4)
    housing += ear
    housing -= Manifold.cylinder(10, 1.7, 1.7, 32).translate((mx, my, FLOOR_Z - 1))
housing += box(-16.4, DUCT_BACK_IN, Y0, Y1, FLOOR_Z, HZ - HUB_R - 6)   # back post down to the floor, 6 mm under the hinge tube

# =====================================================================
# Shelf (moving), drawn at rest
# =====================================================================
SY0, SY1 = Y0 + SIDE_GAP, Y1 - SIDE_GAP
shelf = box(DUCT_BACK_IN - 0.2 - 1.0, SHELF_FRONT, SY0, SY1, SHELF_TOP - SHELF_T, SHELF_TOP)
# rounded back edge so the gap to the back wall only grows when tilting
shelf += cylY(HUB_R, SY0, SY1)                                   # hinge tube under the back of the shelf
shelf += box(HX - 3, HX + 3, SY0, SY1, HZ, SHELF_TOP - SHELF_T + 0.01)
# stiffening ribs under the shelf (2, along x), stay above the chute
for yy in (-14.0, 14.0):
    shelf += box(HX, SHELF_FRONT - 25, yy - 1.2, yy + 1.2, SHELF_TOP - SHELF_T - 5, SHELF_TOP - SHELF_T + 0.01)
# hub through the +y wall and square key for the coupler
shelf -= box(HX - KEY / 2 - 0.2, HX + KEY / 2 + 0.2, SY1 - 10.0, SY1 + 1, HZ - KEY / 2 - 0.2, HZ + KEY / 2 + 0.2)  # key socket
shelf -= cylY(2.35, SY0 - 1, SY0 + 12)                           # M4 pivot hole

# key shaft: square in the shelf, round through the wall bearing, square into the coupler
KS_Y0, KS_Y3 = SY1 - 9.7, 34.2
key_shaft = box(HX - KEY / 2, HX + KEY / 2, KS_Y0, SY1 + 0.3, HZ - KEY / 2, HZ + KEY / 2)
key_shaft += cylY(SHAFT_R, SY1 + 0.29, Y1 + T + 0.8)
key_shaft += box(HX - KEY / 2, HX + KEY / 2, Y1 + T + 0.79, KS_Y3, HZ - KEY / 2, HZ + KEY / 2)
# the shelf must not reach under the back wall's outer face
shelf -= box(-100, DUCT_BACK_IN - 1.2, SY0 - 1, SY1 + 1, SHELF_TOP - SHELF_T - 0.5, SHELF_TOP + 1)

# coupler (square key 8 mm) with SG90 horn socket
CPL_Y0 = Y1 + T + 0.3                 # 0.3 mm from the housing wall
CPL_FACE = Y_SPLINE + HORN_SLOT
coupler = cylY(18.5, CPL_Y0, CPL_FACE)
coupler -= box(HX - 4.2, HX + 4.2, CPL_Y0 - 1, 34.4, HZ - 4.2, HZ + 4.2)
coupler -= box(HX - 18.3, HX + 18.3, Y_SPLINE, CPL_FACE + 1, HZ - 3.6, HZ + 3.6)
coupler -= box(HX - 3.6, HX + 3.6, Y_SPLINE, CPL_FACE + 1, HZ - 12.2, HZ + 12.2)
coupler -= cylY(4.4, 34.4, CPL_FACE + 1)                      # horn hub
coupler -= cylY(SHAFT_R + 0.3, CPL_Y0 - 1, Y1 + T + 1.2)        # clear the round part of the key shaft
coupler -= cylY(6.6, CPL_FACE - 2.5, CPL_FACE + 1)            # recess for the round gear boss on top of the servo
# Anti-wobble: an outer ring fills the space up to 0.3 mm from the bracket plate, so the coupler is held
# between the housing wall and the bracket. It starts past the stop post / hook cap (y 36.4), stays outside
# the servo body as it swings (r 20.4) and inside the bracket pillars (r 23.7).
CPL_OUT = BR_IN - 0.3
RING_Y0 = LEV_Y0_PRE = CPL_Y0 + 6.2
coupler += cylY(22.6, CPL_FACE - 0.01, CPL_OUT) - cylY(20.4, CPL_FACE - 0.02, CPL_OUT + 1)
_cone = Manifold.cylinder(CPL_FACE - RING_Y0, 18.5, 22.6).rotate((-90, 0, 0)).translate((HX, RING_Y0, HZ))   # 45 deg: prints without support
coupler += _cone - cylY(18.0, RING_Y0 - 1, CPL_FACE + 1)

# Fail-safe return: a lever on the coupler (pointing down, outside the bin) is pulled forward by a
# rubber band against a stop post -> the shelf is held level whenever the servo is off.
LEVER_L, LEVER_W = 30.0, 6.0
# Posts on the (already printed) housing end at y 35.9, hook cap from 34.9 to 36.4: do not change them.
POST_END = Y1 + T + 5.5
# Lever at the outer end of the posts: 2.5 mm from the housing wall, room for the spring's hook.
LEV_Y1 = POST_END
LEV_Y0 = LEV_Y1 - 3.0
coupler += box(HX - LEVER_W / 2, HX + LEVER_W / 2, LEV_Y0, LEV_Y1, HZ - LEVER_L, HZ - 10)
coupler -= box(HX - LEVER_W / 2 - 1, HX - 1.0, LEV_Y0 - 1, LEV_Y1 + 1, HZ - LEVER_L + 3, HZ - LEVER_L + 5)  # band notch (back side)
POST_R = 2.5
STOP = (HX + LEVER_W / 2 + 2.6, HZ - 22.0)          # the lever rests against this post (band pulls it forward)
HOOK = (HX + 32.0, HZ - LEVER_L + 4.0)              # band anchor
for (px, pz, r) in ((STOP[0], STOP[1], POST_R), (HOOK[0], HOOK[1], POST_R)):
    housing += cylY(r, Y1 + T - 0.01, POST_END, x=px, z=pz)
housing += cylY(4.0, POST_END - 1.0, POST_END + 0.5, x=HOOK[0], z=HOOK[1])  # cap so the band can't slip off

# =====================================================================
# Test hopper: plugs into the duct top
# =====================================================================
dxi0, dxi1 = DUCT_BACK_IN + 0.4, DUCT_FRONT_IN - 0.4
plug = box(dxi0, dxi1, Y0 + 0.4, Y1 - 0.4, MOD_TOP - 6, MOD_TOP + 0.01) - \
    box(dxi0 + 2, dxi1 - 2, Y0 + 2.4, Y1 - 2.4, MOD_TOP - 7, MOD_TOP + 1)
top_x0, top_x1, top_hw, H = -50.0, 60.0, 60.0, 80.0
outer_f = Manifold.batch_hull([box(dxi0, dxi1, Y0 + 0.4, Y1 - 0.4, MOD_TOP, MOD_TOP + 0.01),
                               box(top_x0, top_x1, -top_hw, top_hw, MOD_TOP + H - 0.01, MOD_TOP + H)])
inner_f = Manifold.batch_hull([box(dxi0 + 2, dxi1 - 2, Y0 + 2.4, Y1 - 2.4, MOD_TOP - 0.01, MOD_TOP),
                               box(top_x0 + 2, top_x1 - 2, -top_hw + 2, top_hw - 2, MOD_TOP + H - 0.01, MOD_TOP + H + 0.01)])
test_hopper = plug + (outer_f - inner_f)
# no flat shoulder: the funnel's own slope wedges on the duct rim, so the part prints without overhang


def export(m, path, rot=None):
    if rot is not None:
        m = m.rotate(rot)
    b = m.bounding_box()
    m = m.translate((-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2]))
    mm = m.to_mesh()
    t = trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
    t.export(path)
    print(f"{os.path.basename(path):34s} watertight={t.is_watertight} size={np.round(t.extents, 1)}")


if __name__ == "__main__":
    os.makedirs("out_shelf", exist_ok=True)
    export(housing, "out_shelf/T1_shelf_housing.stl")                      # upright, as in use
    export(shelf, "out_shelf/T2_shelf.stl", rot=(180, 0, 0))              # shelf top on the bed (smooth)
    export(coupler, "out_shelf/T3_servo_coupler.stl", rot=(90, 0, 0))
    export(test_hopper, "out_shelf/T4_test_hopper.stl", rot=(180, 0, 0))  # upside down: wide rim on the bed
    export(bracket, "out_shelf/T5_servo_bracket.stl", rot=(-90, 0, 0))    # plate on the bed, pillars up
    export(key_shaft, "out_shelf/T6_key_shaft.stl", rot=(90, 0, 0))      # standing
