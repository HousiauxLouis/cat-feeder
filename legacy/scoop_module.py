"""
Scoop dispenser module (replaces rotating disc + bearing).

Principle: a scoop on an arm turns on the SG90 axis (horizontal). It fills in a loose pile of kibble
at the back-bottom, lifts 180 deg over the top and pours forward onto a 42 deg ramp that leads out.
Kibble arrives through a wide vertical duct at the back. Nothing fixed is closer than 12 mm to the
moving scoop, so kibble can never be pinched. The scoop never enters the front sector, where the
divider + exit ramp sit.

Coordinates = base coordinates of the feeder (mm): x forward, y to the right, z up from the base
bottom. Axis of the scoop along y at (AX, AZ). Angles alpha: measured from straight up, positive
towards the front: point = (AX + r sin a, AZ + r cos a).
"""
import math, os
import numpy as np, trimesh
from manifold3d import Manifold, CrossSection, OpType, set_circular_segments

set_circular_segments(128)

AX, AZ = 44.0, 54.0            # scoop axis in base coordinates
W = 56.0                       # inner width of the bin (y from -W/2 to +W/2)
T = 2.4                        # wall thickness
CLR = 12.0                     # clearance between the moving scoop and any fixed kibble surface

# rotor
R_AXLE, R_I, R_O = 5.0, 24.0, 36.0
CUP_DEG = 40.0
A_START, A_END = 200.0, 380.0  # trailing plate angle at the fill / pour positions (180 deg stroke)
ROT_GAP = 1.0                  # axial gap rotor <-> side walls

# fixed geometry
R_BIN = R_O + CLR              # 48: curved bottom
DUCT_FRONT_X = AX - R_BIN      # -4: front face of the duct wall, facing the scoop
DUCT_BACK_X = -44.0            # inner face of the duct back wall
DUCT_LIP_Z = AZ + 5.0          # bottom edge of the duct front wall (kibble flows out under it)
TOP_Z = 84.0                   # top of the base = bottom of the hopper
A_DIV, R_DIV = 150.0, 16.0     # divider angle and inner end
RAMP_END = (87.0, 9.0)         # ramp exit at the inside face of the base front wall
FLOOR_Z = 3.0                  # base floor top


def P(r, a):
    return (AX + r * math.sin(math.radians(a)), AZ + r * math.cos(math.radians(a)))


def prism_xz(pts, y0, y1):
    """Extrude a polygon given in (x, z) between y0 and y1."""
    cs = CrossSection([[(x, z) for x, z in pts]])
    m = cs.extrude(y1 - y0)                      # along +z in local coords
    # local (x, y, z) -> world (x, z, y): rotate +90 about x maps local y->z, z->-y
    m = m.rotate((90, 0, 0))                     # local z (extrusion) -> world -y
    return m.translate((0, y1, 0))


def plate(p0, p1, t, y0, y1, side=1):
    """Thin plate from p0 to p1 in the x-z plane, thickness t on one side, across y0..y1."""
    (x0, z0), (x1, z1) = p0, p1
    dx, dz = x1 - x0, z1 - z0
    L = math.hypot(dx, dz)
    nx, nz = -dz / L * side, dx / L * side
    pts = [(x0, z0), (x1, z1), (x1 + nx * t, z1 + nz * t), (x0 + nx * t, z0 + nz * t)]
    if CrossSection([pts]).area() < 0:
        pts = pts[::-1]
    return prism_xz(pts, y0, y1)


def arc_band(r0, r1, a0, a1, y0, y1, n=64):
    pts = [P(r1, a0 + (a1 - a0) * i / n) for i in range(n + 1)]
    pts += [P(r0, a1 - (a1 - a0) * i / n) for i in range(n + 1)]
    if CrossSection([pts]).area() < 0:
        pts = pts[::-1]
    return prism_xz(pts, y0, y1)


def cylY(r, y0, y1, x=AX, z=AZ):
    return Manifold.cylinder(y1 - y0, r, r).rotate((-90, 0, 0)).translate((x, y0, z))


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


Y0, Y1 = -W / 2, W / 2

# =====================================================================
# Fixed housing
# =====================================================================
# kibble-contact surfaces (extruded across the inner width)
floor_start = (DUCT_BACK_X, AZ - 20.0)
floor_end = P(R_BIN, 225.0)
inner = []
inner.append(box(DUCT_FRONT_X - T, DUCT_FRONT_X, Y0, Y1, DUCT_LIP_Z, TOP_Z))            # duct front wall
inner.append(box(DUCT_BACK_X - T, DUCT_BACK_X, Y0, Y1, FLOOR_Z, TOP_Z))                  # duct back wall
inner.append(plate(floor_start, floor_end, T, Y0, Y1, side=-1))                           # floor under duct
inner.append(arc_band(R_BIN, R_BIN + T, A_DIV, 225.0 + 3, Y0, Y1))                       # curved bottom
inner.append(plate(P(R_DIV, A_DIV), P(R_BIN + 1, A_DIV), T, Y0, Y1, side=1))             # divider
ramp_top = P(R_DIV, A_DIV)
inner.append(plate(ramp_top, RAMP_END, T, Y0, Y1, side=-1))                               # exit ramp
housing = Manifold.batch_boolean(inner, OpType.Add)

# side walls: cover everything that holds kibble, up to the top of the duct
side_pts = [(DUCT_BACK_X - T, FLOOR_Z), (DUCT_BACK_X - T, TOP_Z), (DUCT_FRONT_X, TOP_Z),
            (DUCT_FRONT_X, AZ + 20)]
for i in range(0, 41):                                   # over the top-back of the scoop circle... no:
    pass
side_outline = CrossSection([side_pts + [(AX, AZ + 20), (AX + 30, AZ + 6), (RAMP_END[0], RAMP_END[1] + 34),
                                         (RAMP_END[0], FLOOR_Z), ]])
side_outline = side_outline + CrossSection.circle(R_BIN + T, 128).translate((AX, AZ))
side_outline = side_outline ^ CrossSection.square((400, TOP_Z - FLOOR_Z)).translate((-200, FLOOR_Z))
side_outline = side_outline ^ CrossSection.square((RAMP_END[0] - (DUCT_BACK_X - T), 400)).translate((DUCT_BACK_X - T, -100))


def side_wall(y0, y1):
    return side_outline.extrude(y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))


housing += side_wall(Y1, Y1 + T) + side_wall(Y0 - T, Y0)

# the region above the scoop circle between the duct and the front must stay open (scoop swings there)
swing_clear = cylY(R_O + CLR - 0.01, Y0, Y1) ^ box(-200, 200, Y0, Y1, AZ, 200)
housing -= swing_clear ^ box(DUCT_FRONT_X + 0.01, 200, Y0 - 0.01, Y1 + 0.01, AZ, 200)

# axle holes: +y hub bushing, -y M4 pivot bolt
HUB_R = 9.0
housing -= cylY(HUB_R + 0.6, Y1 - 1, Y1 + T + 1)
housing -= cylY(2.25, Y0 - T - 1, Y0 + 1)

# servo bracket (SG90, shaft on the axis pointing -y, tabs on the outer face of the plate)
SERVO_L, SERVO_W, SERVO_OFF, SERVO_SPACING = 23.2, 12.8, 5.4, 27.5
Y_SPLINE = 35.0                                          # spline tip (horn plate 35..37)
BR_OUT = Y_SPLINE + 10.8                                 # tabs rest here (45.8)
BR_IN = BR_OUT - 4.0
bracket = box(AX - 34, AX + 22, BR_IN, BR_OUT, AZ - 16, AZ + 16)
bracket -= box(AX - SERVO_OFF - SERVO_L / 2, AX - SERVO_OFF + SERVO_L / 2, BR_IN - 1, BR_OUT + 1,
               AZ - SERVO_W / 2, AZ + SERVO_W / 2)
for sx in (-SERVO_OFF - SERVO_SPACING / 2, -SERVO_OFF + SERVO_SPACING / 2):
    bracket -= Manifold.cylinder(6, 0.85, 0.85, 32).rotate((-90, 0, 0)).translate((AX + sx, BR_IN - 1, AZ))
# standoffs from the side wall to the bracket (outside the coupler radius 20)
for (sx, sz) in ((-30, 12), (-30, -12), (18, 12), (18, -12)):
    bracket += box(AX + sx - 2.5, AX + sx + 2.5, Y1 + T - 0.01, BR_IN + 0.01, AZ + sz - 2.5, AZ + sz + 2.5)
housing += bracket

# mounting feet (M3 clearance) on the base floor
FEET = [(-30.0, 40.0), (-30.0, -40.0), (70.0, 40.0), (70.0, -40.0)]
for (fx, fy) in FEET:
    sgn = 1 if fy > 0 else -1
    foot = box(fx - 6, fx + 6, min(fy - 6, sgn * (W / 2 + T) - sgn * 0.5), max(fy + 6, sgn * (W / 2 + T) - sgn * 0.5),
               FLOOR_Z, FLOOR_Z + 4)
    foot -= Manifold.cylinder(10, 1.7, 1.7, 32).translate((fx, fy, FLOOR_Z - 1))
    housing += foot
# vertical ribs under the curved bottom / floor so the housing stands on its feet
for (rx0, rx1) in ((-34, -26), (66, 74)):
    for sgn in (-1, 1):
        y0, y1 = sorted((sgn * (W / 2 + T - 0.5), sgn * 46))
        housing += box(rx0, rx1, y0, y1, FLOOR_Z, FLOOR_Z + 4)
housing += box(DUCT_BACK_X - T, DUCT_BACK_X, Y0 - T, Y1 + T, FLOOR_Z, FLOOR_Z + 4)

# =====================================================================
# Rotor (drawn at the START / fill position)
# =====================================================================
RY0, RY1 = Y0 + ROT_GAP, Y1 - ROT_GAP


def rotor_at(a_t):
    r = cylY(R_AXLE, RY0, RY1)
    r += plate(P(R_AXLE - 1, a_t), P(R_O, a_t), T, RY0, RY1, side=1)          # trailing plate (arm)
    r += arc_band(R_O - 2.0, R_O, a_t, a_t + CUP_DEG, RY0, RY1)                # outer wall
    r += arc_band(R_I, R_I + 2.0, a_t, a_t + CUP_DEG, RY0, RY1)                # inner lip
    for (y0, y1) in ((RY0, RY0 + 2.0), (RY1 - 2.0, RY1)):                      # cup end plates
        r += arc_band(R_I, R_O, a_t, a_t + CUP_DEG, y0, y1)
    # hub through the +y wall with a square key for the coupler
    r += cylY(HUB_R, RY1 - 0.01, Y1 + T + 0.6)
    r += box(AX - 5, AX + 5, Y1 + T + 0.5, Y_SPLINE - 4.0, AZ - 5, AZ + 5)
    # pivot hole for the M4 bolt at -y
    r -= cylY(2.35, RY0 - 1, RY0 + 12)
    return r


rotor = rotor_at(A_START)

# coupler: square socket on the rotor key, SG90 horn socket towards the servo
CPL_Y0 = Y1 + T + 0.6 + 0.4
coupler = cylY(18.5, CPL_Y0, Y_SPLINE + 3.0)
coupler -= box(AX - 5.2, AX + 5.2, CPL_Y0 - 1, Y_SPLINE - 3.6, AZ - 5.2, AZ + 5.2)
coupler -= box(AX - 18.3, AX + 18.3, Y_SPLINE, Y_SPLINE + 4, AZ - 3.6, AZ + 3.6)      # double-arm horn
coupler -= box(AX - 3.6, AX + 3.6, Y_SPLINE, Y_SPLINE + 4, AZ - 12.2, AZ + 12.2)      # cross horn
coupler -= cylY(4.4, Y_SPLINE - 4, Y_SPLINE + 4)                                       # horn hub

# =====================================================================
# Test hopper (sits in the top of the duct, for testing the module on its own)
# =====================================================================
dxi0, dxi1 = DUCT_BACK_X + 0.4, DUCT_FRONT_X - T - 0.4
plug = box(dxi0, dxi1, Y0 + 0.4, Y1 - 0.4, TOP_Z - 8, TOP_Z + 0.01)
plug -= box(dxi0 + 2, dxi1 - 2, Y0 + 2.4, Y1 - 2.4, TOP_Z - 9, TOP_Z + 1)
top_x0, top_x1, top_hw, H = -80.0, 30.0, 60.0, 80.0
outer_f = Manifold.batch_hull([box(dxi0, dxi1, Y0 + 0.4, Y1 - 0.4, TOP_Z, TOP_Z + 0.01),
                               box(top_x0, top_x1, -top_hw, top_hw, TOP_Z + H - 0.01, TOP_Z + H)])
inner_f = Manifold.batch_hull([box(dxi0 + 2, dxi1 - 2, Y0 + 2.4, Y1 - 2.4, TOP_Z - 0.01, TOP_Z),
                               box(top_x0 + 2, top_x1 - 2, -top_hw + 2, top_hw - 2, TOP_Z + H - 0.01, TOP_Z + H + 0.01)])
test_hopper = plug + (outer_f - inner_f)
# shoulder resting on the duct walls
test_hopper += box(dxi0 - 2.8, dxi1 + 2.8, Y0 - 2.4, Y1 + 2.4, TOP_Z, TOP_Z + 2.0) - \
    box(dxi0 + 2, dxi1 - 2, Y0 + 2.4, Y1 - 2.4, TOP_Z - 1, TOP_Z + 3)


# =====================================================================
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
    os.makedirs("out_scoop", exist_ok=True)
    export(housing, "out_scoop/S1_scoop_housing.stl", rot=(-90, 0, 0))   # printed on its +y side wall
    export(rotor, "out_scoop/S2_scoop_rotor.stl", rot=(90, 0, 0))        # printed on its -y end
    export(coupler, "out_scoop/S3_servo_coupler.stl", rot=(90, 0, 0))
    export(test_hopper, "out_scoop/S4_test_hopper.stl")
