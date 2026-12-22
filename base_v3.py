"""
Feeder v3 lower part: a PLINTH instead of the 4 legs, and a round SCALE TRAY for a bought bowl
(default 145 mm diameter, 37 mm tall) instead of the printed bowl + rectangular scale.
Everything above (base, shelf module, hopper, lid, sleeve, flap, ESP32 cradle) is unchanged.

Feeder coordinates as in full_feeder_v2 (x forward, z up, base bottom at z = 0); the floor is at z = -PL_H.
"""
import math, os
import numpy as np, trimesh
from manifold3d import Manifold, CrossSection, JoinType, OpType
import full_feeder_v2 as F
from full_feeder_v2 import rsq, prism, cyl, box

BOWL_D, BOWL_H = 145.0, 37.0            # your bowl
PL_H = 68.0                              # plinth height (bowl rim 8 mm under the feeder's base)
PL_WALL = 3.0
TUCK = 14.0                              # how far the bowl goes under the feeder
PAN_WALL, PAN_FLOOR, PAN_RIM = 3.0, 2.5, 16.0
PLATE_GAP = 1.5                          # plate to pan wall
PLATE_R = BOWL_D / 2 + 3.0               # 75.5
PAN_R_IN = PLATE_R + PLATE_GAP           # 77
PAN_R = PAN_R_IN + PAN_WALL              # 80
CX = F.BODY / 2 - TUCK + BOWL_D / 2      # bowl centre (x), 152.5
BAY_R = PAN_R + 0.4                      # round bay in the plinth front

# ---------------------------------------------------------------- plinth
outer = rsq(F.BODY, F.BODY_R)
inner = rsq(F.BODY - 2 * PL_WALL, F.BODY_R - PL_WALL)
bay_out = CrossSection.circle(BAY_R, 256).translate((CX, 0))
bay_in = CrossSection.circle(BAY_R + PL_WALL, 256).translate((CX, 0))
shell = (outer - bay_out) - (inner - bay_in)
plinth = prism(shell, -PL_H, 0)
# Build 2: a BOTTOM PLATE closes the plinth. It sits inside the walls, flush with their bottom edge, and is held
# by 4 round-head (pan/button) M3 x 8 into heat inserts in the bottom of the 4 posts. Under each post the plate
# has a 5 mm pad with a pocket for the screw head (posts end on top of the pads), so no head sticks out underneath.
BP_T, BP_CLR = 2.5, 0.4
BP_PAD_H, BP_PAD_R = 5.0, 7.0            # pad thickness (plate included) and radius, under each post
M3_HEAD_D, M3_HEAD_H = 6.6, 2.8          # pocket for a pan/button head (ISO 7380: 5.7 x 1.65, DIN 7985: 5.6 x 2.4)
# 4 posts where the legs were: same M4 inserts, same M4 x 12 bolts from inside the base
for (x, y) in F.leg_corners:
    sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
    ph = PL_H - BP_PAD_H
    post = cyl(ph, 7.0, z=-ph, x=x, y=y)
    rib = Manifold.batch_hull([cyl(ph, 2.0, z=-ph, x=x, y=y), cyl(ph, 2.0, z=-ph, x=x + sx * 20, y=y + sy * 20)])
    plinth += (post + rib) ^ prism(outer - bay_out, -PL_H, 0)
    plinth -= cyl(9.5, F.INSERT_M4 / 2, z=-9.0, x=x, y=y)
    plinth -= cyl(6.5, F.INSERT_M3 / 2, z=-ph - 0.01, x=x, y=y)          # M3 insert for the bottom plate
# the shelf module's 4 screw heads stick out 1.5 mm under the base floor: clear them.
# why: kept at the front ears' OLD x 70 so the printed plinth stays as it is; at the new x 64 (shelf_module
# FRONT_EAR_X) the heads meet no plinth material (checked), so no pocket is needed there.
for (mx, my) in [(m[0] if m[0] < 0 else 70.0, m[1]) for m in F.SM.MOUNT]:
    plinth -= cyl(3.0, 5.0, z=-2.5, x=mx, y=my)
# arch at the bottom of the bay wall: the tray's tongue and the scale wires pass through
ARCH_W, ARCH_H = 44.0, 10.0              # build 2: 44 wide (was 30) for the wider hook block with 2 lock screws
plinth -= box(CX - BAY_R - PL_WALL - 2, CX - BAY_R + 4, -ARCH_W / 2, ARCH_W / 2, -PL_H - 1, -PL_H + ARCH_H)

# ---------------------------------------------------------------- scale pan (local: origin = bowl centre, z = 0 floor, -x = feeder)
# Weighing with a BAR LOAD CELL + HX711 (no springs, no switch). The bar is a cantilever:
#   back end  -> bolted DOWN onto a pad of the pan   (2 x M4 from under the pan)
#   front end -> bolted UP to a boss under the plate (2 x M4 from the top of the plate)
# The bowl centre is over the middle of the bar. Plate and pan never touch: only the bar joins them.
CELL_L, CELL_W, CELL_H = 75.0, 12.7, 12.7     # your bar: 75 long; 12.7 x 12.7 section assumed (measure it!)
HOLE_END = 5.0                               # outer hole centre from the end of the bar (75 - 2 x 5 = 65 between outer holes)
HOLE_PITCH = 11.2                            # centre distance of the two holes of a pair (7.2 thread to thread + 4)
PITCH_TOL = 1.4                              # the inner hole is a slot: any pitch from 9.8 to 12.6 fits
PAD_H = 4.0                                  # spacer under the fixed end = gap under the rest of the bar
BOSS_H = 2.0                                 # spacer over the free end  = gap between the bar and the plate
M4_CLR, M4_HEAD_R, M4_HEAD_H = 4.5, 3.9, 4.1 # M4 socket-head screw: clearance hole, counterbore
CELL_X0 = -CELL_L / 2                        # bar along x, centred under the bowl; fixed end at the back (-x)
CELL_Z0 = PAN_FLOOR + PAD_H                  # underside of the bar
Z_FREE = CELL_Z0 + CELL_H + BOSS_H           # underside of the plate (fixed height now: nothing moves)
END_LEN = HOLE_END + HOLE_PITCH + PITCH_TOL + 4.0   # length of the bar clamped at each end


def _m4_pair(x_outer, sign, z0, z1, cb_from_top):
    """Two M4 holes for one end of the bar: round outer hole, slotted inner hole, counterbores for the heads."""
    xo, xi = x_outer, x_outer + sign * HOLE_PITCH
    m = cyl(z1 - z0 + 2, M4_CLR / 2, z=z0 - 1, x=xo)
    m += Manifold.batch_hull([cyl(z1 - z0 + 2, M4_CLR / 2, z=z0 - 1, x=xi - PITCH_TOL), cyl(z1 - z0 + 2, M4_CLR / 2, z=z0 - 1, x=xi + PITCH_TOL)])
    zc = (z1 - M4_HEAD_H) if cb_from_top else (z0 - 1)
    m += cyl(M4_HEAD_H + 1, M4_HEAD_R, z=zc, x=xo)
    m += Manifold.batch_hull([cyl(M4_HEAD_H + 1, M4_HEAD_R, z=zc, x=xi - PITCH_TOL), cyl(M4_HEAD_H + 1, M4_HEAD_R, z=zc, x=xi + PITCH_TOL)])
    return m


pan = cyl(PAN_RIM, PAN_R) - cyl(PAN_RIM, PAN_R_IN, z=PAN_FLOOR)
# pad under the fixed (back) end, with two low side walls that keep the bar straight while you tighten
pan += box(CELL_X0 - 1.0, CELL_X0 + END_LEN, -CELL_W / 2 - 3.0, CELL_W / 2 + 3.0, PAN_FLOOR - 0.01, CELL_Z0)
for sy in (-1, 1):
    y0, y1 = sorted((sy * (CELL_W / 2 + 0.25), sy * (CELL_W / 2 + 3.0)))
    pan += box(CELL_X0 - 1.0, CELL_X0 + END_LEN, y0, y1, CELL_Z0 - 0.01, CELL_Z0 + 4.0)
pan -= _m4_pair(CELL_X0 + HOLE_END, +1, 0.0, CELL_Z0, cb_from_top=False)
# Overload stops: 4 x M3 x 16 screwed down through the plate (adjustable from the top, heads sunk in wells);
# their tips stop 0.3-0.4 mm above 4 landing pads of the pan. Normal weights never reach them; if someone
# leans on the plate, the screws land on the pads and take the load instead of the bar.
# Build 2: these 4 points now hold the scale plate cover (18): an M2 heat insert at the bottom of each well, the
# cover's pegs sit in the wells and an M2 round-head screw comes down through each peg. The +x one moved 62 -> 56 so
# its head is under the bowl, inside the cover's bowl edge (now part of the cover) and reachable.
STOPS = [(56.0, 0.0), (-62.0, 0.0), (0.0, 62.0), (0.0, -62.0)]
M2_INS_L = 4.0                               # M2 heat insert length (3 or 4 mm both fit; OD ~3.5, hole F.INSERT_M2 3.2)
STOP_PAD_TOP = PAN_FLOOR + 2.3
STOP_BOSS = 8.0                              # threaded boss under the plate
STOP_WELL = 5.4                              # depth of the head well in the plate top
for (x, y) in STOPS:
    pan += cyl(STOP_PAD_TOP - PAN_FLOOR + 0.01, 5.5, z=PAN_FLOOR - 0.01, x=x, y=y)
# HX711 board: screwed on two posts (its 2 mounting holes are on the short edge next to GND/DT/SCK/VCC),
# the other end rests on a small bar. Board 34 x 21 mm assumed, holes 15.5 mm apart, 2.5 mm from the edges;
# the second hole is a slot, so any spacing from 14 to 17 mm fits. 2 x M3 x 6 (or M2.5) into the plastic.
HX_L, HX_W = 34.0, 21.0
HX_X0, HX_Y0 = -19.0, -45.0                  # board corner; the hole edge is at the back (-x), near the wire exit
HX_Z = PAN_FLOOR + 3.0                       # underside of the board (room for the solder joints)
HX_HOLE_X = HX_X0 + 2.5
HX_HOLE_Y = (HX_Y0 + HX_W / 2 - 7.75, HX_Y0 + HX_W / 2 + 7.75)
HX_SLOT = 1.5
for k, hy in enumerate(HX_HOLE_Y):
    e = HX_SLOT if k == 1 else 0.0
    pan += Manifold.batch_hull([cyl(HX_Z - PAN_FLOOR + 0.01, 3.4, z=PAN_FLOOR - 0.01, x=HX_HOLE_X, y=hy - e),
                                cyl(HX_Z - PAN_FLOOR + 0.01, 3.4, z=PAN_FLOOR - 0.01, x=HX_HOLE_X, y=hy + e)])
    pan -= Manifold.batch_hull([cyl(HX_Z, 1.25, z=0.6, x=HX_HOLE_X, y=hy - e), cyl(HX_Z, 1.25, z=0.6, x=HX_HOLE_X, y=hy + e + 0.001)])
pan += box(HX_X0 + HX_L - 5.0, HX_X0 + HX_L - 2.0, HX_Y0 + 1.0, HX_Y0 + HX_W - 1.0, PAN_FLOOR - 0.01, HX_Z)   # rest for the other end

# ---- lock to the feeder: tongue under the bay wall, hook block behind it, and TWO M3 x 16 screws (build 2; was one)
#      from inside the pan through a raised tab, through the plinth wall, into the hook block -> the tray can neither
#      be lifted nor turn about the screw
wall_out = -BAY_R                     # bay wall outer face at y = 0 (local x)
wall_in = wall_out - PL_WALL
TONGUE_W = ARCH_W - 2.0
LOCK_Z = 19.0                         # screw height above the floor (9 mm above the arch)
TAB_TOP = 24.0
pan += box(wall_in - 14.0, -PAN_R + 3.0, -TONGUE_W / 2, TONGUE_W / 2, 0, 2.5)
HOOK_Y0, HOOK_Y1 = -TONGUE_W / 2, 13.0                     # leaves 8 mm beside it for the wire
LOCK_YS = (-8.0, 8.0)                                       # the two lock screws
TAB_HW = 16.0
pan += box(wall_in - 14.0, wall_in - 0.6, HOOK_Y0, HOOK_Y1, 0, TAB_TOP)
pan += (cyl(TAB_TOP, PAN_R) - cyl(TAB_TOP + 2, PAN_R_IN, z=-1)) ^ box(-PAN_R - 1, -PAN_R + 12, -TAB_HW, TAB_HW, 0, TAB_TOP)   # raised tab of the back wall
for ly in LOCK_YS:
    pan -= cyl(8, 1.75).rotate((0, 90, 0)).translate((-PAN_R - 2, ly, LOCK_Z))                                     # clearance through the tab
    pan -= cyl(13.4, 1.25).rotate((0, 90, 0)).translate((wall_in - 14.0 + 0.6, ly, LOCK_Z))                         # pilot in the hook block
    plinth -= cyl(PL_WALL + 2, 1.8).rotate((0, 90, 0)).translate((CX + wall_in - 1, ly, -PL_H + LOCK_Z))           # hole in the plinth bay wall
# wire: hole through the pan wall, then over the tongue beside the hook
WIRE_Y, WIRE_Z = 15.0, 6.0
pan -= Manifold.batch_hull([cyl(12, 2.2).rotate((0, 90, 0)).translate((-PAN_R - 2, WIRE_Y, WIRE_Z)), cyl(12, 2.2).rotate((0, 90, 0)).translate((-PAN_R - 2, WIRE_Y + 3.0, WIRE_Z))])   # 4 wires to the ESP32


# ---------------- plinth bottom plate (build 2) ----------------
# Fills the inside of the plinth walls (0.4 mm gap), flush with their bottom edge; notch at the front where the
# tray's tongue and hook block come in under the arch. 4 round-head M3 x 8 into the posts, heads in pockets.
_bp_cs = (rsq(F.BODY - 2 * PL_WALL, F.BODY_R - PL_WALL) - CrossSection.circle(BAY_R + PL_WALL, 256).translate((CX, 0))).offset(-BP_CLR, JoinType.Round)
bottom_plate = prism(_bp_cs, -PL_H, -PL_H + BP_T)
for (x, y) in F.leg_corners:
    bottom_plate += cyl(BP_PAD_H, BP_PAD_R, z=-PL_H, x=x, y=y) ^ prism(_bp_cs, -PL_H, -PL_H + BP_PAD_H)
bottom_plate -= box(CX + wall_in - 14.0 - 1.0, F.BODY, -TONGUE_W / 2 - 1.0, TONGUE_W / 2 + 1.0, -PL_H - 1, -PL_H + BP_T + 1)
for (x, y) in F.leg_corners:
    bottom_plate -= cyl(BP_PAD_H + 2, 1.7, z=-PL_H - 1, x=x, y=y)
    bottom_plate -= cyl(M3_HEAD_H + 0.01, M3_HEAD_D / 2, z=-PL_H - 0.01, x=x, y=y)   # pocket for the round M3 head


# The plate's top is flat so it prints face down with no bridge; the lip that centres the bowl is a separate
# thin ring (same outside diameter as the plate) glued on top.
RING_R0, RING_H = BOWL_D / 2 + 1.0, 3.0
bowl_ring = cyl(RING_H, PLATE_R) - cyl(RING_H + 2, RING_R0, z=-1)          # plain ring (glued)

# Clip-on version: the same lip plus a skirt that goes down around the edge of the plate, so the ring
# centres itself and cannot slide off (no glue needed). The skirt is cut away at the back, where the
# pan's lock tab stands.
SKIRT_CLR, SKIRT_T, SKIRT_H = 0.2, 1.6, 3.5
CLIP_LIP_H = 10.0                    # height of the edge around the bowl
SKIRT_R0 = PLATE_R + SKIRT_CLR
SKIRT_R1 = SKIRT_R0 + SKIRT_T
bowl_ring_clip = cyl(CLIP_LIP_H, SKIRT_R1) - cyl(CLIP_LIP_H + 2, RING_R0, z=-1)
bowl_ring_clip -= cyl(1.01, RING_R0, RING_R0 + 1.0, z=CLIP_LIP_H - 1.0)                     # small lead-in chamfer for the bowl
bowl_ring_clip += cyl(SKIRT_H + 0.01, SKIRT_R1, z=-SKIRT_H) - cyl(SKIRT_H + 2, SKIRT_R0, z=-SKIRT_H - 1)
bowl_ring_clip -= box(-SKIRT_R1 - 1, -PLATE_R + 6.0, -11.0, 11.0, -SKIRT_H - 1, -0.0)      # gap in the skirt for the lock tab
bowl_ring_clip -= (cyl(CLIP_LIP_H + 2, SKIRT_R1 + 1, z=-1) - cyl(CLIP_LIP_H + 4, PLATE_R, z=-2)) ^ box(-SKIRT_R1 - 2, 0, -11.0, 11.0, -1, CLIP_LIP_H + 1)   # and no overhang past the plate there
# both rings: same notch as the plate at the back, over the head of the lock screw (the plate moves down past it)
_notch = box(-SKIRT_R1 - 2, -PLATE_R + 5.5, -6.5, 6.5, -SKIRT_H - 1, CLIP_LIP_H + 1)
bowl_ring -= _notch
bowl_ring_clip -= _notch


def scale_plate(zu):
    p = cyl(F.PL_T, PLATE_R, z=zu)
    # boss under the plate over the FREE (front) end of the bar, with two side walls like the pad
    x1 = CELL_X0 + CELL_L
    p += box(x1 - END_LEN, x1 + 1.0, -CELL_W / 2 - 3.0, CELL_W / 2 + 3.0, zu - BOSS_H, zu + 0.01)
    for sy in (-1, 1):
        y0, y1 = sorted((sy * (CELL_W / 2 + 0.25), sy * (CELL_W / 2 + 3.0)))
        p += box(x1 - END_LEN, x1 + 1.0, y0, y1, zu - BOSS_H - 4.0, zu - BOSS_H + 0.01)
    p -= _m4_pair(x1 - HOLE_END, -1, zu - BOSS_H, zu + F.PL_T, cb_from_top=True)
    for (x, y) in STOPS:                                   # overload stop screws
        p += cyl(STOP_BOSS + 0.01, 5.0, z=zu - STOP_BOSS, x=x, y=y)
        p -= cyl(STOP_BOSS + F.PL_T + 2, 1.3, z=zu - STOP_BOSS - 1, x=x, y=y)      # room for the M2 screw tip
        p -= cyl(STOP_WELL + 1, 3.1, z=zu + F.PL_T - STOP_WELL, x=x, y=y)          # well for the cover's peg
        p -= cyl(M2_INS_L + 0.5 + 0.01, F.INSERT_M2 / 2, z=zu + F.PL_T - STOP_WELL - M2_INS_L - 0.5, x=x, y=y)   # M2 insert
    # 4 stiffening ribs under the plate (clear of the bar and of the HX711)
    for a in (45, 135, 225, 315):
        r = box(14.0, PLATE_R - 4.0, -1.2, 1.2, zu - 3.0, zu + 0.01).rotate((0, 0, a))
        p += r
    # notch at the back for the heads of the two lock screws
    p -= box(-PLATE_R - 1, -PLATE_R + 5.5, -12.5, 12.5, zu - 1, zu + F.PL_T + 4)
    return p


# stand-ins for checks: the bar, the HX711 board, the M4 screws and the lock screw head
cell = box(CELL_X0, CELL_X0 + CELL_L, -CELL_W / 2, CELL_W / 2, CELL_Z0, CELL_Z0 + CELL_H)
# Build 2: Louis' HX711 is an HW-031 board, ~24.8 x 16.2 mm, NO mounting holes (measured on a photo, +-0.5).
# Part 16b = a cradle screwed onto the 2 existing pan posts (2 x M3 x 8, one hole slotted like the post) and resting
# on the existing far-end rest. The board drops in components up, sits on two side rails (2.5 mm of room for the
# solder joints underneath) and is held by two small lips over its long edges; the short edges (pin rows: VCC/SCK/
# DT/GND toward -x, E+/E-/A-/A+/B-/B+ toward +x) stay open for the wires. Solder the wires straight on the pads.
HXN_L, HXN_W, HXN_T = 24.8, 16.2, 1.6          # new board (measure it: HXN_* are photo estimates)
HXC_CLR, HXC_BASE, HXC_ROOM, HXC_WALL = 0.3, 2.0, 2.5, 1.6
HXC_X0 = -12.0                                  # board's -x edge (clear of the screw heads at x -16.5)
_bx0, _bx1 = HXC_X0, HXC_X0 + HXN_L
_by0, _by1 = HX_Y0 + HX_W / 2 - HXN_W / 2, HX_Y0 + HX_W / 2 + HXN_W / 2
_zb = HX_Z + HXC_BASE + HXC_ROOM                # underside of the board
_c = HXC_CLR
hx_cradle = box(HX_X0 - 1.0, HX_X0 + HX_L, HX_Y0, HX_Y0 + HX_W, HX_Z, HX_Z + HXC_BASE)          # plate on posts + rest
for y0, y1 in ((_by0 - _c - HXC_WALL, _by0 - _c), (_by1 + _c, _by1 + _c + HXC_WALL)):           # side walls
    hx_cradle += box(_bx0 - _c - 1.2, _bx1 + _c + 1.2, y0, y1, HX_Z + HXC_BASE - 0.01, _zb + HXN_T + 0.6)
for y0, y1 in ((_by0 - _c, _by0 + 1.2), (_by1 - 1.2, _by1 + _c)):                                # rails under the long edges
    hx_cradle += box(_bx0 + 1.0, _bx1 - 1.0, y0, y1, HX_Z + HXC_BASE - 0.01, _zb)
for x0, x1 in ((_bx0 - _c - 1.2, _bx0 - _c), (_bx1 + _c, _bx1 + _c + 1.2)):                     # corner stops (pins clear)
    for y0, y1 in ((_by0 - _c - 0.01, _by0 + 1.3), (_by1 - 1.3, _by1 + _c + 0.01)):
        hx_cradle += box(x0, x1, y0, y1, HX_Z + HXC_BASE - 0.01, _zb + HXN_T)
for sy, yw in ((-1, _by0 - _c), (1, _by1 + _c)):      # snap lips: flat underside on the board, sloped top to snap in
    xm = (_bx0 + _bx1) / 2
    zl = _zb + HXN_T + 0.05                              # lip underside, 0.05 over the board top
    yi = yw - sy * 0.9                                   # lip reaches 0.9 from the wall = 0.6 over the board edge
    hx_cradle += Manifold.batch_hull([box(xm - 3.5, xm + 3.5, min(yw, yi), max(yw, yi), zl, zl + 0.3),
                                      box(xm - 3.5, xm + 3.5, min(yw, yw + sy * 0.01), max(yw, yw + sy * 0.01), zl, zl + 1.0)])
    hx_cradle += box(xm - 3.5, xm + 3.5, min(yw, yw + sy * HXC_WALL), max(yw, yw + sy * HXC_WALL), HX_Z + HXC_BASE, zl + 1.0)
    # relief slots beside each lip so the wall flexes when the board snaps in
    for dx in (-4.5, 3.5):
        hx_cradle -= box(xm + dx, xm + dx + 1.0, min(yw - sy * 0.1, yw + sy * (HXC_WALL + 0.1)), max(yw - sy * 0.1, yw + sy * (HXC_WALL + 0.1)), _zb - 1.0, _zb + HXN_T + 2)
for k, hy in enumerate(HX_HOLE_Y):                                                               # screw holes (2nd slotted)
    e = HX_SLOT if k == 1 else 0.0
    hx_cradle -= Manifold.batch_hull([cyl(HXC_BASE + 2, 1.7, z=HX_Z - 1, x=HX_HOLE_X, y=hy - e), cyl(HXC_BASE + 2, 1.7, z=HX_Z - 1, x=HX_HOLE_X, y=hy + e)])
hx711 = box(_bx0, _bx1, _by0, _by1, _zb, _zb + HXN_T + 2.0)       # new board + its parts on top
lock_head = cyl(3.0, 2.9).rotate((0, 90, 0)).translate((-PAN_R_IN, LOCK_YS[0], LOCK_Z)) + cyl(3.0, 2.9).rotate((0, 90, 0)).translate((-PAN_R_IN, LOCK_YS[1], LOCK_Z))

plate = scale_plate(Z_FREE)
bowl = (cyl(BOWL_H, BOWL_D / 2) - cyl(BOWL_H, BOWL_D / 2 - 2.5, z=2.5))          # stand-in for the bought bowl
OFF = (CX, 0, -PL_H)
pan_asm, plate_asm = pan.translate(OFF), (plate + bowl_ring.translate((0, 0, Z_FREE + F.PL_T))).translate(OFF)
bowl_asm = bowl.translate((CX, 0, -PL_H + Z_FREE + F.PL_T))


def export(m, name, rot=None):
    if rot is not None:
        m = m.rotate(rot)
    b = m.bounding_box()
    mm = m.translate((-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2])).to_mesh()
    t = trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
    t.export(f"{F.OUT}/{name}.stl")
    print(f"{name:28s} watertight={t.is_watertight} size={np.round(t.extents, 1)}")


if __name__ == "__main__":
    os.makedirs(F.OUT, exist_ok=True)
    export(plinth, "10_plinth")
    export(bottom_plate, "10b_plinth_bottom_plate")
    export(pan, "16_scale_pan")
    export(hx_cradle, "16b_hx711_cradle")                      # flat on the bed, walls up
    export(plate, "17_scale_plate", rot=(180, 0, 0))          # flat top on the bed
    # 17b / 17c bowl rings: obsolete (replaced by plate_cover.py), not exported
