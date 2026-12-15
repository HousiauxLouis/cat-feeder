"""
DIY automatic cat feeder - complete model.
Rotating pocket disc (SG90 servo) + roller thrust bearing, Scandinavian style housing.

All parts are modelled in their assembled position (global coordinates, mm),
then exported laid out for printing into out_full/.

Coordinate system: z up, +x = FRONT of the feeder (flap side), +y = right side (button).
"""
import math, os
import numpy as np
import trimesh
from manifold3d import Manifold, CrossSection, JoinType, FillRule, set_circular_segments

set_circular_segments(96)

NAME = "Lucy"           # name on the bowl ("" for none)

# ---------------- Mechanism ----------------
ROLLER_D, ROLLER_L, ROLLER_CH = 6.0, 6.0, 0.4
RACE_R, RACE_W, FACE_GAP = 62.0, 6.8, 0.8
RACE_DEPTH = (ROLLER_D - FACE_GAP) / 2

PLATE_R, PLATE_T = 80.0, 6.0
PLATE_Z = 60.0                   # underside of bottom plate (global)
COL_R = 76.0                     # radius of all fixing holes
INSERT_M3 = 4.0                  # hole for M3 heat insert
INSERT_M4 = 5.6                  # hole for M4 heat insert
CLEAR_M3, CLEAR_M4 = 3.4, 4.5

SERVO_L, SERVO_W, SERVO_OFF, SERVO_SPACING = 23.2, 12.8, 5.4, 27.5
SERVO_SCREW_D = 1.7              # M2 bolt threads directly into plastic

POCKET_R, POCKET_D, EXIT_D, POCKET_CH = 38.0, 24.0, 26.0, 1.2
DISC_R, DISC_T = 70.0, 12.0
HORN_LONG, HORN_CROSS, HORN_HUB_D = (36.0, 7.2), (24.0, 7.2), 8.5
BOSS_RECESS_D, BOSS_RECESS_DEPTH, HORN_SLOT_DEPTH = 15.0, 3.0, 8.5

TOP_T = 4.0
INLET_D = 22.0                   # slightly smaller than pocket -> all kibble lands in it
NECK_ID, NECK_OD = 24.0, 28.0
COLLAR_ID, COLLAR_H = 29.0, 10.0

Z_PLATE_TOP = PLATE_Z + PLATE_T                 # 66
Z_DISC = Z_PLATE_TOP + FACE_GAP                 # 66.8
Z_TOP = Z_DISC + DISC_T + FACE_GAP              # 79.6  underside of top plate

# ---------------- Housing ----------------
BODY = 180.0                     # outer width of base & hopper
BODY_R = 24.0                    # vertical corner radius
BASE_H, BASE_WALL, FLOOR_T = 84.0, 3.0, 3.0
HOP_H = 200.0                    # hopper height above base
HOP_WALL = 2.4
SLAT_IN = 3.6                    # core is recessed by this in the slat zone
BAND_H = 12.0
LIP_H, LIP_CLR = 5.0, 0.3
FUNNEL_BOT, FUNNEL_TOP = 14.0, 159.0     # hopper-local heights
N_RIBS = 64

LEG_H, LEG_TILT, LEG_POS = 60.0, 10.0, 62.0
OUT_W, OUT_Z0, OUT_Z1 = 40.0, 11.5, 43.5  # front outlet
HINGE_X, HINGE_Z = BODY / 2 + 3.0, 49.0
BUTTON_D, BUTTON_X, BUTTON_Z = 16.0, 55.0, 55.0


# ---------------- helpers ----------------
def rsq(size, r, sy=None):
    sy = size if sy is None else sy
    return CrossSection.square((size - 2 * r, sy - 2 * r), center=True).offset(r, JoinType.Round)


def prism(cs, z0, z1):
    return cs.extrude(z1 - z0).translate((0, 0, z0))


def cyl(h, r, r2=None, z=0.0, x=0.0, y=0.0):
    return Manifold.cylinder(h, r, r if r2 is None else r2).translate((x, y, z))


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def ring(r_in, r_out, z0, z1):
    return cyl(z1 - z0, r_out, z=z0) - cyl(z1 - z0 + 0.2, r_in, z=z0 - 0.1)


def polar(r, a):
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


race_in, race_out = RACE_R - RACE_W / 2, RACE_R + RACE_W / 2
HOLES_TOP = (45, 135, 225, 315)      # top plate columns -> M3 inserts in bottom plate
HOLES_BASE = (90, 180, 270)          # bottom plate -> M3 inserts in base posts

# =====================================================================
# Bottom plate
# =====================================================================
plate = cyl(PLATE_T, PLATE_R, z=PLATE_Z)
plate -= ring(race_in, race_out, Z_PLATE_TOP - RACE_DEPTH, Z_PLATE_TOP + 0.1)
plate -= box(-SERVO_OFF - SERVO_L / 2, -SERVO_OFF + SERVO_L / 2, -SERVO_W / 2, SERVO_W / 2,
             PLATE_Z - 1, Z_PLATE_TOP + 1)
for sx in (-SERVO_OFF - SERVO_SPACING / 2, -SERVO_OFF + SERVO_SPACING / 2):
    plate -= cyl(PLATE_T + 2, SERVO_SCREW_D / 2, z=PLATE_Z - 1, x=sx)
ex = cyl(PLATE_T + 2, EXIT_D / 2, z=PLATE_Z - 1) + cyl(1.01, EXIT_D / 2, EXIT_D / 2 + 1, z=Z_PLATE_TOP - 1)
plate -= ex.translate((POCKET_R, 0, 0))
for a in HOLES_TOP:
    plate -= cyl(PLATE_T + 2, INSERT_M3 / 2, z=PLATE_Z - 1).translate((*polar(COL_R, a), 0))
for a in HOLES_BASE:
    plate -= cyl(PLATE_T + 2, CLEAR_M3 / 2, z=PLATE_Z - 1).translate((*polar(COL_R, a), 0))

# =====================================================================
# Rotating disc (pocket at +x = over the exit hole at servo 0 deg... see guide)
# =====================================================================
disc = cyl(DISC_T, DISC_R)
disc -= ring(race_in, race_out, -0.1, RACE_DEPTH)
disc -= cyl(BOSS_RECESS_DEPTH, BOSS_RECESS_D / 2, z=-0.1)
disc -= box(-HORN_LONG[0] / 2, HORN_LONG[0] / 2, -HORN_LONG[1] / 2, HORN_LONG[1] / 2, -0.1, HORN_SLOT_DEPTH)
disc -= box(-HORN_CROSS[1] / 2, HORN_CROSS[1] / 2, -HORN_CROSS[0] / 2, HORN_CROSS[0] / 2, -0.1, HORN_SLOT_DEPTH)
disc -= cyl(HORN_SLOT_DEPTH + 0.1, HORN_HUB_D / 2, z=-0.1)
pk = cyl(DISC_T + 2, POCKET_D / 2, z=-1) + cyl(POCKET_CH + 0.01, POCKET_D / 2, POCKET_D / 2 + POCKET_CH,
                                                  z=DISC_T - POCKET_CH)
disc -= pk.translate((POCKET_R, 0, 0))
disc_asm = disc.translate((0, 0, Z_DISC))

# =====================================================================
# Rollers
# =====================================================================
c = ROLLER_CH
roller = (cyl(c, ROLLER_D / 2 - c, ROLLER_D / 2) + cyl(ROLLER_L - 2 * c, ROLLER_D / 2, z=c)
          + cyl(c, ROLLER_D / 2, ROLLER_D / 2 - c, z=ROLLER_L - c))
n = 1
while 2 * RACE_R * math.sin(math.pi / (n + 1)) >= ROLLER_D + 1.0:
    n += 1
N_ROLLERS = n
rollers_asm = None
for k in range(N_ROLLERS):
    rr = roller.translate((0, 0, -ROLLER_L / 2)).rotate((0, 90, 0))
    rr = rr.translate((RACE_R, 0, Z_PLATE_TOP - RACE_DEPTH + ROLLER_D / 2)).rotate((0, 0, 360 * k / N_ROLLERS))
    rollers_asm = rr if rollers_asm is None else rollers_asm + rr

# =====================================================================
# Top plate: inlet, anti-jam flap slits, neck collar, spacer columns
# =====================================================================
INLET = (-POCKET_R, 0.0)            # 180 deg from the exit hole
top = cyl(TOP_T, PLATE_R, z=Z_TOP)
for a in HOLES_TOP:
    x, y = polar(COL_R, a)
    top -= cyl(TOP_T + 2, CLEAR_M3 / 2, z=Z_TOP - 1, x=x, y=y)
    top -= cyl(2.6, 3.1, z=Z_TOP + TOP_T - 2.5, x=x, y=y)          # counterbore for M3 head
SPACER_H = Z_TOP - Z_PLATE_TOP
spacer = cyl(SPACER_H, 3.5) - cyl(SPACER_H + 2, CLEAR_M3 / 2, z=-1)
spacers_asm = None
for a in HOLES_TOP:
    sp = spacer.translate((*polar(COL_R, a), Z_PLATE_TOP))
    spacers_asm = sp if spacers_asm is None else spacers_asm + sp
ix, iy = INLET
zt = Z_TOP + TOP_T
top += ring(COLLAR_ID / 2, COLLAR_ID / 2 + 2.2, zt - 0.1, zt + COLLAR_H).translate((ix, iy, 0))
top -= cyl(2.01, COLLAR_ID / 2, COLLAR_ID / 2 + 2.0, z=zt + COLLAR_H - 2, x=ix, y=iy)  # lead-in
top -= cyl(TOP_T + 2, INLET_D / 2, z=Z_TOP - 1, x=ix, y=iy)
top -= cyl(1.21, INLET_D / 2 + 1.2, INLET_D / 2, z=Z_TOP - 0.01, x=ix, y=iy)       # anti-pinch chamfer
# two slits (one per rotation direction) to push a rubber strip through
off = INLET_D / 2 - 2.0
for s in (-1, 1):
    top -= box(ix - 13, ix + 13, s * off - 0.6, s * off + 0.6, Z_TOP - 1, zt + 1)

# =====================================================================
# Base (lower housing)
# =====================================================================
outer = rsq(BODY, BODY_R)
inner = rsq(BODY - 2 * BASE_WALL, BODY_R - BASE_WALL)
base = prism(outer, 0, BASE_H) - prism(inner, FLOOR_T, BASE_H + 1)

# posts carrying the bottom plate
for a in HOLES_BASE:
    x, y = polar(COL_R, a)
    base += cyl(PLATE_Z - FLOOR_T + 0.01, 5.5, z=FLOOR_T - 0.01, x=x, y=y)
    # rib to the wall
    if a == 180:
        base += box(-BODY / 2 + 1, x, -1.5, 1.5, FLOOR_T - 0.01, PLATE_Z)
    else:
        sgn = 1 if a == 90 else -1
        base += box(-1.5, 1.5, min(y, sgn * (BODY / 2 - 1)), max(y, sgn * (BODY / 2 - 1)), FLOOR_T - 0.01, PLATE_Z)
    base -= cyl(8, INSERT_M3 / 2, z=PLATE_Z - 7, x=x, y=y)

# kibble chute: solid 35 deg ramp from under the exit hole to the front outlet
CH_W = 24.0
x_in, x_out = BODY / 2 - BASE_WALL, BODY / 2
ramp_top = PLATE_Z - 3.0
ramp_cs = CrossSection([[(22.0, FLOOR_T - 0.01), (x_in + 0.5, FLOOR_T - 0.01),
                         (x_in + 0.5, OUT_Z0), (22.0, ramp_top)]])
ramp = ramp_cs.extrude(2 * CH_W).rotate((90, 0, 0)).translate((0, CH_W, 0))
base += ramp
for s in (-1, 1):
    base += box(19.6, x_in + 0.5, min(s * CH_W, s * (CH_W + 2.4)), max(s * CH_W, s * (CH_W + 2.4)),
                FLOOR_T - 0.01, PLATE_Z - 2)
base += box(19.6, 22.0, -CH_W - 2.4, CH_W + 2.4, FLOOR_T - 0.01, PLATE_Z - 2)
# front outlet
base -= box(x_in - 2, x_out + 1, -OUT_W / 2, OUT_W / 2, OUT_Z0, OUT_Z1)
# hinge lugs for the flap (with 45 deg gusset so they print without support)
for s in (-1, 1):
    y0, y1 = s * 23.6, s * 27.6
    lug = Manifold.batch_hull([box(x_out - 0.5, x_out + 6, min(y0, y1), max(y0, y1), HINGE_Z - 3, HINGE_Z + 3),
                               box(x_out - 0.5, x_out, min(y0, y1), max(y0, y1), HINGE_Z - 9.5, HINGE_Z + 3)])
    base += lug
base -= cyl(80, 0.95, z=-40).rotate((90, 0, 0)).translate((HINGE_X, 0, HINGE_Z))   # 1.75 filament pin
# side button (16 mm momentary push button) with a round boss like a knob
bx = cyl(3.0, 13.0).rotate((-90, 0, 0)).translate((BUTTON_X, BODY / 2 - 0.5, BUTTON_Z))
base += bx
base -= cyl(20, BUTTON_D / 2).rotate((-90, 0, 0)).translate((BUTTON_X, BODY / 2 - 10, BUTTON_Z))
# ---------------- ESP32-C3 cradle + USB-C port at the back ----------------
# Default board: ESP32-C3 SuperMini (22.52 x 18 mm, USB-C on a short edge).
# For a Seeed XIAO ESP32C3 use PCB_L, PCB_W, USB_OH = 21.0, 17.8, 1.5
PCB_L, PCB_W, PCB_T = 22.52, 18.0, 1.2
USB_OH = 1.0                     # how far the USB-C receptacle sticks out past the PCB
USB_H = 3.26                     # receptacle height
ESP_Y = -40.0                    # board centre line (back-left of the base)
ESP_LEDGE_Z = 17.4               # underside of the PCB
x_wall_in = -BODY / 2 + BASE_WALL                 # -87
x_usb = x_wall_in + 0.3                          # receptacle face, 0.3 mm behind the wall
x_pcb0 = x_usb + USB_OH                          # PCB edge on the USB side
x_pcb1 = x_pcb0 + PCB_L                          # back edge of the PCB
USB_Z = ESP_LEDGE_Z + PCB_T + USB_H / 2
# USB-C shaped (stadium) hole, sized so the cable's plastic overmold passes through the wall
usb_hole = CrossSection.square((12.4 - 7.0, 0.01), center=True).offset(3.5, JoinType.Round).extrude(8)
base -= usb_hole.rotate((90, 0, 0)).rotate((0, 0, 90)).translate((-BODY / 2 - 3, ESP_Y, USB_Z))
# two floor bosses with M3 inserts for the cradle
ESP_BOLT_X, ESP_BOLT_DY = x_wall_in + 9.0, 17.5
for s in (-1, 1):
    base += cyl(5.0, 4.5, z=FLOOR_T - 0.01, x=ESP_BOLT_X, y=ESP_Y + s * ESP_BOLT_DY)
    base -= cyl(6.0, INSERT_M3 / 2, z=FLOOR_T + 5.0 - 6.0, x=ESP_BOLT_X, y=ESP_Y + s * ESP_BOLT_DY)
# leg fixings: M4 bolt from inside into an M4 insert in the leg, key slot underneath
leg_corners = [(s1 * LEG_POS, s2 * LEG_POS) for s1 in (-1, 1) for s2 in (-1, 1)]
for (x, y) in leg_corners:
    base += cyl(3.0, 7.0, z=FLOOR_T - 0.01, x=x, y=y)
    base -= cyl(10, CLEAR_M4 / 2, z=-1, x=x, y=y)
    ang = math.degrees(math.atan2(y, x))
    key = box(3.6, 10.4, -1.7, 1.7, -0.1, 1.8).rotate((0, 0, ang)).translate((x, y, 0))
    base -= key

# ESP32-C3 cradle (separate part, 2 x M3 x 8 into the floor inserts) + clip (2 x M2)
CR_X0, CR_X1, CR_HW, CR_TOP = x_wall_in + 0.2, x_pcb1 + 6.0, 14.0, ESP_LEDGE_Z + 1.5
cradle = box(CR_X0, CR_X1, ESP_Y - CR_HW, ESP_Y + CR_HW, FLOOR_T, CR_TOP)
for s in (-1, 1):
    yb = ESP_Y + s * ESP_BOLT_DY
    cradle += box(ESP_BOLT_X - 5, ESP_BOLT_X + 5, min(yb, ESP_Y + s * (CR_HW - 1)), max(yb, ESP_Y + s * (CR_HW - 1)),
                  FLOOR_T, 12.0) + cyl(12.0 - FLOOR_T, 5.0, z=FLOOR_T, x=ESP_BOLT_X, y=yb)
    cradle -= cyl(5.3, 4.8, z=FLOOR_T - 0.1, x=ESP_BOLT_X, y=yb)            # fits over the floor boss
    cradle -= cyl(20, CLEAR_M3 / 2, z=0, x=ESP_BOLT_X, y=yb)
pw = PCB_W / 2 + 0.2
cradle -= box(CR_X0 - 1, x_pcb1 + 0.3, ESP_Y - pw, ESP_Y + pw, ESP_LEDGE_Z, CR_TOP + 1)     # PCB pocket
cradle -= box(x_pcb0 + 1.5, x_pcb1 - 2.0, ESP_Y - pw, ESP_Y + pw, 6.0, ESP_LEDGE_Z + 0.01)  # room for pins
cradle -= box(x_pcb0 + 4, x_pcb1 - 4, ESP_Y + pw - 0.5, ESP_Y + CR_HW + 1, 6.0, ESP_LEDGE_Z - 1.5)  # wire exit
CLIP_X = x_pcb1 + 2.0
for s in (-1, 1):
    cradle -= cyl(8.0, SERVO_SCREW_D / 2, z=CR_TOP - 7.9, x=CLIP_X, y=ESP_Y + s * 11.8)
clip = box(x_pcb1 - 1.8, x_pcb1 + 5.0, ESP_Y - CR_HW, ESP_Y + CR_HW, CR_TOP, CR_TOP + 3.0)
for s in (-1, 1):
    clip += box(x_pcb1 - 1.8, x_pcb1 - 0.2, ESP_Y + s * 8.2 - 0.8, ESP_Y + s * 8.2 + 0.8,
                ESP_LEDGE_Z + PCB_T - 0.1, CR_TOP + 0.01)                   # presses the PCB corners
    clip -= cyl(10, 1.2, z=CR_TOP - 1, x=CLIP_X, y=ESP_Y + s * 11.8)
# =====================================================================
# Hopper core (dark), funnel + neck, lip into the base
# =====================================================================
Z0 = BASE_H                              # hopper-local 0 -> global
core_out_band = rsq(BODY, BODY_R)
core_out_slat = rsq(BODY - 2 * SLAT_IN, BODY_R - SLAT_IN)
core_in = rsq(BODY - 2 * SLAT_IN - 2 * HOP_WALL, BODY_R - SLAT_IN - HOP_WALL)       # 168
band_in = rsq(BODY - 2 * BASE_WALL - 2 * LIP_CLR - 2 * 3.2, BODY_R - 6)            # 170.2
lip_out = rsq(BODY - 2 * BASE_WALL - 2 * LIP_CLR, BODY_R - BASE_WALL)              # 173.4
IN168 = BODY - 2 * SLAT_IN - 2 * HOP_WALL

core = prism(lip_out, -LIP_H, 0.01) + prism(core_out_band, 0, BAND_H)
core += Manifold.batch_hull([prism(core_out_band, BAND_H - 0.01, BAND_H),
                             prism(core_out_slat, BAND_H + SLAT_IN, BAND_H + SLAT_IN + 0.01)])
core += prism(core_out_slat, BAND_H, HOP_H)
hollow = prism(band_in, -LIP_H - 1, BAND_H) + Manifold.batch_hull(
    [prism(band_in, BAND_H - 0.01, BAND_H), prism(core_in, BAND_H + 2.2, BAND_H + 2.21)]) \
    + prism(core_in, BAND_H + 2.2, HOP_H + 1)
core -= hollow

nx, ny = INLET
kibble = Manifold.batch_hull([prism(core_in, FUNNEL_TOP, FUNNEL_TOP + 0.01),
                              cyl(0.01, NECK_ID / 2, z=FUNNEL_BOT, x=nx, y=ny)])
kibble += prism(core_in, FUNNEL_TOP, HOP_H + 1)
funnel = (kibble.translate((0, 0, -3.0)) ^ prism(core_in, FUNNEL_BOT - 3.5, FUNNEL_TOP + 0.5)) - kibble
neck_bot = (Z_TOP + TOP_T + 1.2) - Z0
neck = cyl(FUNNEL_BOT + 1 - neck_bot, NECK_OD / 2, z=neck_bot, x=nx, y=ny)
bore = cyl(FUNNEL_BOT + 2 - neck_bot, NECK_ID / 2, z=neck_bot - 1, x=nx, y=ny)
hopper = (core + funnel + neck) - bore - kibble.translate((0, 0, 0.001))
hopper_asm = hopper.translate((0, 0, Z0))

# =====================================================================
# Slat sleeve (wood colour) slides over the core from the top
# =====================================================================
SLV_IN = BODY - 2 * SLAT_IN + 2 * LIP_CLR           # 173.4
SLV_SKIN = 1.2
SLV_Z0 = BAND_H + SLAT_IN - (SLV_IN - (BODY - 2 * SLAT_IN)) / 2 + 0.1   # rests on the chamfer
skin_out = SLV_IN + 2 * SLV_SKIN
skin_r = BODY_R - SLAT_IN + LIP_CLR + SLV_SKIN
sleeve = prism(rsq(skin_out, skin_r), SLV_Z0, HOP_H) - prism(rsq(SLV_IN, skin_r - SLV_SKIN), SLV_Z0 - 1, HOP_H + 1)
# ribs evenly along the rounded-square perimeter
half, straight = skin_out / 2, skin_out - 2 * skin_r
per = 4 * straight + 2 * math.pi * skin_r
RIB_T, RIB_OFF = 3.6, 1.2
rib_cs = CrossSection.square((0.6, 1.6), center=True).offset(1.5, JoinType.Round)   # 3.6 (normal) x 4.6
rib = prism(rib_cs, SLV_Z0, HOP_H)
ribs = []
for i in range(N_RIBS):
    s = (i + 0.5) * per / N_RIBS
    # walk: 4 sides, each = straight + quarter arc, starting at +x side middle going ccw
    s = (s + straight / 2) % per
    seg = straight + math.pi * skin_r / 2
    side, t = int(s // seg), s % seg
    if t < straight:
        u = -straight / 2 + t
        px, py, ang = half + RIB_OFF, u, 0.0
    else:
        th = (t - straight) / skin_r
        cx, cy = half - skin_r, straight / 2
        px, py, ang = cx + (skin_r + RIB_OFF) * math.cos(th), cy + (skin_r + RIB_OFF) * math.sin(th), math.degrees(th)
    rot = 90 * side
    X = px * math.cos(math.radians(rot)) - py * math.sin(math.radians(rot))
    Y = px * math.sin(math.radians(rot)) + py * math.cos(math.radians(rot))
    ribs.append(rib.rotate((0, 0, ang + rot)).translate((X, Y, 0)))
sleeve = sleeve + Manifold.batch_boolean(ribs, __import__('manifold3d').OpType.Add)
sleeve_asm = sleeve.translate((0, 0, Z0))

# =====================================================================
# Lid
# =====================================================================
RIB_OUT = skin_out + 2 * (RIB_OFF + RIB_T / 2)
lid_in = rsq(RIB_OUT + 0.8, skin_r + 3.4)
lid_out = rsq(RIB_OUT + 0.8 + 5.6, skin_r + 6.2)
lid = prism(lid_out, HOP_H - 12, HOP_H + 3) - prism(lid_in, HOP_H - 13, HOP_H)
lid += prism(rsq(IN168 - 0.8, BODY_R - SLAT_IN - HOP_WALL - 0.4), HOP_H - 8, HOP_H + 0.01) \
    - prism(rsq(IN168 - 6, BODY_R - 9), HOP_H - 9, HOP_H + 0.02)
lid_asm = lid.translate((0, 0, Z0))

# =====================================================================
# Legs (wood colour) - M4 insert in the top, anti-rotation key
# =====================================================================
fr = cyl(90, 7.0, 11.0, z=-90).rotate((0, -LEG_TILT, 0))         # top at origin, foot goes to +x
leg = fr ^ box(-40, 40, -40, 40, -LEG_H, 0)
leg -= cyl(9.0, INSERT_M4 / 2, z=-9.0)
leg += box(4.0, 10.0, -1.5, 1.5, -0.01, 1.5)
legs_asm = None
for (x, y) in leg_corners:
    L = leg.rotate((0, 0, math.degrees(math.atan2(y, x)))).translate((x, y, 0))
    legs_asm = L if legs_asm is None else legs_asm + L

# =====================================================================
# Front flap (wood colour), hinge pin = 1.75 mm filament
# =====================================================================
FL_W = 2 * 23.0
flap = box(x_out + 0.4, x_out + 2.4, -FL_W / 2, FL_W / 2, OUT_Z0 - 4, HINGE_Z)
flap += cyl(FL_W, 2.4, z=-FL_W / 2).rotate((90, 0, 0)).translate((HINGE_X, 0, HINGE_Z))
flap -= cyl(FL_W + 2, 1.1, z=-FL_W / 2 - 1).rotate((90, 0, 0)).translate((HINGE_X, 0, HINGE_Z))
flap += box(x_out + 2.3, x_out + 6.0, -8, 8, OUT_Z0 - 4, OUT_Z0 - 1.5)   # little lip to lift it

# =====================================================================
# Bowl + name letters
# =====================================================================
BW, BD, BH, BWALL, BR = 150.0, 100.0, 34.0, 3.5, 20.0   # long side goes front-back, between the legs
bowl = prism(rsq(BW, BR, BD), 0, BH) - prism(rsq(BW - 2 * BWALL, BR - BWALL, BD - 2 * BWALL), 3.0, BH + 1)
PEG_POS = [(sx * 60.0, sy * 32.0) for sx in (-1, 1) for sy in (-1, 1)]   # locating pegs bowl <-> scale plate
for (px, py) in PEG_POS:
    bowl -= cyl(2.1, 2.1, z=-0.1, x=px, y=py)
letters = None
if NAME:
    from matplotlib.textpath import TextPath
    from matplotlib.font_manager import FontProperties
    tp = TextPath((0, 0), NAME, size=15, prop=FontProperties(family="DejaVu Sans", weight="bold"))
    polys = [p for p in tp.to_polygons() if len(p) > 2]
    txt = CrossSection([[tuple(pt) for pt in p] for p in polys], FillRule.EvenOdd)
    x0, y0, x1, y1 = txt.bounds()
    txt = txt.translate((-(x0 + x1) / 2, -(y0 + y1) / 2))
    recess = txt.offset(0.15, JoinType.Round).extrude(1.4)
    # face = the short +x end of the bowl (faces you, away from the feeder)
    rec3 = recess.rotate((90, 0, 0)).rotate((0, 0, 90)).translate((BW / 2 - 1.2, 0, BH / 2))
    bowl -= rec3
    letters = txt.extrude(2.0)                    # 1.2 mm in the recess + 0.8 mm proud

# =====================================================================
# Spring scale under the bowl ("socle-balance")
# Local coords: origin = centre of the scale, z = 0 on the floor, +x = away from the feeder.
# Plate rides on 4 springs (9.5 x 19). Enough kibble -> plate goes down -> a tab under the
# plate pushes the roller of a lying micro-switch (KW12 type 19.8 x 10.2 x 6.4) -> switch ON.
# Bowl too light -> springs lift the plate -> switch OFF -> the ESP32 dispenses.
# =====================================================================
SPRING_OD, SPRING_L = 9.5, 19.0
SC_L, SC_W, SC_R, SC_WALL, SC_FLOOR, SC_RIM = 164.0, 114.0, 27.0, 3.0, 2.5, 16.0
PL_L, PL_W, PL_R, PL_T = 156.0, 106.0, 23.0, 4.0
SPRINGS = [(sx * 62.0, sy * 37.0) for sx in (-1, 1) for sy in (-1, 1)]
STOPS = [(-70.0, 0.0), (70.0, 0.0)]
SEAT_Z = 1.0                     # spring rests 1.5 mm into the floor
Z_FREE = SEAT_Z + SPRING_L - 1.0  # plate underside with the springs relaxed (19)
Z_TRIG = 16.0                    # plate underside where the switch clicks (3 mm of spring travel)
Z_STOP = 14.0                    # default lowest position (set with the 2 M4 stop bolts)
# micro-switch (lying flat, lever edge facing +y)
SW_L, SW_H, SW_T = 19.8, 10.2, 6.4
SW_X0, SW_Y1 = -10.0, 0.0        # body from x = -10, lever edge at y = 0
SW_HOLES = [(SW_X0 + 5.15, SW_Y1 - SW_H + 2.9), (SW_X0 + 5.15 + 9.5, SW_Y1 - SW_H + 2.9)]
PAD_Z = SC_FLOOR + 2.0           # top of the switch pad (4.5)
ROLL_X = SW_X0 + 19.65           # roller centre along x
ROLL_FP_Y = SW_Y1 + 5.3          # outer edge of the roller at rest (free position)
ROLL_TOP = PAD_Z + SW_T / 2 + 3.7 / 2
PUSH = 2.0                       # how far the tab pushes the roller when fully down
TAB_FACE_Y = ROLL_FP_Y - PUSH
TAB_LEN = Z_TRIG - (ROLL_TOP - 0.5 - 1.2)   # chamfer reaches ~1.2 mm of roller travel at Z_TRIG

# ---- scale base ----
sc_out = rsq(SC_L, SC_R, SC_W)
sc_in = rsq(SC_L - 2 * SC_WALL, SC_R - SC_WALL, SC_W - 2 * SC_WALL)
sbase = prism(sc_out, 0, SC_RIM) - prism(sc_in, SC_FLOOR, SC_RIM + 1)
for (x, y) in SPRINGS:
    sbase -= cyl(SC_FLOOR, SPRING_OD / 2 + 0.45, z=SEAT_Z, x=x, y=y)          # spring seat
    sbase += cyl(5.0, 3.0, 2.8, z=SEAT_Z - 0.01, x=x, y=y)                    # centring pin inside the spring
# switch pad with slots (adjust the switch +-1.5 mm along the lever travel) and nut channels below
sbase += box(SW_X0 - 3, SW_X0 + SW_L + 1, SW_Y1 - SW_H - 3, SW_Y1 + 0.5, SC_FLOOR - 0.01, PAD_Z)
for (hx, hy) in SW_HOLES:
    sbase -= box(hx - 1.2, hx + 1.2, hy - 1.5 - 1.2, hy + 1.5 + 1.2, -1, PAD_Z + 1)
    sbase -= box(hx - 2.15, hx + 2.15, hy - 1.5 - 2.5, hy + 1.5 + 2.5, -0.1, 1.9)   # M2 nut, can't turn
# wire exit in the back wall (towards the feeder)
sbase -= cyl(20, 3.0, z=-10).rotate((0, 90, 0)).translate((-SC_L / 2 - 5, 30.0, 9.0))


def scale_plate(zu):
    """Plate with its underside at height zu (scale coords)."""
    p = prism(rsq(PL_L, PL_R, PL_W), zu, zu + PL_T)
    for (x, y) in SPRINGS:
        p += cyl(3.0, 7.2, z=zu - 3.0, x=x, y=y)
        p -= cyl(4.0, SPRING_OD / 2 + 0.45, z=zu - 3.01, x=x, y=y)             # spring cup
    for (x, y) in STOPS:
        p += cyl(6.6, 5.5, z=zu - 6.6, x=x, y=y)
        p -= cyl(8.3, INSERT_M4 / 2, z=zu - 6.61, x=x, y=y)                     # M4 insert (stop bolt)
    for (px, py) in PEG_POS:
        p -= cyl(2.1, 2.1, z=zu + PL_T - 2.0, x=px, y=py)
    # actuating tab with a 45 deg chamfer: pushes the roller, then holds it with its flat face
    zb = zu - TAB_LEN
    tab_cs = CrossSection([[(TAB_FACE_Y + 2.5, 0.0), (TAB_FACE_Y + 4.0, 0.0), (TAB_FACE_Y + 4.0, TAB_LEN + 0.01),
                            (TAB_FACE_Y, TAB_LEN + 0.01), (TAB_FACE_Y, 2.5)]])
    tab = tab_cs.extrude(6.0).rotate((90, 0, 0)).rotate((0, 0, 90)).translate((ROLL_X - 3.0, 0, zb))
    # (after the two rotations: section x -> y, section y -> z, extrusion -> +x)
    p += tab
    # rib stiffening the tab
    p += box(ROLL_X - 3.0, ROLL_X + 3.0, TAB_FACE_Y + 4.0 - 0.01, TAB_FACE_Y + 8.0, zu - 4.0, zu + 0.01)
    return p


splate = scale_plate(Z_FREE)
pegs = cyl(3.6, 1.85)
shims = [box(0, SW_L + 4, 0, SW_H + 3.5, 0, t) for t in (0.5, 1.0, 1.5, 2.0)]
for i, t in enumerate((0.5, 1.0, 1.5, 2.0)):
    sh = shims[i]
    for (hx, hy) in SW_HOLES:
        sh -= box(hx - SW_X0 + 2 - 1.2, hx - SW_X0 + 2 + 1.2, hy - (SW_Y1 - SW_H - 3) - 1.5 - 1.2,
                  hy - (SW_Y1 - SW_H - 3) + 1.5 + 1.2, -1, 3)
    shims[i] = sh

# where the scale stands in the full assembly: back end under the feeder, between the front legs
SC_POS = (BODY / 2 - 16.0 + SC_L / 2, 0.0)      # scale centre x = 156
SC_WIRE_HOLE = (75.0, 40.0)                       # hole in the feeder floor for the switch wire
base -= cyl(10, 3.5, z=-1, x=SC_WIRE_HOLE[0], y=SC_WIRE_HOLE[1])

# ---- join the scale to the feeder: two collars around the front leg feet ----
# The collars grip the bottom of the front legs; the feet still stand on the floor, so nothing is
# raised. The hole is swept vertically so the feeder can simply be lowered into the collars.
COLLAR_H, COLLAR_R, COLLAR_SWEEP = 10.0, 12.5, 14.0
sx0, sy0 = SC_POS
foot_off = LEG_H * math.tan(math.radians(LEG_TILT))
leg_clr = (cyl(90, 7.3, 11.3, z=-90).rotate((0, -LEG_TILT, 0))
           ^ box(-40, 40, -40, 40, -LEG_H - 1, -LEG_H + 25))
for (x, y) in leg_corners:
    if x < 0:
        continue
    ang = math.degrees(math.atan2(y, x))
    lc = leg_clr.rotate((0, 0, ang)).translate((x - sx0, y - sy0, LEG_H))   # scale coordinates
    hole = Manifold.batch_hull([lc, lc.translate((0, 0, COLLAR_SWEEP))])
    fx = x + foot_off * math.cos(math.radians(ang)) - sx0
    fy = y + foot_off * math.sin(math.radians(ang)) - sy0
    sgn = 1 if y > 0 else -1
    bridge_y0 = sgn * (SC_W / 2 - 22)
    ear = Manifold.batch_hull([cyl(COLLAR_H, COLLAR_R, x=fx, y=fy),
                               box(-SC_L / 2, -SC_L / 2 + 30, min(bridge_y0, sgn * SC_W / 2),
                                   max(bridge_y0, sgn * SC_W / 2), 0, COLLAR_H)])
    ear -= prism(sc_in, SC_FLOOR, 50)          # never enters the scale cavity (springs, plate)
    sbase = (sbase + ear) - hole

# ---- hidden cable path: switch -> tunnel in a collar arm -> channel inside the front leg ->
#      hole in the feeder floor beside the leg bolt -> ESP32 cradle
WIRE_R = 1.6                     # 3.2 mm channel: a thin 2-wire cable or two loose 26 AWG wires
WIRE_Z = 5.5                     # height of the side exit above the floor
CH_TOP = (-6.0, 0.0)             # where the channel leaves the top of the leg (leg-local, clear of insert & key)
T_s = (-SC_L / 2 + 14.0, SC_W / 2 - 12.0)          # tunnel end inside the scale (scale coords, +y side)
j_off = foot_off * (LEG_H - WIRE_Z) / LEG_H         # axis offset of the junction from the leg top centre
jr = (LEG_POS + j_off * math.cos(math.radians(45)), LEG_POS + j_off * math.sin(math.radians(45)))  # +y front leg
theta_g = math.degrees(math.atan2(T_s[1] + sy0 - jr[1], T_s[0] + sx0 - jr[0]))
EXIT_DEG = theta_g - 45.0                           # local exit angle (mirrored on the other front leg)
junction = (j_off, 0.0, -LEG_H + WIRE_Z)
channel = Manifold.batch_hull([cyl(3.0, WIRE_R, z=-1.5, x=CH_TOP[0], y=CH_TOP[1]),
                               Manifold.sphere(WIRE_R).translate(junction)])
for e in (EXIT_DEG, -EXIT_DEG):
    channel += cyl(14.0, WIRE_R).rotate((0, 90, 0)).rotate((0, 0, e)).translate(junction)
leg -= channel
legs_asm = None
for (x, y) in leg_corners:
    Lg = leg.rotate((0, 0, math.degrees(math.atan2(y, x)))).translate((x, y, 0))
    legs_asm = Lg if legs_asm is None else legs_asm + Lg
# tunnels through the collar arms into the scale, and holes in the feeder floor above the channels
for sgn in (1, -1):
    js = (jr[0] - sx0, sgn * jr[1] - sy0, WIRE_Z)
    te = (T_s[0], sgn * T_s[1], WIRE_Z)
    sbase -= Manifold.batch_hull([Manifold.sphere(1.9).translate(js), Manifold.sphere(1.9).translate(te)])
    ang = 45.0 * sgn
    hx = LEG_POS + CH_TOP[0] * math.cos(math.radians(ang)) - CH_TOP[1] * math.sin(math.radians(ang))
    hy = sgn * LEG_POS + CH_TOP[0] * math.sin(math.radians(ang)) + CH_TOP[1] * math.cos(math.radians(ang))
    base -= cyl(12, 2.0, z=-1, x=hx, y=hy)

# =====================================================================
# Export
# =====================================================================
OUT = "out_full"


def export(m, name, flip=False, rot=None):
    if rot is not None:
        m = m.rotate(rot)
    elif flip:
        m = m.rotate((180, 0, 0))
    b = m.bounding_box()
    m = m.translate((-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2]))
    mesh = m.to_mesh()
    tm = trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False)
    tm.export(f"{OUT}/{name}.stl")
    print(f"{name:22s} watertight={tm.is_watertight}  size={np.round(tm.extents, 1)}")
    return tm


def lay_out(parts, pitch):
    cols = math.ceil(math.sqrt(len(parts)))
    acc = None
    for i, p in enumerate(parts):
        p = p.translate(((i % cols) * pitch, (i // cols) * pitch, 0))
        acc = p if acc is None else acc + p
    return acc


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    export(base, "01_base")
    export(plate, "02_bottom_plate")
    export(disc, "03_rotating_disc", flip=True)
    export(lay_out([roller] * N_ROLLERS, ROLLER_D + 3), "04_rollers_x%d" % N_ROLLERS)
    export(top, "05_top_plate")
    export(lay_out([spacer] * 4, 12), "05b_spacers_x4")
    export(hopper, "06_hopper", flip=True)
    export(sleeve, "07_slat_sleeve")
    export(lid, "08_lid", flip=True)
    export(lay_out([leg] * 4, 45), "09_legs_x4")
    export(flap, "10_flap", rot=(0, -90, 0))
    export(bowl, "11_bowl")
    if letters is not None:
        export(letters, "12_name_letters")
    export(cradle, "13_esp32c3_cradle")
    export(clip, "14_esp32c3_clip", flip=True)
    export(sbase, "15_scale_base")
    export(splate, "16_scale_plate", flip=True)
    export(lay_out([pegs] * 4, 8), "17_bowl_pegs_x4")
    export(lay_out(shims, 30), "18_switch_shims_0.5-1-1.5-2mm")
    print("rollers:", N_ROLLERS)
