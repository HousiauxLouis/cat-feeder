"""
DIY automatic cat feeder - v2 with the tilting-shelf dispenser.
The shelf module (shelf_module.py, tested on its own) stands on the base floor; the hopper funnel
ends in a spigot that drops into the module duct, and its front wall is the lip over the shelf.

All parts are modelled in their assembled position (global coordinates, mm),
then exported laid out for printing into out_v2/.

Coordinate system: z up, +x = FRONT of the feeder (flap side), +y = right side (button, servo).
"""
import math, os
import numpy as np
import trimesh
from manifold3d import Manifold, CrossSection, JoinType, FillRule, set_circular_segments

set_circular_segments(96)

NAME = "Lucy"           # name on the bowl ("" for none)

import shelf_module as SM          # dispenser module, same coordinates as the base
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "pcb"))
import make_pcb as P               # DIY PCB (LOLIN32 Lite): the base gets its standoffs and the USB-C tunnel

INSERT_M3 = 4.0                  # hole for M3 heat insert
INSERT_M4 = 5.6                  # hole for M4 heat insert
CLEAR_M3, CLEAR_M4 = 3.4, 4.5
SERVO_SCREW_D = 1.7              # M2 screw hole (threads into plastic)

# ---------------- Housing ----------------
BODY = 180.0                     # outer width of base & hopper
BODY_R = 24.0                    # vertical corner radius
BASE_H, BASE_WALL, FLOOR_T = 84.0, 3.0, 3.0
HOP_H = 226.0                    # hopper height above base (build 2: +26 mm so it holds 1 kg of light kibble, 300 g/L)
HOP_WALL = 2.4
SLAT_IN = 3.6                    # core is recessed by this in the slat zone
BAND_H = 12.0
LIP_H, LIP_CLR = 5.0, 0.3
FUNNEL_BOT, FUNNEL_TOP = 14.0, 159.0     # hopper-local heights
N_RIBS = 64

LEG_H, LEG_TILT, LEG_POS = 60.0, 10.0, 62.0
OUT_W, OUT_Z1 = SM.W + 1.0, 43.5  # front outlet: full width of the shelf module chute (56 + 1)
FLAP_Z0 = 1.0                    # bottom edge of the flap
HINGE_X, HINGE_Z = BODY / 2 + 3.0, 49.0
BUTTON_D, BUTTON_X, BUTTON_Z = 22.4, 45.0, 45.0   # 22 mm metal push button (panel max 5 mm)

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

# =====================================================================
# Base (lower housing)
# =====================================================================
outer = rsq(BODY, BODY_R)
inner = rsq(BODY - 2 * BASE_WALL, BODY_R - BASE_WALL)
base = prism(outer, 0, BASE_H) - prism(inner, FLOOR_T, BASE_H + 1)

x_in, x_out = BODY / 2 - BASE_WALL, BODY / 2
assert abs(SM.OUT[0] - x_in) < 1e-6          # the module chute ends at the inner face of the front wall

# ---------------- shelf module on the floor: 4 x M3 x 8 from BELOW through the floor into inserts in the ears ----------------
for (mx, my) in SM.MOUNT:
    base -= cyl(10, CLEAR_M3 / 2, z=-1, x=mx, y=my)
    base -= cyl(1.6, 3.2, z=-0.1, x=mx, y=my)            # the screw head sinks 1.5 mm into the floor underside

# front outlet: the module chute (45 deg, ends at x_in, z = SM.OUT[1]) continues through the wall
def _cz(x):
    return SM.OUT[1] - (x - SM.OUT[0])
outlet = CrossSection([[(x_in - 2, _cz(x_in - 2)), (x_out + 1, _cz(x_out + 1)), (x_out + 1, OUT_Z1), (x_in - 2, OUT_Z1)]])
base -= outlet.extrude(OUT_W).rotate((90, 0, 0)).translate((0, OUT_W / 2, 0))
# build 2: NO flap -> no hinge lugs and no pin hole on the base (set FLAP = True to bring them back)
FLAP = False
if FLAP:
    # hinge lugs for the flap (with 45 deg gusset so they print without support)
    for s in (-1, 1):
        y0, y1 = s * (OUT_W / 2 + 3.6), s * (OUT_W / 2 + 7.6)
        lug = Manifold.batch_hull([box(x_out - 0.5, x_out + 6, min(y0, y1), max(y0, y1), HINGE_Z - 3, HINGE_Z + 3),
                                   box(x_out - 0.5, x_out, min(y0, y1), max(y0, y1), HINGE_Z - 9.5, HINGE_Z + 3)])
        base += lug
    base -= cyl(80, 0.95, z=-40).rotate((90, 0, 0)).translate((HINGE_X, 0, HINGE_Z))   # 1.75 filament pin
# side button: 22 mm metal push button in the plain 3 mm wall (its own head is the "knob";
# no boss, the button accepts a panel of 5 mm max and needs room for its nut inside)
base -= cyl(20, BUTTON_D / 2).rotate((-90, 0, 0)).translate((BUTTON_X, BODY / 2 - 10, BUTTON_Z))
# button adapter (19): Louis' button is a 19 mm one (body 19, head 21.75: it slips through the 22.4 hole). A collar fills
# the hole and gives the head a seat outside; the button's nut clamps collar flange + wall (1.6 + 3 = 4.6 <= 5 mm panel).
BTN_BODY_D, BTN_HEAD_D = 19.0, 21.75             # measured by Louis
BA_HOLE_D = BTN_BODY_D + 0.4                      # body hole
BA_SPIG_D = BUTTON_D - 0.3                        # sleeve in the wall hole (0.15 per side)
BA_SPIG_L = BASE_WALL - 0.4                       # stays inside the wall: the nut bears on the wall, not on the sleeve
BA_FL_D, BA_FL_T, BA_CH = 28.0, 1.6, 0.6          # outside flange (head 21.75 seats on it), chamfered edge
btn_adapter_local = (cyl(BA_SPIG_L + 0.01, BA_SPIG_D / 2, z=-BA_SPIG_L) + cyl(BA_FL_T - BA_CH, BA_FL_D / 2)
                     + cyl(BA_CH, BA_FL_D / 2, BA_FL_D / 2 - BA_CH, z=BA_FL_T - BA_CH)) - cyl(20, BA_HOLE_D / 2, z=-10)
assert BA_FL_T + BASE_WALL <= 5.0 and BA_FL_D / 2 - BA_CH > BTN_HEAD_D / 2 + 1.5 and BA_SPIG_D / 2 - BA_HOLE_D / 2 >= 1.2
btn_adapter = btn_adapter_local.rotate((-90, 0, 0)).translate((BUTTON_X, BODY / 2, BUTTON_Z))   # local +z -> +y (outward)
# ---------------- DIY PCB with the LOLIN32 Lite (pcb/make_pcb.py) on 4 standoffs, USB-C through the back wall ----------------
# The board lies flat on the left side of the base (y < -32), USB end against the back wall. The LOLIN32's JST
# socket is removed (battery wires soldered to its pads), so the module can reach the wall: it sticks out 1.6 mm past
# the plates (P.MOD_OH) into a pocket in the wall, which leaves a 1.0-1.5 mm skin; the hole in that skin is only
# USB-C plug sized. Install: set the board on its standoffs 2 mm from the wall, slide it back (slotted holes), screw.
x_wall_in = -BODY / 2 + BASE_WALL                 # -87
PCB_GAP = 0.3                                     # plates' USB edge to the inside face of the back wall
PCB_X_TOP = x_wall_in + PCB_GAP                   # -86.7
PCB_Y_MAX = -32.4                                 # plates' +y edge: 2 mm from the shelf-module housing (y -30.4)
PCB_YC = PCB_Y_MAX - P.W / 2                      # board centre line
PCB_Z = 15.0                                      # underside of the PCB (cover plate); header pins stick out 2.4 below it
Z_MALE_OUT = PCB_Z + P.BASE_T + P.FEMALE_T        # top of the male plate
Z_MOD = Z_MALE_OUT + P.HDR_PLASTIC                # underside of the LOLIN32
USB_Z = Z_MOD + P.MOD_PCB_T + P.USB_H / 2


def b2f(xb, yb):
    """PCB coordinates (cover-side view, make_pcb.py) -> feeder floor plan."""
    return (PCB_X_TOP + (P.H - yb), PCB_YC + P.W / 2 - xb)


# the plates' corner cut must follow the base's inner corner (r BODY_R - BASE_WALL around (-66, -66))
_cc = b2f(*P.CORNER_C)
assert abs(_cc[0] - (-BODY / 2 + BODY_R)) < 0.15 and abs(_cc[1] - (-BODY / 2 + BODY_R)) < 0.15, _cc
assert P.CORNER_R <= BODY_R - BASE_WALL - 0.5
USB_Y = b2f(P.USB_X, P.H)[1]
MOD_X_EDGE = PCB_X_TOP - P.MOD_OH                 # module's USB edge (-88.3)
MOD_Y0, MOD_Y1 = sorted((b2f(P.cx - P.MOD_W / 2, 0)[1], b2f(P.cx + P.MOD_W / 2, 0)[1]))
pcb_mounts = [b2f(x, y) for x, y in P.MOUNT]
for (x, y) in pcb_mounts:                          # standoffs with M3 heat inserts
    base += cyl(PCB_Z - FLOOR_T + 0.01, 4.0, z=FLOOR_T - 0.01, x=x, y=y)
    base -= cyl(6.0, INSERT_M3 / 2, z=PCB_Z - 6.0 + 0.01, x=x, y=y)
pcb_supports = [b2f(x, y) for x, y in P.SUPPORT]
for (x, y) in pcb_supports:                        # 4th support under the board, no screw (presses on the cover plate)
    base += cyl(PCB_Z - FLOOR_T + 0.01, P.SUPPORT_R, z=FLOOR_T - 0.01, x=x, y=y)
# pocket in the back wall for the module edge (skin >= 0.95) and, 0.5 mm deeper, the USB-C receptacle; then a
# plug-sized hole through what is left in front of the receptacle
POCKET_X = MOD_X_EDGE - 0.2                       # -88.5: pocket bottom (skin = outer wall .. here)
USB_RW, USB_RH = 8.94, 3.26                       # USB-C receptacle
USB_HOLE_W, USB_HOLE_H = 10.0, 3.6                # plug shell is 8.4 x 2.6 (0.8 mm margin per side in width)
PCB_STACK_UP = 1.2                                # the real plates don't close fully (solder blobs): the module, and so the USB-C,
                                                  # can sit up to this much higher; pocket and hole are that much taller
_pk = box(POCKET_X, x_wall_in + 6.0, MOD_Y0 - 0.4, MOD_Y1 + 0.4, Z_MOD - 0.3, Z_MOD + P.MOD_PCB_T + 0.3 + PCB_STACK_UP)
_pk += box(MOD_X_EDGE - P.USB_OH - 0.2, x_wall_in + 6.0, USB_Y - USB_RW / 2 - 0.5, USB_Y + USB_RW / 2 + 0.5, Z_MOD + P.MOD_PCB_T - 0.1, Z_MOD + P.MOD_PCB_T + USB_RH + 0.4 + PCB_STACK_UP)
base -= _pk
usb_hole = CrossSection.square((USB_HOLE_W - USB_HOLE_H, 0.01), center=True).offset(USB_HOLE_H / 2, JoinType.Round).extrude(POCKET_X + BODY / 2 + 3.01)
usb_hole = usb_hole.rotate((90, 0, 0)).rotate((0, 0, 90)).translate((-BODY / 2 - 3, USB_Y, USB_Z))
base -= Manifold.batch_hull([usb_hole, usb_hole.translate((0, 0, PCB_STACK_UP))])   # slot: nominal .. +PCB_STACK_UP
# thinnest skin left in front of the pocket (outer wall follows the corner radius BODY_R)
def _outer_x(y):
    c = -BODY / 2 + BODY_R
    return -BODY / 2 if y >= c else c - math.sqrt(max(BODY_R ** 2 - (y - c) ** 2, 0))
POCKET_SKIN = min(POCKET_X - _outer_x(y) for y in (MOD_Y0 - 0.4, MOD_Y1 + 0.4))
assert POCKET_SKIN >= 0.95, POCKET_SKIN
# kept for the obsolete ESP32-C3 cradle below (build 1)
PCB_L, PCB_W, PCB_T, USB_OH, USB_H, ESP_Y, ESP_LEDGE_Z = 20.52, 18.0, 1.2, 1.0, 3.26, -40.0, 17.4
x_usb = x_wall_in + 0.3
x_pcb0 = x_usb + USB_OH
x_pcb1 = x_pcb0 + PCB_L
ESP_BOLT_X, ESP_BOLT_DY = x_wall_in + 9.0, 17.5

# ---------------- 18650 holder: on the floor behind the shelf module, between two rails ----------------
# Holder 77 x 21 mm assumed (single cell). Fixed by one M2 screw through the hole in the middle of the holder into
# an M2 heat insert in the floor (floor 3 mm: the insert goes through it, pressed in from the top).
BAT_X, BAT_Y0, BAT_Y1, BAT_W = -50.0, -23.0, 54.0, 21.6
for s in (-1, 1):
    xr = BAT_X + s * (BAT_W / 2 + 0.8)
    base += box(xr - 0.8, xr + 0.8, -6.0, 44.0, FLOOR_T - 0.01, FLOOR_T + 6.0)
INSERT_M2 = 3.2                                    # hole for an M2 heat insert (M2 x 3, OD ~3.5)
BAT_SCREW = (BAT_X, (BAT_Y0 + BAT_Y1) / 2)         # middle of the holder
base -= cyl(FLOOR_T + 2, INSERT_M2 / 2, z=-1, x=BAT_SCREW[0], y=BAT_SCREW[1])
holder_18650 = box(BAT_X - 10.5, BAT_X + 10.5, BAT_Y0, BAT_Y1, FLOOR_T, FLOOR_T + 20.0)     # stand-in for checks

# ---------------- floor slot for the scale wires (plinth -> base), in front of the PCB ----------------
SCALE_SLOT = (12.0, -68.0, 14.0, 7.0)              # centre x, y, length (x), width: a 4-pin Dupont/JST plug passes
_sx, _sy, _sl, _sw = SCALE_SLOT
base -= Manifold.batch_hull([cyl(FLOOR_T + 2, _sw / 2, z=-1, x=_sx - (_sl - _sw) / 2, y=_sy),
                             cyl(FLOOR_T + 2, _sw / 2, z=-1, x=_sx + (_sl - _sw) / 2, y=_sy)])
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
# rounded recess under the USB-C port: the plug's plastic overmold (up to about 13 x 9 mm) reaches the
# receptacle face without hitting the end of the cradle. Goes right through the front wall of the cradle (up to
# the pin cavity); the PCB still rests on the two side strips of that ledge
USB_RECESS_R, USB_RECESS_HALF = 4.5, 2.2
REC_X1 = x_pcb0 + 1.5 + 0.1                 # through the whole front wall, into the pin cavity
for dy in (-USB_RECESS_HALF, USB_RECESS_HALF):
    pass
_rec = Manifold.batch_hull([cyl(REC_X1 - (CR_X0 - 1), USB_RECESS_R).rotate((0, 90, 0)).translate((CR_X0 - 1, ESP_Y + dy, USB_Z))
                            for dy in (-USB_RECESS_HALF, USB_RECESS_HALF)] +
                           [box(CR_X0 - 1, REC_X1, ESP_Y - USB_RECESS_HALF - USB_RECESS_R, ESP_Y + USB_RECESS_HALF + USB_RECESS_R, USB_Z, CR_TOP + 5)])
cradle -= _rec
CLIP_X = x_pcb1 + 2.0
for s in (-1, 1):
    cradle -= cyl(8.0, SERVO_SCREW_D / 2, z=CR_TOP - 7.9, x=CLIP_X, y=ESP_Y + s * 11.8)
# T-shaped clip, one part, 2 x M2 screws at the back:
#  - cross bar over the end of the board: stays clear of the ceramic chip antenna (red, ~1.2 mm),
#    only two small feet press on the extreme back corners;
#  - stem along the centre of the board to the USB-C receptacle, pressing on its metal top.
#    The receptacle (3.26 mm) is the tallest part, so the flat stem clears everything else.
PCB_TOP = ESP_LEDGE_Z + PCB_T
USB_TOP = PCB_TOP + USB_H
CLIP_TOP = PCB_TOP + 6.3                      # stem 3 mm thick above the receptacle
CLIP_T = CLIP_TOP - CR_TOP
STEM_W = 8.0
clip = box(x_pcb1 - 1.3, x_pcb1 + 5.0, ESP_Y - CR_HW, ESP_Y + CR_HW, CR_TOP, CLIP_TOP)          # cross bar
clip -= box(x_pcb1 - 2.0, x_pcb1 + 0.4, ESP_Y - 7.6, ESP_Y + 7.6, CR_TOP - 0.1, USB_TOP - 0.1)   # relief over antenna
clip += box(x_usb + 1.0, x_pcb1 - 1.2, ESP_Y - STEM_W / 2, ESP_Y + STEM_W / 2, USB_TOP - 0.1, CLIP_TOP)  # stem, 0.1 mm preload on USB
for s in (-1, 1):
    y0, y1 = sorted((ESP_Y + s * 7.6, ESP_Y + s * 9.0))
    clip += box(x_pcb1 - 1.2, x_pcb1 - 0.1, y0, y1, PCB_TOP - 0.1, CR_TOP + 0.01)   # corner feet, 0.1 mm preload
    clip -= cyl(20, 1.2, z=CR_TOP - 1, x=CLIP_X, y=ESP_Y + s * 11.8)

# =====================================================================
# Hopper core (dark): straight walls, funnel down to a spigot that drops into the module duct.
# The spigot's front wall is the LIP over the shelf (bottom edge at SM.LIP_Z).
# =====================================================================
Z0 = BASE_H                              # hopper-local 0 -> global
core_out_band = rsq(BODY, BODY_R)
core_out_slat = rsq(BODY - 2 * SLAT_IN, BODY_R - SLAT_IN)
core_in = rsq(BODY - 2 * SLAT_IN - 2 * HOP_WALL, BODY_R - SLAT_IN - HOP_WALL)       # 168
band_in = rsq(BODY - 2 * BASE_WALL - 2 * LIP_CLR - 2 * 3.2, BODY_R - 6)            # 167.4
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

# spigot = the test hopper's plug: 0.4 mm/side smaller than the duct, 2 mm walls
SPG_X0, SPG_X1 = SM.DUCT_BACK_IN + 0.4, SM.DUCT_FRONT_IN - 0.4
SPG_Y = SM.W / 2 - 0.4
SPG_WALL = 2.0
Z_SPG0 = SM.LIP_Z                        # spigot bottom = lip edge (global)
Z_FUN0 = SM.MOD_TOP + 0.5                # funnel starts 0.5 mm over the duct rim: the hopper sits on the base, not on the module
FUNNEL_TOP_G = Z0 + FUNNEL_TOP

def _rect(x0, x1, hy, z0, z1):
    return box(x0, x1, -hy, hy, z0, z1)

kib_bot = _rect(SPG_X0 + SPG_WALL, SPG_X1 - SPG_WALL, SPG_Y - SPG_WALL, Z_FUN0 - 0.01, Z_FUN0)
kibble = Manifold.batch_hull([kib_bot, prism(core_in, FUNNEL_TOP_G, FUNNEL_TOP_G + 0.01)])
kibble += prism(core_in, FUNNEL_TOP_G, Z0 + HOP_H + 1)
FUN_T = 2.4
fun_out = Manifold.batch_hull([_rect(SPG_X0 - FUN_T + SPG_WALL, SPG_X1 + FUN_T - SPG_WALL, SPG_Y + FUN_T - SPG_WALL,
                                     Z_FUN0, Z_FUN0 + 0.01),
                               prism(core_in, FUNNEL_TOP_G - 6.0, FUNNEL_TOP_G - 5.99)])
fun_out = Manifold.batch_hull([fun_out, fun_out.translate((0, 0, 6.0))])
fun_out ^= prism(core_in.offset(0.5, JoinType.Round), Z_FUN0, FUNNEL_TOP_G + 1)
spigot = _rect(SPG_X0, SPG_X1, SPG_Y, Z_SPG0, Z_FUN0 + 0.01) - _rect(SPG_X0 + SPG_WALL, SPG_X1 - SPG_WALL, SPG_Y - SPG_WALL, Z_SPG0 - 1, Z_FUN0 + 1)
hopper_asm = (core.translate((0, 0, Z0)) + fun_out + spigot) - kibble
hopper_asm -= _rect(SPG_X0 + SPG_WALL, SPG_X1 - SPG_WALL, SPG_Y - SPG_WALL, Z_SPG0 - 1, Z_FUN0 + 0.01)
# back wall of the spigot goes on down to 1 mm over the shelf, in front of the module's back wall:
# crumbs can't reach the crack between the shelf's back edge and the housing
TONGUE_Z0 = SM.SHELF_TOP + 1.0
hopper_asm += _rect(SPG_X0, SPG_X0 + SPG_WALL, SPG_Y, TONGUE_Z0, Z_SPG0 + 0.01)
# Build 2: two bosses under the funnel, over the shelf module's tabs (SM.HOP_TAB_*). M3 heat insert from below;
# an M3 x 10 comes up through each tab, so the hopper and the dispenser are one unit and the lid can't lift it.
HOP_BOSS_R, HOP_BOSS_GAP = 4.5, 0.2
for s in (-1, 1):
    bz = SM.MOD_TOP + HOP_BOSS_GAP
    boss = cyl(45.0, HOP_BOSS_R, z=bz, x=SM.HOP_TAB_X, y=s * SM.HOP_TAB_Y)
    boss -= cyl(6.0, INSERT_M3 / 2, z=bz - 0.01, x=SM.HOP_TAB_X, y=s * SM.HOP_TAB_Y)
    hopper_asm += boss
hopper_asm -= kibble
hopper_asm -= _rect(SPG_X0 + SPG_WALL, SPG_X1 - SPG_WALL, SPG_Y - SPG_WALL, Z_SPG0 - 1, Z_FUN0 + 0.01)
hopper = hopper_asm.translate((0, 0, -Z0))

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
rib_place = []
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
    rib_place.append((X, Y, ang + rot))
# ---- build 2: sleeve in ONE piece (build 1's 2 rings + 64 glued bars were a pain to print and glue) ----
# Closed skin (no holes); the 64 slats alternate: even ones full height (same outer face as build 1's bars,
# so the lid skirt fits as before), odd ones RIB_STEP lower. Prints upright, no supports.
RIB_STEP = 1.5
rib_outer = rsq(skin_out + 2 * (RIB_OFF + 1.8), skin_r + RIB_OFF + 1.8)     # outer face of the tall slats
ring_in = rsq(SLV_IN, skin_r - SLV_SKIN)                                    # same fit on the hopper as build 1
slats = [rib.translate((0 if i % 2 == 0 else -RIB_STEP, 0, 0)).rotate((0, 0, a)).translate((X, Y, 0))
         for i, (X, Y, a) in enumerate(rib_place)]
sleeve = Manifold.batch_boolean([prism(rsq(skin_out, skin_r), SLV_Z0, HOP_H)] + slats, __import__('manifold3d').OpType.Add)
sleeve -= prism(ring_in, SLV_Z0 - 1, HOP_H + 1)                             # the short slats reach past the skin: trim inside
# Plain horizontal rings at both ends (build 2). Bottom ring: sits on the hopper's 45 deg chamfer (fills the notch
# under the slats), its outer face starts flush with the hopper band (BODY) and widens at 45 deg to the slats' face.
# Top ring: visible SLV_TOP_SHOW under the lid skirt, same outer face as the tall slats (lid fit unchanged), 45 deg
# underneath between the slats so it prints without supports (sleeve prints upright).
SLV_CLR = LIP_CLR                                    # same play as the sleeve has on the hopper walls
SLV_BOT_Z0 = BAND_H + 2.0                            # ring bottom, 2 mm above the band's top corner: 1.6 mm footprint (+ brim)
SLV_BOT_TOP = BAND_H + SLAT_IN + 8.0                 # 8 mm of plain ring above the chamfer
SLV_TOP_SHOW = 8.0                                   # plain ring visible under the lid skirt
_rib_w = RIB_OFF + 1.8                               # slat face outside the skin
_lid_z0 = HOP_H - 12                                 # lid skirt bottom edge
_out0 = rsq(BODY, BODY_R)                            # hopper band outline
sleeve += Manifold.batch_hull([prism(_out0, SLV_BOT_Z0, SLV_BOT_Z0 + 0.01),
                               prism(rib_outer, SLV_BOT_Z0 + (skin_out / 2 + _rib_w - BODY / 2), SLV_BOT_TOP)])
_tz0 = _lid_z0 - SLV_TOP_SHOW
sleeve += Manifold.batch_hull([prism(rsq(skin_out, skin_r), _tz0 - _rib_w, _tz0 - _rib_w + 0.01), prism(rib_outer, _tz0, HOP_H)])
# inside: clear the hopper (walls, chamfer and band) by SLV_CLR all round
_c = SLV_CLR * math.sqrt(2) - SLV_CLR                # the 45 deg face's offset, as a height shift
sleeve -= Manifold.batch_hull([prism(rsq(BODY + 2 * SLV_CLR, BODY_R + SLV_CLR), BAND_H - 10, BAND_H + _c),
                               prism(ring_in, BAND_H + SLAT_IN + _c, BAND_H + SLAT_IN + _c + 0.01)])
sleeve -= prism(ring_in, BAND_H, HOP_H + 1)
sleeve_asm = sleeve.translate((0, 0, Z0))

# =====================================================================
# Repair part 07c: extension ring for a hopper printed at the OLD height (HOP_H 200, before the +26 mm).
# Same wall as the hopper (flush inside and out, hidden by the sleeve), a 6 mm lip that slides 0.15 mm/side
# into the old hopper's top for alignment + glue (CA or epoxy), 45 deg step inside so it prints lip-up
# without supports. Its top is at the new HOP_H, so the new sleeve and the lid fit as on a new hopper.
# =====================================================================
OLD_HOP_H = 200.0
EXT_LIP, EXT_CLR, EXT_LIP_T = 6.0, 0.15, 1.6
_in_r = BODY_R - SLAT_IN - HOP_WALL                  # hopper inner corner radius (18)
_lip_out = rsq(IN168 - 2 * EXT_CLR, _in_r - EXT_CLR)
_lip_in = rsq(IN168 - 2 * EXT_CLR - 2 * EXT_LIP_T, _in_r - EXT_CLR - EXT_LIP_T)
_step = (IN168 - (IN168 - 2 * EXT_CLR - 2 * EXT_LIP_T)) / 2  # how far the lip stands inside the wall (1.75)
hopper_ext = prism(core_out_slat, OLD_HOP_H, HOP_H) - prism(core_in, OLD_HOP_H - 1, HOP_H + 1)
hopper_ext += prism(_lip_out, OLD_HOP_H - EXT_LIP, OLD_HOP_H + 0.01) - prism(_lip_in, OLD_HOP_H - EXT_LIP - 1, OLD_HOP_H + 1)
hopper_ext += Manifold.batch_hull([prism(_lip_out, OLD_HOP_H - 0.01, OLD_HOP_H + 0.01), prism(core_in, OLD_HOP_H + _step, OLD_HOP_H + _step + 0.01)]) \
    - Manifold.batch_hull([prism(_lip_in, OLD_HOP_H - 0.02, OLD_HOP_H), prism(core_in, OLD_HOP_H + _step, OLD_HOP_H + _step + 0.02)])
hopper_ext_asm = hopper_ext.translate((0, 0, Z0))

# =====================================================================
# Lid
# =====================================================================
RIB_OUT = skin_out + 2 * (RIB_OFF + RIB_T / 2)
lid_in = rsq(RIB_OUT + 0.8, skin_r + 3.4)
lid_out = rsq(RIB_OUT + 0.8 + 5.6, skin_r + 6.2)
lid = prism(lid_out, HOP_H - 12, HOP_H + 3) - prism(lid_in, HOP_H - 13, HOP_H)
# plug that goes into the hopper, with a groove for a TPU seal ring (radial seal:
# it seals by friction against the hopper wall, no clamps needed)
IN_R = BODY_R - SLAT_IN - HOP_WALL                  # hopper inner corner radius (18)
PLUG_H, PLUG_WALL = 10.0, 4.6
GASKET_H, GASKET_W, GASKET_SQUEEZE = 2.4, 2.3, 0.4  # ring section; 0.4 mm/side interference with the hopper
GROOVE_DEPTH = 1.5
g_z0 = HOP_H - 6.5                                   # groove from g_z0 to g_z0 + 2.6
plug_out = rsq(IN168 - 0.8, IN_R - 0.4)
lid += prism(plug_out, HOP_H - PLUG_H, HOP_H + 0.01) \
    - prism(rsq(IN168 - 0.8 - 2 * PLUG_WALL, IN_R - 0.4 - PLUG_WALL), HOP_H - PLUG_H - 1, HOP_H + 0.02)
lid -= prism(rsq(IN168 + 2, IN_R + 1), g_z0, g_z0 + GASKET_H + 0.2) \
    - prism(rsq(IN168 - 0.8 - 2 * GROOVE_DEPTH, IN_R - 0.4 - GROOVE_DEPTH), g_z0 - 1, g_z0 + GASKET_H + 1)
lid_asm = lid.translate((0, 0, Z0))

# TPU seal ring: inner edge 0.2 mm/side smaller than the groove so it stays on the lid,
# outer edge 0.4 mm/side bigger than the hopper opening; outer edges chamfered for easy entry
g_in = rsq(IN168 - 0.8 - 2 * GROOVE_DEPTH - 0.4, IN_R - 0.4 - GROOVE_DEPTH - 0.2)
g_out = IN168 + 2 * GASKET_SQUEEZE
ch = 0.6
gasket = Manifold.batch_hull([prism(rsq(g_out - 2 * ch, IN_R + GASKET_SQUEEZE - ch), 0, 0.01),
                              prism(rsq(g_out, IN_R + GASKET_SQUEEZE), ch, GASKET_H - ch),
                              prism(rsq(g_out - 2 * ch, IN_R + GASKET_SQUEEZE - ch), GASKET_H - 0.01, GASKET_H)]) \
    - prism(g_in, -1, GASKET_H + 1)
gasket_asm = gasket.translate((0, 0, Z0 + g_z0 + 0.1))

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
FL_W = OUT_W + 6.0
flap = box(x_out + 0.4, x_out + 2.4, -FL_W / 2, FL_W / 2, FLAP_Z0, HINGE_Z)
flap += cyl(FL_W, 2.4, z=-FL_W / 2).rotate((90, 0, 0)).translate((HINGE_X, 0, HINGE_Z))
flap -= cyl(FL_W + 2, 1.1, z=-FL_W / 2 - 1).rotate((90, 0, 0)).translate((HINGE_X, 0, HINGE_Z))
flap += box(x_out + 2.3, x_out + 6.0, -8, 8, FLAP_Z0, FLAP_Z0 + 2.5)   # little lip to lift it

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
WIRE_R = 1.5                     # 3.0 mm channel: a thin 2-wire cable or two loose 26 AWG wires
WIRE_Z = 5.5                     # height of the side exit above the floor
CH_TOP = (-5.5, 0.0)             # where the channel leaves the top of the leg (leg-local, clear of insert & key)
T_s = (-SC_L / 2 + 14.0, SC_W / 2 - 12.0)          # tunnel end inside the scale (scale coords, +y side)
j_off = foot_off * (LEG_H - WIRE_Z) / LEG_H         # axis offset of the junction from the leg top centre
jr = (LEG_POS + j_off * math.cos(math.radians(45)), LEG_POS + j_off * math.sin(math.radians(45)))  # +y front leg
theta_g = math.degrees(math.atan2(T_s[1] + sy0 - jr[1], T_s[0] + sx0 - jr[0]))
EXIT_DEG = theta_g - 45.0                           # local exit angle (mirrored on the other front leg)
junction = (j_off, 0.0, -LEG_H + WIRE_Z)
# first part runs parallel to the leg axis (keeps 1.6 mm of plastic around the M4 insert),
# then it bends towards the axis and reaches the side exit near the foot
bend = (CH_TOP[0], 0.0, -11.5)          # straight down past the insert, then angled
channel = Manifold.batch_hull([cyl(3.0, WIRE_R, z=-1.5, x=CH_TOP[0], y=CH_TOP[1]),
                               Manifold.sphere(WIRE_R).translate(bend)])
channel += Manifold.batch_hull([Manifold.sphere(WIRE_R).translate(bend), Manifold.sphere(WIRE_R).translate(junction)])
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
OUT = "out_v3"          # build 2 (out_v2 = the STLs of build 1, ESP32-C3 version)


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
    export(SM.housing, "02_shelf_housing")                       # upright; supports only under the servo-side pads/posts
    export(SM.roof, "02b_housing_roof", rot=(0, 180 - SM.RF_ANG, 0))  # top face on the bed, no supports
    export(SM.shelf, "03_shelf", rot=(180, 0, 0))               # shelf top on the bed
    export(SM.key_shaft, "04_key_shaft", rot=(90, 0, 0))
    export(SM.coupler, "05_servo_coupler", rot=(90, 0, 0))
    export(SM.bracket, "06_servo_bracket", rot=(-90, 0, 0))
    export(hopper, "07_hopper", flip=True)
    export(hopper_ext, "07c_hopper_extension_ring", flip=True)        # repair part, top rim on the bed, lip up
    export(sleeve, "08_sleeve")                                     # upright, bottom (chamfer end) on the bed
    export(lid, "09_lid", flip=True)
    export(gasket, "09b_lid_seal_TPU")
    export(btn_adapter_local, "19_button_adapter", flip=True)       # flange face on the bed, sleeve up, no supports
    if FLAP:
        export(flap, "11_flap", rot=(0, -90, 0))
    # legs, printed bowl, letters, ESP32-C3 cradle/clip, spring scale: obsolete (build 1 history), not exported
