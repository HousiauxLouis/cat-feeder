"""
DIY copper PCB for the cat feeder, build 2: WEMOS LOLIN32 Lite carrier, battery powered (one 18650).
Two 3D-printed plates clamp copper tape (diy-pcb rules, rev 3):
  - every pin / lead hole goes through the male base BESIDE its strip (tangent), never through the copper;
    ridges and copper stay whole and a solder bridge joins pin and copper in the cover window
  - every off-board cable plugs into a JST PH header (2.0 mm) on the module side; no wire goes through the plates
  on-board : LOLIN32 Lite (U1), servo header J1 (2.54, servo plug kept), C1, R1, R2/R3, BZ1 22 mm (rev 5: on a tab past the rail)
  JST PH   : J2 18650 holder, J3 LOLIN32 battery pads (JST socket removed), J4 HX711, J5 22 mm button
Generates (run inside pcb/): feeder_pcb_male.stl, feeder_pcb_female.stl, feeder_pcb_padmap.png,
feeder_pcb_connected.png, feeder_pcb_cut_template.pdf. Importing this file only builds the 2D geometry
(full_feeder_v2.py imports it to place the board's standoffs in the base).

Coordinates: mm, TOP VIEW = COVER SIDE (the module, parts and JST headers sit on the other side, seen from underneath).
LOLIN32 Lite pinout read from the silkscreen of Louis' board (photo, components up, antenna up):
    left row  VP VN EN 34 35 32 33 25 26 27 14 12 G      right row  3V 22 19 23 18 5 17 16 4 0 2 15 13
Seen from the cover side with the USB end at the top, both rows keep their side and read bottom-up:
left column G, 12, 14 ... VP; right column 13, 15 ... 3V.
"""
import json, math, os
import numpy as np, trimesh
from shapely.geometry import LineString, Point, box, Polygon
from shapely.ops import unary_union, nearest_points
from shapely import affinity
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly, Rectangle, Circle
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties
import matplotlib.patheffects as pe

NAME = "feeder_pcb"
HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------- parameters (mm) ----------------
W, H = 49.5, 75.0            # board (rev 3: 2 mm wider for the JST row; the extra width is on the base's -y side)
cx = 25.45                   # module centre line
TAPE_W = 50.0                # widest copper piece you can cut (tape width)
W_SIG, W_ADJ, W_GND, W_JST = 2.2, 1.7, 3.0, 1.7
CLEAR = 0.20                 # groove clearance per side
BASE_T, RIDGE_H = 1.6, 0.8   # base 1.6 = maximum for the JST PH pins (3.4 mm tail)
GROOVE_D, FEMALE_T = 0.9, 2.0
PIN_HOLE, LEAD_HOLE, JST_HOLE = 1.5, 1.2, 1.0
UNUSED_HOLE = 1.7
HOLE_GAP, LAND = 0.05, 2.0   # hole edge to its copper; copper exposed in the window beside the hole
PIN_WIN, JST_WIN = 2.0, 1.4  # window widths
M3_D = 3.4
SLIDE = 3.0                  # mounting holes are slots: the board goes in 2.8 mm from the wall, then slides back
M3_HEAD_R = 3.0
TEXT_CAP, TEXT_D = 1.8, 0.4
PITCH, JST_P = 2.54, 2.0
# LOLIN32 Lite
ROW_SPACING = 22.86          # 9 x 2.54 between the two pin rows
MOD_L, MOD_W = 50.0, 25.4    # module outline
PIN1_FROM_USB_EDGE = 13.1    # centre of the G / 13 pins from the USB end of the module (from the photo: MEASURE)
MOD_PCB_T = 1.2
HDR_PLASTIC = 2.54           # plastic spacer of the module's pin headers
USB_DX = 6.1                 # USB-C centre, from the module centre line (cover view, + = toward IO13 side)
USB_H = 3.2                  # USB-C receptacle height above the module PCB
JST_DX = -9.9                # (removed) JST-PH battery socket centre: its pads take the J3 cable now
MOD_OH = 1.6                 # the module sticks out 1.6 mm past the plates' USB edge (into a pocket in the base wall)
USB_OH = 0.5                 # USB-C receptacle face past the module's PCB edge (estimate: MEASURE)
# The plates' corner on the +x / USB side is cut round to clear the base's rounded back corner
# (inner radius 21 centred at feeder (-66, -66) -> board coordinates below; full_feeder_v2 asserts they match)
CORNER_C, CORNER_R = (33.6, 54.3), 20.4
# on-board parts
CAP_SPACING, CAP_D = 5.0, 10.0      # C1 1000 uF 10 mm can (470 uF 8 mm also fits)
BZ_SPACING, BZ_D = 10.0, 22.0       # BZ1 passive piezo 22 mm, pins 10 mm apart: on a tab past the rail end (rev 5)
MOD_KEEP = 3.0                      # resistors (body + lead holes) at least this far from the module outline (C1: 2.5)
RES_L, RES_D = 6.5, 2.5             # 1/4 W axial resistor body
JST_DEPTH, JST_NEAR = 4.5, 1.7      # JST PH B*B-PH-K-S body: 4.5 deep, pin row 1.7 from one face (2.8 from the other)

# ---------------- module pins ----------------
xL, xR = cx - ROW_SPACING / 2, cx + ROW_SPACING / 2
y0 = H + MOD_OH - PIN1_FROM_USB_EDGE
py = [y0 - PITCH * k for k in range(13)]
LEFT = ["GND", "IO12", "IO14", "IO27", "IO26", "IO25", "IO33", "IO32", "IO35", "IO34", "EN", "IO39", "IO36"]
RIGHT = ["IO13", "IO15", "IO2", "IO0", "IO4", "IO16", "IO17", "IO5", "IO18", "IO23", "IO19", "IO22", "3V3"]
SILK = {"GND": "G", "3V3": "3V", "IO36": "VP", "IO39": "VN", "EN": "EN"}
pin = {n: (xL, py[k]) for k, n in enumerate(LEFT)}
pin.update({n: (xR, py[k]) for k, n in enumerate(RIGHT)})
USE = {"GND": "GND", "3V3": "3V3", "IO27": "SERVO", "IO25": "BUZ", "IO36": "VSENSE",
       "IO13": "LED", "IO4": "BTN", "IO17": "SCK", "IO18": "DT"}
GPIO = {"SERVO": "GPIO27", "BUZ": "GPIO25", "VSENSE": "GPIO36", "LED": "GPIO13", "LEDA": "GPIO13 via R1",
        "BTN": "GPIO4", "SCK": "GPIO17", "DT": "GPIO18"}

# mounting screws (M3 into heat inserts in the base standoffs) + one support post without a screw
MOUNT = [(4.0, H - 6.0), (cx - 15.0, 3.8), (cx + 10.6, 3.8)]
SUPPORT, SUPPORT_R = [(45.5, 56.0)], 3.5


def end_at(pos, d, nxt, w):
    """Centreline end point of a strip (width w, flat cap) that comes from nxt and stops HOLE_GAP before the hole."""
    k = (d / 2 + HOLE_GAP + w / 2) / math.dist(pos, nxt)
    return (pos[0] + (nxt[0] - pos[0]) * k, pos[1] + (nxt[1] - pos[1]) * k)


side = lambda w, d: w / 2 + HOLE_GAP + d / 2          # strip centreline to a hole tangent to its long edge

# ---------------- layout ----------------
Y_RAIL = 10.5                # GND rail along the bottom (3 mm), above the screw slots
Y_J = Y_RAIL + 3.3           # connector row: J1 (servo) and J4/J5 (JST); their GND pins drop to the rail
Y_SPLIT = 36.0               # the GND spine is two pieces (tape is only 50 mm wide)
# left side, beside the module: GND strip | BAT strip | SERVO channel
X_G, X_P, X_S = 2.66, 7.46, 10.0
J1X = [X_P - PITCH, X_P, X_S]                     # J1 servo header: - + S (2.54 pitch)
Y_J3, Y_J2 = 38.0, 43.5                           # J3 LOLIN32 battery pads, J2 18650 holder
XJ_G, XJ_P = X_G + side(W_ADJ, JST_HOLE), X_P - side(W_ADJ, JST_HOLE)    # 4.06 / 6.06: JST pins between the strips
X_CG, X_CP = X_G + side(W_ADJ, LEAD_HOLE), X_P - side(W_ADJ, LEAD_HOLE)  # lead holes tangent to GND / BAT strips
X_VS = xL - side(W_SIG, LEAD_HOLE)                # lead holes tangent to the VSENSE strip's left edge
X_VR = xL + side(W_SIG, LEAD_HOLE)                # lead holes tangent to the VSENSE strip's right edge
# battery divider BELOW the module (rev 4): VSENSE comes down to R3's lead; R3 -> GND strip, R2 <- BAT strip,
# both lying across the BAT / SERVO strips (bodies on the module side, over foreign copper is fine)
Y_V, Y_V2 = 17.2, 21.5
R3V, R3G = (xL, Y_V), (X_CG, Y_V)                 # R3: VSENSE strip end -> GND strip
R2V, R2B = (X_VR, Y_V2), (X_CP, Y_V2)             # R2: BAT strip -> VSENSE strip
C1_C = (5.06, 29.0)                               # C1 lies diagonally: + on the BAT strip, - on the GND strip
_dy = math.sqrt(CAP_SPACING ** 2 - (X_CP - X_CG) ** 2) / 2
C1P, C1M = (X_CP, C1_C[1] + _dy), (X_CG, C1_C[1] - _dy)
X_B = 19.0                                        # BUZ channel: down through a gap in the rail to the buzzer tab
Y_BZ = -4.0                                       # BZ1 lead row, on the tab below the board's original edge
BZB, BZG = (X_B, Y_BZ), (X_B + BZ_SPACING, Y_BZ)  # BUZ lead (end of the BUZ strip), GND lead (end of a spine branch)
BZ_C = ((BZB[0] + BZG[0]) / 2, Y_BZ)              # body centre (pins symmetric about it)
Y_BS = 24.0                                       # the BUZ strip is two pieces (longer than the tape), joined here
X_RL, X_RR = 6.5, 22.5                            # rail split: left piece (left GND strip + J1 -) | gap for BUZ | right piece
Y_GS = 50.0                                       # left GND strip in two pieces, joined here
TAB = box(BZ_C[0] - 12.0, Y_BZ - 11.5, BZ_C[0] + 12.0, 3.0).buffer(-3).buffer(3)      # buzzer tab outline
# right side: J4 HX711 (SCK GND DT 3V3), J5 button (BTN GND LED+ GND)
HX = [xR - side(W_SIG, JST_HOLE) - 3 * JST_P + JST_P * i for i in range(4)]   # 29.23 .. 35.23 (pin 4 beside the 3V3 strip)
BT = [40.2 + JST_P * i for i in range(4)]
Y_R1B = Y_J - JST_NEAR + JST_DEPTH + 6.6          # R1 in the LED line, 5 mm above J5 (rev 6: longer LEDA strip, >= MOD_KEEP from the module)
Y_R1T = Y_R1B + 7.62

P_ = lambda n: pin[n]
routes = {
    "GND":   [(end_at(P_("GND"), PIN_HOLE, (cx, y0), W_ADJ), (cx, y0), W_ADJ),                # module G pin -> spine
              ((cx, y0), (cx, Y_SPLIT), W_GND), ((cx, Y_SPLIT), (cx, Y_BZ), W_GND),            # spine, 2 pieces, down to the tab
              ((cx, Y_BZ), end_at(BZG, LEAD_HOLE, (cx, Y_BZ), W_ADJ), W_ADJ),                  # -> BZ1 GND lead
              ((2.7, Y_RAIL), (X_RL, Y_RAIL), W_GND), ((X_RR, Y_RAIL), (W - 2.7, Y_RAIL), W_GND),  # rail, split for BUZ
              ((X_G, Y_RAIL), (X_G, Y_GS), W_ADJ), ((X_G, Y_GS), (X_G, y0), W_ADJ),            # left GND strip, 2 pieces
              ((X_G, y0), end_at(P_("GND"), PIN_HOLE, (X_G, y0), W_ADJ), W_ADJ)]               # ... to the G pin (rail is split)
             + [((x, Y_RAIL), end_at((x, Y_J), d, (x, Y_RAIL), W_ADJ), W_ADJ)                # stubs up to the GND pins
                for x, d in ((J1X[0], PIN_HOLE), (HX[1], JST_HOLE), (BT[1], JST_HOLE), (BT[3], JST_HOLE))],
    "BAT":   [((X_P, Y_J2 + 1.2), end_at((X_P, Y_J), PIN_HOLE, (X_P, Y_J2), W_ADJ), W_ADJ)],
    "SERVO": [(end_at(P_("IO27"), PIN_HOLE, (X_S, py[3]), W_SIG), (X_S, py[3]), W_SIG),
              ((X_S, py[3]), end_at((X_S, Y_J), PIN_HOLE, (X_S, py[3]), W_ADJ), W_ADJ)],
    "VSENSE": [(end_at(P_("IO36"), PIN_HOLE, (xL, 0), W_SIG), end_at(R3V, LEAD_HOLE, P_("IO36"), W_SIG), W_SIG)],
    "BUZ":   [(end_at(P_("IO25"), PIN_HOLE, (X_B, py[5]), W_SIG), (X_B, py[5]), W_SIG),
              ((X_B, py[5]), (X_B, Y_BS), W_SIG), ((X_B, Y_BS), end_at(BZB, LEAD_HOLE, (X_B, Y_BS), W_SIG), W_SIG)],
    "SCK":   [(end_at(P_("IO17"), PIN_HOLE, (HX[0], py[6]), W_SIG), (HX[0], py[6]), W_SIG),
              ((HX[0], py[6]), end_at((HX[0], Y_J), JST_HOLE, (HX[0], py[6]), W_JST), W_JST)],
    "DT":    [(end_at(P_("IO18"), PIN_HOLE, (HX[2], py[8]), W_SIG), (HX[2], py[8]), W_SIG),
              ((HX[2], py[8]), end_at((HX[2], Y_J), JST_HOLE, (HX[2], py[8]), W_JST), W_JST)],
    "3V3":   [(end_at(P_("3V3"), PIN_HOLE, (xR, 0), W_SIG), (xR, Y_J - JST_HOLE / 2 + W_SIG / 2), W_SIG)],
    "BTN":   [(end_at(P_("IO4"), PIN_HOLE, (BT[0], py[4]), W_SIG), (BT[0], py[4]), W_SIG),
              ((BT[0], py[4]), end_at((BT[0], Y_J), JST_HOLE, (BT[0], py[4]), W_JST), W_JST)],
    "LED":   [(end_at(P_("IO13"), PIN_HOLE, (BT[2], y0), W_SIG), (BT[2], y0), W_SIG),
              ((BT[2], y0), end_at((BT[2], Y_R1T), LEAD_HOLE, (BT[2], y0), W_JST), W_JST)],
    "LEDA":  [(end_at((BT[2], Y_R1B), LEAD_HOLE, (BT[2], Y_J), W_JST), end_at((BT[2], Y_J), JST_HOLE, (BT[2], Y_R1B), W_JST), W_JST)],
}
strip = lambda a, b, w: LineString([a, b]).buffer(w / 2, cap_style=3, join_style=2)
copper = {n: unary_union([strip(a, b, w) for a, b, w in segs]) for n, segs in routes.items()}
allcu = unary_union(list(copper.values()))

# ---------------- on-board parts, JST headers, off-board wires ----------------
rect = lambda x, y, wx, wy: box(x - wx / 2, y - wy / 2, x + wx / 2, y + wy / 2)


def res_body(p, q):
    """Keep-out of an axial resistor body lying between lead positions p and q."""
    (x1, y1), (x2, y2) = p, q
    mx, my, a = (x1 + x2) / 2, (y1 + y2) / 2, math.degrees(math.atan2(y2 - y1, x2 - x1))
    return affinity.rotate(rect(mx, my, RES_L, RES_D), a, origin=(mx, my))


# reference, value, [(lead position, net, polarity mark)], body keep-out, hole diameter, lead spacing note
parts = [
    ("J1", "3-pin header 2.54 mm (servo plug)", [((J1X[0], Y_J), "GND", "-"), ((J1X[1], Y_J), "BAT", "+"), ((J1X[2], Y_J), "SERVO", "S")],
     box(J1X[0] - 1.27, Y_J - 1.27, J1X[2] + 1.27, Y_J + 1.27), PIN_HOLE, "2.54 pitch"),
    ("C1", "1000 uF 10 V electrolytic", [(C1P, "BAT", "+"), (C1M, "GND", "-")],
     Point(C1_C).buffer(CAP_D / 2), LEAD_HOLE, "5.0 mm (10 mm can), legs diagonal"),
    ("R1", "68 ohm 1/4 W", [((BT[2], Y_R1T), "LED", ""), ((BT[2], Y_R1B), "LEDA", "")],
     res_body((BT[2], Y_R1T), (BT[2], Y_R1B)), LEAD_HOLE, "7.62 mm"),
    ("R2", "100 k 1/4 W", [(R2B, "BAT", ""), (R2V, "VSENSE", "")], res_body(R2B, R2V), LEAD_HOLE, f"{R2V[0] - R2B[0]:.2f} mm"),
    ("BZ1", "passive piezo buzzer 22 mm", [(BZB, "BUZ", "+"), (BZG, "GND", "-")],
     Point(BZ_C).buffer(BZ_D / 2), LEAD_HOLE, "10 mm"),
    ("R3", "100 k 1/4 W", [(R3V, "VSENSE", ""), (R3G, "GND", "")], res_body(R3V, R3G), LEAD_HOLE, f"{R3V[0] - R3G[0]:.2f} mm"),
]


def jst_body(xs, y, up=True):
    n0, n1 = min(xs) - 1.95, max(xs) + 1.95
    return box(n0, y - JST_NEAR, n1, y - JST_NEAR + JST_DEPTH) if up else box(n0, y + JST_NEAR - JST_DEPTH, n1, y + JST_NEAR)


# JST PH headers: reference, what plugs in, pin x positions (pin 1 first), row y, body
headers = [
    ("J2", "18650 holder", [XJ_P, XJ_G], Y_J2, jst_body([XJ_P, XJ_G], Y_J2)),
    ("J3", "LOLIN32 battery pads", [XJ_P, XJ_G], Y_J3, jst_body([XJ_P, XJ_G], Y_J3)),
    ("J4", "HX711 board", HX, Y_J, jst_body(HX, Y_J)),
    ("J5", "22 mm button", BT, Y_J, jst_body(BT, Y_J)),
]
# ONE wire palette for every picture and page (padmap, connected views, wiring page via feeder_pcb_wires.json).
# A cable keeps the same colour everywhere; never recolour wires per theme (outline them instead).
WIRE = {"red": "#d62728", "black": "#111111", "blue": "#1f77b4", "green": "#2ca02c", "orange": "#ff7f0e",
        "yellow": "#f2c200", "pink": "#e377c2", "brown": "#8b4513", "white": "#f4f4f4"}
# connector pin, hole position, net, component, terminal, wire colour, label on the cover
connections = [
    ("J2.1", (XJ_P, Y_J2), "BAT", "18650 holder", "+", WIRE["red"], "+"),
    ("J2.2", (XJ_G, Y_J2), "GND", "18650 holder", "−", WIRE["black"], "−"),
    ("J3.1", (XJ_P, Y_J3), "BAT", "LOLIN32 battery pads", "+", WIRE["red"], "+"),
    ("J3.2", (XJ_G, Y_J3), "GND", "LOLIN32 battery pads", "−", WIRE["black"], "−"),
    ("J4.1", (HX[0], Y_J), "SCK", "HX711 board", "SCK", WIRE["blue"], "SCK"),
    ("J4.2", (HX[1], Y_J), "GND", "HX711 board", "GND", WIRE["black"], "GND"),
    ("J4.3", (HX[2], Y_J), "DT", "HX711 board", "DT", WIRE["green"], "DT"),
    ("J4.4", (HX[3], Y_J), "3V3", "HX711 board", "VCC", WIRE["orange"], "3V3"),
    ("J5.1", (BT[0], Y_J), "BTN", "22 mm button", "NO", WIRE["yellow"], "BTN"),
    ("J5.2", (BT[1], Y_J), "GND", "22 mm button", "C", WIRE["black"], "GND"),
    ("J5.3", (BT[2], Y_J), "LEDA", "22 mm button", "LED+", WIRE["pink"], "LED"),
    ("J5.4", (BT[3], Y_J), "GND", "22 mm button", "LED−", WIRE["black"], "GND"),
]
spares = []
junctions = [(cx, y0), (cx, Y_SPLIT), (cx, Y_RAIL), (X_G, Y_RAIL), (X_B, Y_BS), (cx, Y_BZ), (X_G, Y_GS), (X_G, y0), (X_S, py[3]), (X_B, py[5]), (HX[0], py[6]),
             (HX[2], py[8]), (BT[0], py[4]), (BT[2], y0), (J1X[0], Y_RAIL), (HX[1], Y_RAIL), (BT[1], Y_RAIL), (BT[3], Y_RAIL)]

# ---------------- holes and windows ----------------
mslot = lambda x, y: unary_union([Point(x, y - 0.2).buffer(M3_D / 2), Point(x, y + SLIDE).buffer(M3_D / 2), box(x - M3_D / 2, y - 0.2, x + M3_D / 2, y + SLIDE)])
m3 = unary_union([mslot(x, y) for x, y in MOUNT])
pin_holes = unary_union([Point(p).buffer(PIN_HOLE / 2) for p in pin.values()])
lead_holes = unary_union([Point(pos).buffer(d / 2) for _, _, leads, _, d, _ in parts for pos, _, _ in leads])
jst_holes = unary_union([Point(c[1]).buffer(JST_HOLE / 2) for c in connections])
male_holes = unary_union([m3, pin_holes, lead_holes, jst_holes])


def pin_window(pos, d, net, ww):
    """Window over the hole plus LAND of the copper beside it (toward the nearest point of its own net)."""
    toward = nearest_points(Point(pos), copper[net])[1]
    t = (toward.x, toward.y)
    k = (d / 2 + HOLE_GAP + LAND) / max(math.dist(pos, t), 1e-6)
    q = (pos[0] + (t[0] - pos[0]) * k, pos[1] + (t[1] - pos[1]) * k)
    return unary_union([LineString([pos, q]).buffer(ww / 2, cap_style=2), Point(pos).buffer(max(ww, d) / 2)])


hole_list = ([(f"pin_{n}", pin[n], PIN_HOLE, USE[n], PIN_WIN) for n in USE]
             + [(f"{ref}_{i}", pos, d, net, PIN_WIN) for ref, _, leads, _, d, _ in parts for i, (pos, net, _) in enumerate(leads)]
             + [(c[0], c[1], JST_HOLE, c[2], JST_WIN) for c in connections])
wins = {}                                   # name -> (shape, net)
for name, pos, d, net, ww in hole_list:
    wins[name] = (pin_window(pos, d, net, ww), net)
for i, j in enumerate(junctions):
    net = [n for n, g in copper.items() if g.contains(Point(j))][0]
    wins[f"jn{i}"] = (Point(j).buffer(0.9), net)
windows = unary_union([w for w, _ in wins.values()])
unused = [n for n in pin if n not in USE]
cover_holes = unary_union([m3] + [Point(pin[n]).buffer(UNUSED_HOLE / 2) for n in unused])

USB_X = cx + USB_DX
outline = unary_union([box(0, 0, W, H).buffer(-3).buffer(3), TAB]) - rect(USB_X, H, 12.0, 2 * 2.7)   # rounded corners, buzzer tab, USB notch
_far = Point(CORNER_C).buffer(CORNER_R, 128)
outline = outline - (box(CORNER_C[0], CORNER_C[1], W + 1, H + 1) - _far)                 # corner cut (base's rounded corner)
module_outline = box(cx - MOD_W / 2, H + MOD_OH - MOD_L, cx + MOD_W / 2, H + MOD_OH)

# ---------------- engraved labels ----------------
fp = FontProperties(family="DejaVu Sans", weight="bold")


def text(s, x, y, rot=0, cap=TEXT_CAP, mirror=False):
    tp = TextPath((0, 0), s, size=cap / 0.73, prop=fp)
    g = None
    for poly in tp.to_polygons():
        if len(poly) < 3:
            continue
        p = Polygon(poly).buffer(0)
        g = p if g is None else g.symmetric_difference(p)
    x0_, y0_, x1_, y1_ = g.bounds
    g = affinity.translate(g, -(x0_ + x1_) / 2, -(y0_ + y1_) / 2)
    if rot:
        g = affinity.rotate(g, rot, origin=(0, 0))
    if mirror:
        g = affinity.scale(g, xfact=-1, origin=(0, 0))
    return affinity.translate(g, x, y)


# cover (outer face): connector reference + what plugs in, a "1" at pin 1, part references
label_list = [("J2 CELL", 5.0, Y_J2 + 3.4, 0, 1.4), ("J3 ESP", 5.0, Y_J3 + 3.4, 0, 1.4),
              ("1", XJ_P + 1.3, Y_J2 - 2.1, 0, 1.3), ("1", XJ_P + 1.3, Y_J3 - 2.1, 0, 1.3),
              ("J1", 13.2, Y_J + 0.3, 0, 1.5), ("+", J1X[1], Y_RAIL, 0, 1.4), ("S", J1X[2], Y_RAIL, 0, 1.4),
              ("J4 HX711", (HX[0] + HX[3]) / 2, Y_J + 5.9, 0, 1.5), ("J5 BTN", (BT[0] + BT[3]) / 2, Y_J + 5.9, 0, 1.5),
              ("1", HX[0] - 1.5, Y_J - 1.9, 0, 1.3), ("1", BT[0] - 1.5, Y_J - 1.9, 0, 1.3),
              ("C1", 1.6, C1_C[1] + 3.6, 90, 1.4), ("R2", 10.9, Y_V2 + 2.3, 0, 1.4), ("R3", 9.1, Y_V + 2.1, 0, 1.4),
              ("BZ1", BZ_C[0], Y_BZ - 4.5, 0, 1.6), ("R1", BT[2] + 2.4, (Y_R1T + Y_R1B) / 2, 90, 1.5), ("GND", 31.0, 6.4, 0, 1.6)]
labels = unary_union([text(s, x, y, r, c) for s, x, y, r, c in label_list])
labels = labels.intersection(outline.buffer(-1.0)) - windows.buffer(0.4) - cover_holes.buffer(0.4)
# male plate (outer face, module side): J references next to each header, mirrored so they read from that side
male_label_list = [("J2", 10.3, Y_J2 + 1.0), ("J3", 10.3, Y_J3 + 1.0), ("J1", J1X[1], Y_J + 3.0),
                   ("J4", (HX[0] + HX[3]) / 2, Y_J + 4.6), ("J5", (BT[0] + BT[3]) / 2, Y_J + 4.6), ("BZ1", BZ_C[0], Y_BZ + 5.0)]
male_labels = unary_union([text(s, x, y, 0, 1.6, mirror=True) for s, x, y in male_label_list])
male_labels = male_labels.intersection(outline.buffer(-1.0)) - male_holes.buffer(0.5)

# ---------------- design-rule checks ----------------
nets = list(copper)
mingap = min(copper[a].distance(copper[b]) for i, a in enumerate(nets) for b in nets[i + 1:])
assert mingap > 0.8, mingap
for n in unused:
    d = allcu.distance(Point(pin[n]))
    assert d > UNUSED_HOLE / 2 + CLEAR + 0.35, (n, d)


def check_beside(pos, d, net, ref):
    hole = Point(pos).buffer(d / 2, 64)
    assert hole.intersection(allcu).area < 1e-6, f"{ref}: hole cuts copper"
    assert copper[net].distance(hole) <= HOLE_GAP + 0.05, f"{ref}: too far from {net} ({copper[net].distance(hole):.2f})"
    for n, c in copper.items():
        if n != net:
            assert c.distance(hole) >= 0.5, f"{ref}: too close to {n} ({c.distance(hole):.2f})"


for name, pos, d, net, ww in hole_list:
    check_beside(pos, d, net, name)
assert male_holes.intersection(allcu).area < 1e-6, "a hole crosses a ridge"
for name, (w, net) in wins.items():
    assert w.intersects(copper[net]), name
    for other in nets:
        if other != net:
            assert not w.intersects(copper[other]), (name, other)
for name, pos, d, net, ww in hole_list:
    w = wins[name][0]
    assert w.contains(Point(pos).buffer(d / 2 - 0.01)), (name, "window does not uncover the hole")
    assert w.intersection(copper[net]).area >= 1.2, (name, "too little copper in the window", w.intersection(copper[net]).area)
assert len({c[0] for c in connections}) == len(connections)
hole_pts = [c[1] for c in connections] + [pos for _, _, leads, _, _, _ in parts for pos, _, _ in leads] + list(pin.values())
for i, a in enumerate(hole_pts):
    for b in hole_pts[i + 1:]:
        assert math.dist(a, b) > 2.0 - 1e-6, (a, b)
bodies = []
for ref, val, leads, body, d, _ in parts:
    assert len({net for _, net, _ in leads}) == len(leads), ref
    bodies.append((ref, body))
for ref, comp, xs, y, body in headers:
    for a, b in zip(xs, xs[1:]):
        assert abs(abs(a - b) - JST_P) < 1e-6, ref
    bodies.append((ref, body))
for i, (ref, body) in enumerate(bodies):
    assert not body.intersects(module_outline), ref
    for x, y in MOUNT:
        assert body.distance(Point(x, y)) > M3_HEAD_R + 0.2, (ref, body.distance(Point(x, y)))
    assert outline.buffer(0.5).contains(body), ref
    for rb, b in bodies[i + 1:]:
        assert body.distance(b) >= (1.0 if ref[0] == "J" and rb[0] == "J" else 0.0) and not body.intersects(b), (ref, rb)
for ref, val, leads, body, d, _ in parts:
    if ref == "C1":
        assert abs(math.dist(leads[0][0], leads[1][0]) - CAP_SPACING) < 1e-6
    if ref == "BZ1":
        assert abs(math.dist(leads[0][0], leads[1][0]) - BZ_SPACING) < 1e-6
    if ref[0] in "RC":                       # keep parts away from the module (it sits right beside them)
        keep = 2.5 if ref == "C1" else MOD_KEEP
        assert body.distance(module_outline) >= keep - 1e-6, (ref, "too close to the module", body.distance(module_outline))
        for pos, _, _ in leads:
            assert Point(pos).buffer(d / 2).distance(module_outline) >= keep - 1e-6, (ref, "lead too close to the module")
    if ref.startswith("R"):
        assert math.dist(leads[0][0], leads[1][0]) >= 7.62 - 1e-6, ref
for x, y in MOUNT:
    assert allcu.distance(Point(x, y)) > M3_HEAD_R + 0.4, (x, y, allcu.distance(Point(x, y)))
    assert outline.buffer(0.4).contains(mslot(x, y).buffer(M3_HEAD_R - M3_D / 2)), ("screw head off the board", x, y)
for x, y in SUPPORT:                         # the post presses on the cover: clear of windows, holes and pin tails
    assert outline.buffer(-0.3).contains(Point(x, y).buffer(SUPPORT_R)), ("support off the board", x, y)
    assert Point(x, y).distance(unary_union([windows, male_holes, cover_holes])) > SUPPORT_R + 0.3, ("support", x, y)
assert outline.buffer(-0.8).contains(allcu), "copper too close to the board edge"
assert not module_outline.intersects(m3), "screw under the module"
pieces = []
for n, segs in routes.items():
    tot = 0
    for a, b, w in segs:
        L = math.dist(a, b) + w
        pieces.append((n, w, L))
        assert L <= TAPE_W, (n, L)
        tot += math.dist(a, b)
    if n not in ("GND", "BUZ"):              # these two are cut in pieces joined under a window
        assert tot + segs[0][2] <= TAPE_W, (n, tot)

# ---------------- meshes ----------------
def extrude(geom, z0, z1):
    """shapely (Multi)Polygon -> manifold3d solid (robust with many holes)."""
    from manifold3d import CrossSection, FillRule
    geom = geom.buffer(0)
    polys = list(geom.geoms) if geom.geom_type == "MultiPolygon" else [geom]
    rings = []
    for p in polys:
        if p.area < 0.01:
            continue
        rings.append([tuple(c) for c in p.exterior.coords[:-1]])
        rings += [[tuple(c) for c in r.coords[:-1]] for r in p.interiors]
    return CrossSection(rings, FillRule.EvenOdd).extrude(z1 - z0).translate((0, 0, z0))


def solid(layers):
    from manifold3d import Manifold, OpType
    m = Manifold.batch_boolean([extrude(g, a, b) for g, a, b in layers], OpType.Add).to_mesh()
    t = trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=False)
    assert t.is_watertight
    return t


NETCOL = {"GND": "#3a3a3a", "BAT": "#d62728", "3V3": "#ff7f0e"}
NETNAME = {"BAT": "BAT+ (battery, 3.0-4.2 V)", "LEDA": "LED+ (after R1)"}
col = lambda n: NETCOL.get(n, "#b87333")
COLNAME = {v: k for k, v in WIRE.items()}
assert len(COLNAME) == len(WIRE), "two wire names share a colour"
assert all(c[5] in COLNAME for c in connections), "wire colour not in WIRE"


if __name__ == "__main__":
    os.chdir(HERE)
    e = 0.02
    grooves = allcu.buffer(CLEAR, join_style=2)
    male = solid([(outline - male_holes - male_labels, 0, TEXT_D),          # J references engraved on the outer face
                  (outline - male_holes, TEXT_D - e, BASE_T),
                  (allcu, BASE_T - e, BASE_T + RIDGE_H)])                   # ridges stay whole: no hole crosses them
    open_ = unary_union([windows, cover_holes])
    female = solid([(outline - grooves - open_, 0, GROOVE_D),
                    (outline - open_, GROOVE_D - e, FEMALE_T - TEXT_D),
                    (outline - open_ - labels, FEMALE_T - TEXT_D - e, FEMALE_T)])
    female.apply_transform(trimesh.transformations.rotation_matrix(np.pi, (0, 1, 0)))
    female.apply_translation(-female.bounds[0])
    male.export(f"{NAME}_male.stl")
    female.export(f"{NAME}_female.stl")
    print("male", male.extents.round(2), "watertight", male.is_watertight, "| female", female.extents.round(2), "watertight", female.is_watertight)
    print(f"minimum copper gap between nets: {mingap:.2f} mm")
    for n, segs in routes.items():
        print(f"  {n:6s} path {sum(math.dist(a, b) for a, b, _ in segs):5.1f} mm in {len(segs)} strip(s)")
    print("strip cut list (width x length):")
    for n, w, L in pieces:
        print(f"  {n:6s} {w:.1f} x {L:.1f}")

    # ------------- drawings -------------
    halo = [pe.withStroke(linewidth=2.2, foreground="white")]
    PURPLE, TEAL = "#6a1b9a", "#00796b"

    def draw_geom(ax, g, **kw):
        gs = list(g.geoms) if hasattr(g, "geoms") else [g]
        for p in gs:
            ax.add_patch(MPoly(np.array(p.exterior.coords), **kw))
            for r in p.interiors:
                ax.add_patch(MPoly(np.array(r.coords), fc="white", ec=kw.get("ec", "none"), lw=kw.get("lw", 0), zorder=kw.get("zorder", 1) + 0.1))

    def board(ax, faint=False):
        draw_geom(ax, outline, fc="#f4f1e8", ec="#555", lw=1.0, zorder=1)
        for n, g in copper.items():
            draw_geom(ax, g, fc=col(n), ec="none", alpha=0.30 if faint else 0.9, zorder=2)
        draw_geom(ax, module_outline, fc="none", ec="#1565c0", lw=1.0, ls="--", zorder=6)
        for x, y in MOUNT:
            draw_geom(ax, mslot(x, y), fc="white", ec="#555", lw=0.8, zorder=5)
        for x, y in SUPPORT:
            ax.add_patch(Circle((x, y), SUPPORT_R, fc="none", ec="#555", lw=0.8, ls=":", zorder=5))
        for n, (x, y) in pin.items():
            ax.add_patch(Circle((x, y), PIN_HOLE / 2, fc="#222" if n in USE else "white", ec="#222", lw=0.6, zorder=7))
        for ref, val, leads, body, d, _ in parts:
            draw_geom(ax, body, fc="none", ec=PURPLE, lw=1.1, ls="--", zorder=6)
            for pos, net, mark in leads:
                ax.add_patch(Circle(pos, d / 2, fc=PURPLE, ec="#222", lw=0.4, zorder=7))
        for ref, comp, xs, y, body in headers:
            draw_geom(ax, body, fc="none", ec=TEAL, lw=1.1, ls="--", zorder=6)
            ax.add_patch(Rectangle((xs[0] - 0.9, y - 0.9), 1.8, 1.8, fc="none", ec=TEAL, lw=1.0, zorder=8))   # pin 1

    def part_tags(ax, small=False):
        fs = 7 if small else 7.5
        tags = {"J1": (J1X[1], Y_RAIL - 3.0, "J1 servo − + S", "center"),
                "C1": (C1_C[0], C1_C[1] - 2.6, "C1\n1000µF", "center"),
                "R2": ((R2B[0] + R2V[0]) / 2, Y_V2 + 2.4, "R2 100k", "center"), "R3": ((R3G[0] + R3V[0]) / 2, Y_V + 2.0, "R3 100k", "center"),
                "R1": (BT[2] + 2.0, (Y_R1T + Y_R1B) / 2, "R1\n68Ω", "left"), "BZ1": (BZ_C[0], Y_BZ + 4.5, "BZ1 piezo 22 mm", "center")}
        for ref, (x, y, t, ha) in tags.items():
            ax.text(x, y, t, ha=ha, va="center", fontsize=fs, color=PURPLE, fontweight="bold", path_effects=halo, zorder=11)
        ax.text(C1P[0] + 0.8, C1P[1] + 0.6, "+", fontsize=10, color="#d62728", fontweight="bold", path_effects=halo, zorder=11)
        short = {"J2": "J2 cell", "J3": "J3 ESP bat", "J4": "J4 HX711", "J5": "J5 button"}
        for ref, comp, xs, y, body in headers:
            b = body.bounds
            ax.text((b[0] + b[2]) / 2, b[3] + 0.8, short[ref], ha="center", va="center",
                    fontsize=fs - 1.0, color=TEAL, fontweight="bold", path_effects=halo, zorder=11)

    # ---- board view (pad map)
    fig, ax = plt.subplots(figsize=(11, 12))
    board(ax)
    for name, (w, net) in wins.items():
        draw_geom(ax, w, fc="none", ec="#00a0c0", lw=0.9, zorder=8)
    for n, (x, y) in pin.items():
        left = x < cx
        used = n in USE
        nm = SILK.get(n, n.replace("IO", ""))
        lab = (f"{USE[n]} = " if used and USE[n] not in ("GND", "3V3") else "") + (nm if n in SILK else "GPIO" + nm)
        ax.text(-2.0 if left else W + 2.0, y, lab, ha="right" if left else "left", va="center",
                fontsize=8, color="#111" if used else "#aaa", fontweight="bold" if used else "normal")
        ax.plot([0 if left else x + 1.0, x - 1.0 if left else W], [y, y], color="#111" if used else "#ccc", lw=0.5, ls=":", zorder=3)
    for c in connections:
        pid, (x, y), net, comp, term, wc, lab = c
        ax.add_patch(Circle((x, y), JST_HOLE / 2, fc=TEAL, ec="#111", lw=0.5, zorder=9))
    # pin tables of the JST headers, beside the board
    for k, (ref, comp, xs, y, body) in enumerate(headers):
        rows = [c for c in connections if c[0].startswith(ref + ".")]
        txt = f"{ref} → {comp}\n" + "\n".join(f"  pin {c[0][-1]}: {c[6]:3s} ({c[4]}){'  ' + GPIO[c[2]] if c[2] in GPIO else ''}" for c in rows)
        tx, ty = ((-30, 22 - 9 * k) if k < 2 else (W + 3, 6 - 14 * (k - 2)))
        ax.text(tx, ty, txt, fontsize=7.2, family="monospace", va="top", color=TEAL)
    part_tags(ax)
    ax.text(cx, H - 30, "LOLIN32 Lite\n(on the OTHER side,\ncomponents up,\nUSB-C at this end ↑,\nsticks out 1.6 mm)", ha="center", va="center", fontsize=8, color="#1565c0", path_effects=halo, zorder=11)
    ax.text(USB_X, H + 1.2, "USB-C", ha="center", fontsize=8, color="#1565c0")
    for (x, y) in MOUNT:
        ax.text(x, y + (3.6 if y > 20 else -3.4), "M3", ha="center", fontsize=7, color="#555", path_effects=halo, zorder=11)
    for (x, y) in SUPPORT:
        ax.text(x, y, "support\n(no screw)", ha="center", va="center", fontsize=6, color="#555", path_effects=halo, zorder=11)
    from matplotlib.lines import Line2D
    ax.legend(handles=[Rectangle((0, 0), 1, 1, fc=col("GND")), Rectangle((0, 0), 1, 1, fc=col("BAT")), Rectangle((0, 0), 1, 1, fc=col("3V3")),
                       Rectangle((0, 0), 1, 1, fc=col("x")), Line2D([], [], color="#00a0c0"), Line2D([], [], color="#1565c0", ls="--"),
                       Line2D([], [], color=PURPLE, ls="--"), Line2D([], [], color=TEAL, ls="--"), Rectangle((0, 0), 1, 1, fc="none", ec=TEAL)],
              labels=["GND", "BAT+ (battery)", "3V3", "signal", "solder window in the cover", "module outline", "on-board part body (other side)",
                      "JST PH header body (other side)", "JST pin 1"],
              loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8, frameon=False)
    draw_geom(ax, labels, fc="#9aa0a6", ec="none", alpha=0.55, zorder=4)
    ax.text(-30, -4, "grey text = labels engraved on the cover\nholes sit BESIDE the copper: solder pin + copper together", fontsize=7.5, color="#777")
    ax.set_xlim(-32, W + 32); ax.set_ylim(-26, H + 4); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("Feeder PCB (LOLIN32 Lite) – board view, seen from the COVER side", fontsize=11)
    plt.savefig(f"{NAME}_padmap.png", dpi=260, bbox_inches="tight"); plt.close()

    # ---- connected view
    fig, ax = plt.subplots(figsize=(15, 12))
    board(ax, faint=True)
    part_tags(ax, small=True)
    ax.text(cx, H - 30, "LOLIN32 Lite\nplugs in from the other side\n(not wires: header pins)", ha="center", va="center", fontsize=8, color="#1565c0", path_effects=halo, zorder=11)
    ax.text(cx + 10, -36.5, "On-board parts (purple) are soldered directly. JST PH headers (teal) are soldered the same way; the cables plug in on the module side.",
            ha="center", fontsize=7.5, color=PURPLE)

    def comp_box(x, y, w, h, title, terms, side):
        ax.add_patch(Rectangle((x, y), w, h, fc="#eef3f8", ec="#333", lw=1.0, zorder=3))
        ax.text(x + w / 2, y + h + 1.0, title, ha="center", va="bottom", fontsize=9, fontweight="bold")
        pts = {}
        for i, t in enumerate(terms):
            tx = x + w if side == "right" else x
            ty = y + h * (len(terms) - i - 0.5) / len(terms)
            ax.text(tx + (-1.2 if side == "right" else 1.2), ty, t, ha="right" if side == "right" else "left", va="center", fontsize=8)
            pts[t] = (tx, ty)
        return pts

    holder = comp_box(-46, 58.0, 20, 9.0, "18650 holder (J2)", ["+", "−"], "right")
    esp = comp_box(-46, 36.0, 20, 9.0, "LOLIN32 battery pads\n(JST socket removed) (J3)", ["+", "−"], "right")
    srv = comp_box(-46, 10.0, 20, 12.0, "Servo plug\n(onto J1)", ["− brown", "+ red", "S orange"], "right")
    BX = W + 20
    btn = comp_box(BX, 40.0, 22, 18.0, "22 mm button (J5)\n(switch + red LED)", ["LED−", "LED+", "C", "NO"], "left")
    hx = comp_box(BX, 12.0, 22, 18.0, "HX711 board (J4)\n(in the scale pan)", ["VCC", "DT", "GND", "SCK"], "left")
    ax.add_patch(Rectangle((BX + 30, 12.0), 18, 18, fc="#f0f0f0", ec="#999", lw=0.8, zorder=3))
    ax.text(BX + 39, 21.0, "Load cell\n4 wires to the\nHX711, not\non this board", ha="center", va="center", fontsize=7, color="#777")
    ax.plot([BX + 22, BX + 30], [21, 21], color="#999", lw=2.5, zorder=2)
    term = {"18650 holder": holder, "LOLIN32 battery pads": esp, "HX711 board": hx, "22 mm button": btn}
    right = sorted([c for c in connections if c[1][0] > cx], key=lambda c: c[1][0])
    routes_draw = {}
    for r, c in enumerate(right):                     # leftmost pin: lowest lane, innermost terminal -> no crossings
        pid, (x, y) = c[0], c[1]
        tx, ty = term[c[3]][c[4]]
        yl, xl = -19.0 - 1.6 * (len(right) - 1 - r), BX - 3.0 - 1.0 * r
        routes_draw[pid] = ([x, x, xl, xl, tx], [y, yl, yl, ty, ty])
    # left side: each pair leaves to the left above (+) and below (−) its row
    lane = {"J2.1": -2.0, "J2.2": -4.0, "J3.1": -6.0, "J3.2": -8.0}
    for pid, (x, y), net, comp, t, wc, lab in connections:
        if pid not in lane:
            continue
        tx, ty = term[comp][t]
        ye = y + (1.3 if t == "+" else -1.3)
        routes_draw[pid] = ([x, x, lane[pid], lane[pid], tx], [y, ye, ye, ty, ty])
    for pid, (x, y), net, comp, t, wc, lab in connections:
        px, py_ = routes_draw[pid]
        tx, ty = px[-1], py_[-1]
        ax.plot(px, py_, color=wc, lw=1.6, zorder=8, solid_joinstyle="round", path_effects=[pe.withStroke(linewidth=2.8, foreground="white")])
        ax.add_patch(Circle((x, y), JST_HOLE / 2 + 0.25, fc=wc, ec="#111", lw=0.6, zorder=9))
        if x > cx:
            ax.text(x, y + 1.4, pid, fontsize=5.5, fontweight="bold", ha="center", rotation=90, va="bottom", path_effects=halo, zorder=12)
        else:
            ax.text(x + 1.0, y + (0.9 if t == "+" else -1.6), pid, fontsize=6, fontweight="bold", ha="left", path_effects=halo, zorder=12)
        ax.text(tx + (-6.0 if tx < 0 else 0.8), ty + 1.0, pid, fontsize=7, fontweight="bold", path_effects=halo, zorder=12)
    order = ["− brown", "+ red", "S orange"]
    for (lead, tname, wc) in (((J1X[0], Y_J), "− brown", WIRE["brown"]), ((J1X[1], Y_J), "+ red", WIRE["red"]), ((J1X[2], Y_J), "S orange", WIRE["orange"])):
        tx, ty = srv[tname]
        k = order.index(tname)
        xa = -6.8 - 1.6 * k
        ya = Y_J - 4.5 - 1.4 * k
        ax.plot([tx, xa, xa, lead[0], lead[0]], [ty, ty, ya, ya, lead[1]], color=wc, lw=1.6, zorder=8, ls=(0, (4, 1.5)),
                path_effects=[pe.withStroke(linewidth=2.8, foreground="white")])
    ax.text(-36, 7.5, "plug pushes straight onto J1\n(dashed: plug pin → header pin)", ha="center", va="top", fontsize=7, color="#444")
    tbl = "CABLES  (connector pin → net → goes to → colour → GPIO)\n" + "\n".join(
        f"  {pid:5s} {NETNAME.get(net, net)[:4]:4s} → {comp}: {t:4s} {COLNAME[wc]:8s} {GPIO.get(net, '')}"
        for pid, pos, net, comp, t, wc, lab in connections)
    tbl += "\n\nON-BOARD PARTS  (body on the module side)\n" + "\n".join(
        f"  {ref:3s} {val:34s} " + " / ".join(f"{NETNAME.get(n, n)}{('(' + m + ')') if m and m not in ('S',) else ''}" for _, n, m in leads)
        for ref, val, leads, _, _, _ in parts)
    tbl += "\n  U1  WEMOS LOLIN32 Lite                  USB-C at the notch end, 1.6 mm past the edge"
    tbl += "\n\nJST PH (2.0 mm): 2 × 2-pin (J2, J3) + 2 × 4-pin (J4, J5) straight headers B2B-PH-K-S / B4B-PH-K-S + matching cables."
    tbl += "\nPre-crimped cables have no fixed colour order: check each one against this table before powering up."
    ax.text(-46, -40, tbl, fontsize=7.4, family="monospace", va="top")
    ax.set_xlim(-50, W + 72); ax.set_ylim(-106, H + 8); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("Feeder PCB (LOLIN32 Lite) – connected view, cover side up: what plugs into each connector", fontsize=11)
    plt.savefig(f"{NAME}_connected.png", dpi=240, bbox_inches="tight"); plt.close()

    # ---- connected view from the TOP: module side up, as you see it looking down into the base.
    # Exactly the connected view mirrored in x (text kept readable); copper is hidden between the plates.
    from shapely import affinity
    MX = lambda g: affinity.scale(g, xfact=-1, yfact=1, origin=(W / 2, 0))
    mx = lambda x: W - x
    fig, ax = plt.subplots(figsize=(15, 12))
    draw_geom(ax, MX(outline), fc="#f4f1e8", ec="#555", lw=1.0, zorder=1)
    for x, y in MOUNT:
        draw_geom(ax, MX(mslot(x, y)), fc="white", ec="#555", lw=0.8, zorder=5)
        ax.text(mx(x), y + (3.6 if y > 20 else -3.4), "M3", ha="center", fontsize=7, color="#555", path_effects=halo, zorder=11)
    for x, y in SUPPORT:
        ax.add_patch(Circle((mx(x), y), SUPPORT_R, fc="none", ec="#555", lw=0.8, ls=":", zorder=5))
    draw_geom(ax, MX(module_outline), fc="#dbe7f5", ec="#1565c0", lw=1.2, zorder=6)
    ax.text(mx(cx), H - 24, "LOLIN32 Lite\n(components up)", ha="center", va="center", fontsize=9, color="#1565c0", fontweight="bold", path_effects=halo, zorder=11)
    ax.text(mx(USB_X), H + MOD_OH + 1.2, "USB-C  ↑  back wall of the base", ha="center", va="bottom", fontsize=8.5, color="#1565c0", fontweight="bold")
    for ref, val, leads, body, d, _ in parts:
        draw_geom(ax, MX(body), fc="#efe3f5", ec=PURPLE, lw=1.0, zorder=7)
        if ref == "J1":
            continue                                    # labelled below ("J1 servo S + -")
        c = body.centroid
        ax.text(mx(c.x), c.y, f"{ref}\n{val.split()[0]}", ha="center", va="center", fontsize=6.5, color=PURPLE, fontweight="bold", path_effects=halo, zorder=11)
    short = {"J2": "J2 cell", "J3": "J3 ESP bat", "J4": "J4 HX711", "J5": "J5 button"}
    for ref, comp, xs, y, body in headers:
        draw_geom(ax, MX(body), fc="#d7efe9", ec=TEAL, lw=1.1, zorder=7)
        b = MX(body).bounds
        if ref in ("J4", "J5"):                         # pin ids stand above these: name below the socket
            ax.text((b[0] + b[2]) / 2, b[1] - 1.0, short[ref], ha="center", va="top", fontsize=6.5, color=TEAL, fontweight="bold", path_effects=halo, zorder=11)
    ax.text(mx(J1X[1]), Y_RAIL - 3.0, "J1 servo  S + −", ha="center", va="center", fontsize=6.5, color=PURPLE, fontweight="bold", path_effects=halo, zorder=11)

    def comp_box_t(x, y, w, h, title, terms, side):
        ax.add_patch(Rectangle((x, y), w, h, fc="#eef3f8", ec="#333", lw=1.0, zorder=3))
        ax.text(x + w / 2, y + h + 1.0, title, ha="center", va="bottom", fontsize=9, fontweight="bold")
        pts = {}
        for i, t in enumerate(terms):
            tx = x + w if side == "right" else x
            ty = y + h * (len(terms) - i - 0.5) / len(terms)
            ax.text(tx + (-1.2 if side == "right" else 1.2), ty, t, ha="right" if side == "right" else "left", va="center", fontsize=8)
            pts[t] = (tx, ty)
        return pts
    # every box of the cover-side view, mirrored: left ones go right and the other way round
    holder_t = comp_box_t(mx(-26), 58.0, 20, 9.0, "18650 holder (J2)", ["+", "−"], "left")
    esp_t = comp_box_t(mx(-26), 36.0, 20, 9.0, "LOLIN32 battery pads\n(JST socket removed) (J3)", ["+", "−"], "left")
    srv_t = comp_box_t(mx(-26), 10.0, 20, 12.0, "Servo plug\n(onto J1)", ["− brown", "+ red", "S orange"], "left")
    btn_t = comp_box_t(mx(BX + 22), 40.0, 22, 18.0, "22 mm button (J5)\n(switch + red LED)", ["LED−", "LED+", "C", "NO"], "right")
    hx_t = comp_box_t(mx(BX + 22), 12.0, 22, 18.0, "HX711 board (J4)\n(in the scale pan)", ["VCC", "DT", "GND", "SCK"], "right")
    ax.add_patch(Rectangle((mx(BX + 48), 12.0), 18, 18, fc="#f0f0f0", ec="#999", lw=0.8, zorder=3))
    ax.text(mx(BX + 39), 21.0, "Load cell\n4 wires to the\nHX711, not\non this board", ha="center", va="center", fontsize=7, color="#777")
    ax.plot([mx(BX + 22), mx(BX + 30)], [21, 21], color="#999", lw=2.5, zorder=2)
    term_t = {"18650 holder": holder_t, "LOLIN32 battery pads": esp_t, "HX711 board": hx_t, "22 mm button": btn_t}
    for pid, (x, y), net, comp, t, wc, lab in connections:
        px, py_ = routes_draw[pid]
        px = [mx(v) for v in px]
        ttx, tty = term_t[comp][t]
        px[-1], py_ = ttx, list(py_[:-1]) + [tty]
        py_[-2] = tty
        ax.plot(px, py_, color=wc, lw=1.6, zorder=8, solid_joinstyle="round", path_effects=[pe.withStroke(linewidth=2.8, foreground="white")])
        ax.add_patch(Circle((mx(x), y), JST_HOLE / 2 + 0.25, fc=wc, ec="#111", lw=0.6, zorder=9))
        if x > cx:
            ax.text(mx(x), y + 1.4, pid, fontsize=5.5, fontweight="bold", ha="center", rotation=90, va="bottom", path_effects=halo, zorder=12)
        else:
            ax.text(mx(x) - 1.0, y + (0.9 if t == "+" else -1.6), pid, fontsize=6, fontweight="bold", ha="right", path_effects=halo, zorder=12)
        ax.text(ttx + (-6.0 if ttx < 0 else 0.8), tty + 1.0, pid, fontsize=7, fontweight="bold", path_effects=halo, zorder=12)
    for (lead, tname, wc) in (((J1X[0], Y_J), "− brown", WIRE["brown"]), ((J1X[1], Y_J), "+ red", WIRE["red"]), ((J1X[2], Y_J), "S orange", WIRE["orange"])):
        tx, ty = srv_t[tname]
        k = order.index(tname)
        xa = mx(-6.8 - 1.6 * k)
        ya = Y_J - 4.5 - 1.4 * k
        ax.plot([tx, xa, xa, mx(lead[0]), mx(lead[0])], [ty, ty, ya, ya, lead[1]], color=wc, lw=1.6, zorder=8, ls=(0, (4, 1.5)),
                path_effects=[pe.withStroke(linewidth=2.8, foreground="white")])
    ax.text(mx(-36), 7.5, "plug pushes straight onto J1\n(dashed: plug pin → header pin)", ha="center", va="top", fontsize=7, color="#444")
    ax.text(mx(cx) - 10, -36.5, "Seen from the module side: LOLIN32, part bodies (purple) and JST sockets (teal) face you; the copper is hidden between the plates.",
            ha="center", fontsize=7.5, color=PURPLE)
    ax.text(mx(W + 72), -40, tbl, fontsize=7.4, family="monospace", va="top")
    ax.set_xlim(mx(W + 72), mx(-50)); ax.set_ylim(-106, H + 8); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("Feeder PCB (LOLIN32 Lite) – connected view from the TOP (module side up, as installed in the base)", fontsize=11)
    plt.savefig(f"{NAME}_connected_top.png", dpi=240, bbox_inches="tight"); plt.close()

    # ---- the same cable table as JSON, for the wiring page: colours come from WIRE, so pictures and page agree
    cables = [{"pin": pid, "net": net, "to": comp, "terminal": t, "colour": COLNAME[wc], "hex": wc, "gpio": GPIO.get(net, "")}
              for pid, pos, net, comp, t, wc, lab in connections]
    cables += [{"pin": f"J1.{i + 1}", "net": n, "to": "Servo plug", "terminal": t, "colour": c, "hex": WIRE[c], "gpio": GPIO.get(n, "")}
               for i, (n, t, c) in enumerate([("GND", "−", "brown"), ("BAT", "+", "red"), ("SERVO", "S", "orange")])]
    loadcell = [{"from": f"load cell {c}", "to": f"HX711 {t}", "colour": c, "hex": WIRE[c]}
                for c, t in [("red", "E+"), ("black", "E−"), ("white", "A−"), ("green", "A+")]]
    with open(f"{NAME}_wires.json", "w") as f:
        json.dump({"palette": WIRE, "cables": cables, "not_on_board": loadcell}, f, indent=1, ensure_ascii=False)

    # ---- 1:1 cutting template, A4
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 210); ax.set_ylim(0, 297); ax.axis("off")
    ax.text(15, 284, "Feeder PCB (LOLIN32 Lite) – copper cutting template, print at 100 % (no scaling)", fontsize=11, fontweight="bold")
    ax.add_patch(Rectangle((15, 272), 50, 3, fc="#111")); ax.text(68, 272.3, "check: this bar must measure exactly 50 mm", fontsize=9)
    ox, oy = 20, 180
    ax.text(ox, oy + H + 4, "Assembled layout (cover side)", fontsize=10, fontweight="bold")
    draw_geom(ax, affinity.translate(outline, ox, oy), fc="none", ec="#777", lw=0.6, zorder=1)
    for n, g in copper.items():
        draw_geom(ax, affinity.translate(g, ox, oy), fc=col(n), ec="#111", lw=0.3, alpha=0.9, zorder=2)
    for _, pos, d, _, _ in hole_list:
        ax.add_patch(Circle((pos[0] + ox, pos[1] + oy), d / 2, fc="white", ec="#111", lw=0.3, zorder=3))
    ax.text(ox + W + 8, oy + H - 2, "Every trace is made of plain rectangles.\nOverlap them at the corners and solder the\noverlap through the round window there.\n\n"
            "No hole goes through the copper: the pins\ncome up beside the strips (white circles)\nand are soldered to them in the windows.\n\n"
            "GND = dark, BAT+ = red, 3V3 = orange,\nsignals = copper.\n\nThe GND spine is two pieces (it is longer\nthan the tape): overlap them at the window\nhalfway down.",
            fontsize=8.5, va="top")
    ax.text(15, 168, "Strips to cut (width × length, mm)", fontsize=10, fontweight="bold")
    x, y = 15, 158
    for n, w, L in sorted(pieces, key=lambda p: -p[2]):
        if x + L > 195:
            x, y = 15, y - 11
        ax.add_patch(Rectangle((x, y), L, w, fc=col(n), ec="#111", lw=0.4))
        ax.text(x, y - 3.4, f"{n}  {w:.1f} × {L:.1f}", fontsize=7)
        x += L + 6
    plt.savefig(f"{NAME}_cut_template.pdf"); plt.close()
    print("written:", [f for f in sorted(os.listdir(HERE)) if f.startswith(NAME)])
