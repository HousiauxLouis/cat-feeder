"""
DIY copper PCB for the cat feeder: ESP32-C3 SuperMini carrier (two 3D-printed plates clamping copper tape).
Generates: feeder_pcb_male.stl, feeder_pcb_female.stl, feeder_pcb_padmap.png, feeder_pcb_connected.png,
           feeder_pcb_cut_template.pdf
Coordinates: mm, TOP VIEW = COVER SIDE. The module sits on the other side, so its pin columns are mirrored here.
"""
import math
import numpy as np, trimesh
from shapely.geometry import LineString, Point, box, Polygon
from shapely.ops import unary_union
from shapely import affinity
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly, Rectangle, Circle
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties
import matplotlib.patheffects as pe

NAME = "feeder_pcb"

# ---------------- parameters (mm) ----------------
W, H = 43.0, 44.0            # board. 43 wide = the two base bosses (35 mm apart) + 4 mm each side
TAPE_W = 50.0                # widest copper piece you can cut (tape width)
W_SIG, W_ADJ, W_GND = 2.2, 1.7, 3.0
CLEAR = 0.20                 # groove clearance per side
BASE_T, RIDGE_H = 1.6, 0.8
GROOVE_D, FEMALE_T = 0.9, 2.0
PIN_HOLE, LEAD_HOLE, WIRE_HOLE = 1.5, 1.2, 1.5
UNUSED_HOLE = 1.7
M3_D, M3_SLOT = 3.4, 1.0     # mounting holes are slots +-1 mm along y (lets the USB port meet the wall hole)
M3_HEAD_R = 3.0
TEXT_CAP, TEXT_D = 1.8, 0.4
PITCH = 2.54
ROW_SPACING = 15.24          # between the two pin columns of the SuperMini
MOD_L, MOD_W = 22.52, 18.0   # module outline
PIN1_FROM_USB_EDGE = 2.37    # first pin centre from the USB end of the module PCB
MOD_TOP_MARGIN = 0.5         # board edge beyond the module's USB end
CAP_SPACING, CAP_D = 5.0, 10.0   # C1 electrolytic: lead spacing and can diameter (1000 uF 10 mm; 470 uF 8 mm also fits)

cx = W / 2
xL, xR = cx - ROW_SPACING / 2, cx + ROW_SPACING / 2
y1 = H - MOD_TOP_MARGIN - PIN1_FROM_USB_EDGE
py = [y1 - PITCH * k for k in range(8)]
# module seen from the COVER side (mirrored): left column here = the 5V/GND/3V3 side
LEFT = ["5V", "GND", "3V3", "IO4", "IO3", "IO2", "IO1", "IO0"]
RIGHT = ["IO5", "IO6", "IO7", "IO8", "IO9", "IO10", "IO20", "IO21"]
pin = {n: (xL, py[k]) for k, n in enumerate(LEFT)}
pin.update({n: (xR, py[k]) for k, n in enumerate(RIGHT)})
USE = {"5V": "5V", "GND": "GND", "3V3": "3V3", "IO1": "SERVO", "IO0": "BTN", "IO5": "DT", "IO7": "SCK"}   # module pin -> net
GPIO = {"SERVO": "GPIO1", "BTN": "GPIO0", "DT": "GPIO5", "SCK": "GPIO7"}

# mounting screws: top pair sits exactly over the two M3 inserts of the base (35 mm apart, 5.33 mm past pin 1)
MOUNT = [(4.0, y1 - 5.33), (W - 4.0, y1 - 5.33), (4.0, 3.6), (W - 4.0, 3.6)]

# ---------------- routing: net -> list of straight strips (p0, p1, width) ----------------
Y_RAIL, Y_HDR, Y_END = 8.6, 12.0, 12.2
X_5V = 8.4                       # servo header: GND / V+ / S at 2.54 pitch around this
X_S = X_5V + PITCH + 0.25        # outer strips of the header are offset 0.25 mm away from the middle one
X_G = X_5V - PITCH - 0.25
X_CAPN = X_5V - CAP_SPACING
Y_CAP = 22.5
X_3V3, X_SCK, X_DT = xL + 3.2, xR - 3.2, xR + 3.2
routes = {
    "5V":    [(pin["5V"], (X_5V, py[0]), W_ADJ), ((X_5V, py[0]), (X_5V, Y_HDR), W_ADJ)],
    "3V3":   [(pin["3V3"], (X_3V3, py[2]), W_ADJ), ((X_3V3, py[2]), (X_3V3, 15.0), W_ADJ)],
    "SERVO": [(pin["IO1"], (X_S, py[6]), W_ADJ), ((X_S, py[6]), (X_S, Y_HDR), W_ADJ)],
    "BTN":   [(pin["IO0"], (xL, Y_END), W_ADJ)],
    "DT":    [(pin["IO5"], (X_DT, py[0]), W_SIG), ((X_DT, py[0]), (X_DT, Y_END), W_SIG)],
    "SCK":   [(pin["IO7"], (X_SCK, py[2]), W_SIG), ((X_SCK, py[2]), (X_SCK, Y_END), W_SIG)],
    "GND":   [(pin["GND"], (cx, py[1]), W_ADJ),                 # module GND pin -> spine
              ((cx, py[1]), (cx, Y_RAIL), W_GND),               # spine
              ((2.7, Y_RAIL), (W - 2.7, Y_RAIL), W_GND),        # rail
              ((X_G, Y_RAIL), (X_G, Y_HDR), W_ADJ),             # stub to the servo header's GND pin
              ((X_CAPN, Y_RAIL), (X_CAPN, Y_CAP), W_SIG)],      # stub to the capacitor's - lead
}
strip = lambda a, b, w: LineString([a, b]).buffer(w / 2, cap_style=3, join_style=2)
copper = {n: unary_union([strip(a, b, w) for a, b, w in segs]) for n, segs in routes.items()}
allcu = unary_union(list(copper.values()))

# ---------------- on-board parts and off-board wires ----------------
parts = [
    ("C1", "1000 uF 10 V electrolytic (470 uF is fine)", [((X_5V, Y_CAP), "5V", "+"), ((X_CAPN, Y_CAP), "GND", "-")],
     Point((X_5V + X_CAPN) / 2, Y_CAP).buffer(CAP_D / 2), LEAD_HOLE),
    ("J1", "3-pin header 2.54 mm (servo plug)", [((X_5V - PITCH, Y_HDR), "GND", "-"), ((X_5V, Y_HDR), "5V", "+"), ((X_5V + PITCH, Y_HDR), "SERVO", "S")],
     box(X_5V - PITCH - 1.27, Y_HDR - 1.27, X_5V + PITCH + 1.27, Y_HDR + 1.27), PIN_HOLE),
]
connections = [   # hole id, position, net, component, terminal, wire colour, cover label
    ("H1", (xL, 13.6),      "BTN", "Push button 22 mm", "NO",  "#f2c200", "BTN"),
    ("H2", (xL + 4.5, Y_RAIL), "GND", "Push button 22 mm", "C", "#111111", "GND"),
    ("H3", (X_3V3, 17.0),   "3V3", "HX711 board",       "VCC", "#ff7f0e", "3V3"),
    ("H4", (X_SCK, 13.6),   "SCK", "HX711 board",       "SCK", "#1f77b4", "SCK"),
    ("H5", (X_SCK + 1.2, Y_RAIL), "GND", "HX711 board", "GND", "#111111", "GND"),
    ("H6", (X_DT, 13.6),    "DT",  "HX711 board",       "DT",  "#2ca02c", "DT"),
]
spares = [((36.5, Y_RAIL), "GND")]
junctions = [(cx, py[1]), (cx, Y_RAIL), (X_G, Y_RAIL), (X_CAPN, Y_RAIL),          # GND corners / joints
             (X_5V, py[0]), (X_3V3, py[2]), (X_S, py[6]), (X_DT, py[0]), (X_SCK, py[2])]

# ---------------- holes and windows ----------------
rect = lambda x, y, wx, wy: box(x - wx / 2, y - wy / 2, x + wx / 2, y + wy / 2)
slot = lambda x, y, d, e: unary_union([Point(x, y - e).buffer(d / 2), Point(x, y + e).buffer(d / 2), rect(x, y, d, 2 * e)])
m3 = unary_union([slot(x, y, M3_D, M3_SLOT) for x, y in MOUNT])
pin_holes = unary_union([Point(p).buffer(PIN_HOLE / 2) for p in pin.values()])
lead_holes = unary_union([Point(pos).buffer(d / 2) for _, _, leads, _, d in parts for pos, _, _ in leads])
wire_holes = unary_union([Point(c[1]).buffer(WIRE_HOLE / 2) for c in connections] + [Point(p).buffer(WIRE_HOLE / 2) for p, _ in spares])
male_holes = unary_union([m3, pin_holes, lead_holes, wire_holes])

wins = {}                                   # name -> (shape, net)


def pin_window(name, net):
    x, y = pin[name]
    (a, b, w) = [s for s in routes[net] if s[0] == pin[name]][0]
    dx, dy = np.sign(b[0] - a[0]), np.sign(b[1] - a[1])
    wd = min(w, 2.0) if w < 2.0 else 2.0
    return rect(x + dx * 0.5, y + dy * 0.5, 3.0 if dx else wd, 3.0 if dy else wd)


for n, net in USE.items():
    wins["pin_" + n] = (pin_window(n, net), net)
for ref, _, leads, _, d in parts:
    for i, (pos, net, _) in enumerate(leads):
        wins[f"{ref}_{i}"] = (Point(pos).buffer(1.0) if ref == "C1" else rect(pos[0], pos[1] + 0.3, 1.9, 2.6), net)
for c in connections:
    hid, (x, y), net = c[0], c[1], c[2]
    wins[hid] = (Point(x, y).buffer(1.3) if net == "GND" else rect(x, y, 1.7 if net in ("BTN", "3V3") else 2.0, 4.0), net)
for (p, net) in spares:
    wins["spare"] = (Point(p).buffer(1.3), net)
for i, j in enumerate(junctions):
    net = [n for n, g in copper.items() if g.contains(Point(j))][0]
    wins[f"jn{i}"] = (Point(j).buffer(0.9), net)
windows = unary_union([w for w, _ in wins.values()])
unused = [n for n in pin if n not in USE]
cover_holes = unary_union([m3] + [Point(pin[n]).buffer(UNUSED_HOLE / 2) for n in unused])

outline = box(0, 0, W, H).buffer(-3).buffer(3) - rect(cx, H, 10.0, 2 * 2.0)        # rounded corners, USB notch (10 x 2 mm)
module_outline = box(cx - MOD_W / 2, H - MOD_TOP_MARGIN - MOD_L, cx + MOD_W / 2, H - MOD_TOP_MARGIN)

# ---------------- engraved labels (cover outer face) ----------------
fp = FontProperties(family="DejaVu Sans", weight="bold")


def text(s, x, y, rot=0, cap=TEXT_CAP):
    tp = TextPath((0, 0), s, size=cap / 0.73, prop=fp)
    g = None
    for poly in tp.to_polygons():
        if len(poly) < 3:
            continue
        p = Polygon(poly).buffer(0)
        g = p if g is None else g.symmetric_difference(p)
    x0, y0, x1, y1_ = g.bounds
    g = affinity.translate(g, -(x0 + x1) / 2, -(y0 + y1_) / 2)
    if rot:
        g = affinity.rotate(g, rot, origin=(0, 0))
    return affinity.translate(g, x, y)


label_list = [("BTN", 11.4, 18.6, 90), ("3V3", 17.1, 22.2, 90), ("SCK", X_SCK, 18.6, 90), ("DT", X_DT, 18.0, 90),
              ("GND", 30.0, 4.6, 0), ("-", X_5V - PITCH, 15.6, 0), ("+", X_5V, 15.6, 0), ("S", X_5V + PITCH + 0.3, 15.6, 0),
              ("C1", 3.6, 29.6, 0), ("+", X_5V + 0.2, 25.2, 0)]
labels = unary_union([text(*l) for l in label_list])
labels = labels - windows.buffer(0.4) - cover_holes.buffer(0.4)

# ---------------- design-rule checks ----------------
nets = list(copper)
mingap = min(copper[a].distance(copper[b]) for i, a in enumerate(nets) for b in nets[i + 1:])
assert mingap > 0.8, mingap
for n in unused:
    d = allcu.distance(Point(pin[n]))
    assert d > UNUSED_HOLE / 2 + CLEAR + 0.35, (n, d)
for name, (w, net) in wins.items():
    assert w.intersects(copper[net]), name
    for other in nets:
        if other != net:
            assert not w.intersects(copper[other]), (name, other)
for hid, pos, net, *_ in connections:
    assert copper[net].contains(Point(pos)), hid
    for other in nets:
        if other != net:
            assert copper[other].distance(Point(pos)) > WIRE_HOLE / 2 + 0.3, (hid, other)
assert len({c[0] for c in connections}) == len(connections)
bodies = []
for ref, val, leads, body, d in parts:
    for pos, net, _ in leads:
        assert copper[net].contains(Point(pos)), (ref, net)
        for other in nets:
            if other != net:
                assert copper[other].distance(Point(pos)) > d / 2 + 0.25, (ref, other, copper[other].distance(Point(pos)))
    assert len({net for _, net, _ in leads}) == len(leads), ref
    assert not body.intersects(module_outline), ref
    for x, y in MOUNT:
        assert body.distance(Point(x, y)) > M3_HEAD_R + M3_SLOT * 0 + 0.2, (ref, body.distance(Point(x, y)))
    assert outline.contains(body), ref
    for b in bodies:
        assert not body.intersects(b), ref
    bodies.append(body)
assert abs(parts[0][2][0][0][0] - parts[0][2][1][0][0] - CAP_SPACING) < 1e-6
for x, y in MOUNT:
    assert allcu.distance(Point(x, y)) > M3_HEAD_R + 0.4, (x, y, allcu.distance(Point(x, y)))
assert outline.buffer(-0.8).contains(allcu), "copper too close to the board edge"
pieces = []
for n, segs in routes.items():
    tot = 0
    for a, b, w in segs:
        L = math.dist(a, b) + w
        pieces.append((n, w, L))
        assert L <= TAPE_W, (n, L)
        tot += math.dist(a, b)
    if n != "GND":
        assert tot + segs[0][2] <= TAPE_W, (n, tot)

# ---------------- meshes ----------------
def extrude(geom, z0, z1):
    geom = geom.buffer(0)
    polys = list(geom.geoms) if geom.geom_type == "MultiPolygon" else [geom]
    out = []
    for p in polys:
        if p.area < 1e-6:
            continue
        m = trimesh.creation.extrude_polygon(p, z1 - z0)
        m.apply_translation((0, 0, z0))
        out.append(m)
    return out


def solid(layers):
    m = trimesh.boolean.union([x for g, a, b in layers for x in extrude(g, a, b)], engine="manifold")
    assert m.is_watertight
    return m


if __name__ == "__main__":
    e = 0.02
    grooves = allcu.buffer(CLEAR, join_style=2)
    male = solid([(outline - male_holes, 0, BASE_T), (allcu - male_holes, BASE_T - e, BASE_T + RIDGE_H)])
    open_ = unary_union([windows, cover_holes])
    female = solid([(outline - grooves - open_, 0, GROOVE_D),
                    (outline - open_, GROOVE_D - e, FEMALE_T - TEXT_D),
                    (outline - open_ - labels, FEMALE_T - TEXT_D - e, FEMALE_T)])
    female.apply_transform(trimesh.transformations.rotation_matrix(np.pi, (0, 1, 0)))
    female.apply_translation(-female.bounds[0])
    male.export(f"{NAME}_male.stl")
    female.export(f"{NAME}_female.stl")
    print("male", male.extents.round(2), male.is_watertight, "| female", female.extents.round(2), female.is_watertight)
    print(f"minimum copper gap between nets: {mingap:.2f} mm")
    for n, segs in routes.items():
        print(f"  {n:6s} path {sum(math.dist(a, b) for a, b, _ in segs):5.1f} mm in {len(segs)} strip(s)")
    print("strip cut list (width x length):")
    for n, w, L in pieces:
        print(f"  {n:6s} {w:.1f} x {L:.1f}")

    # ------------- drawings -------------
    NETCOL = {"GND": "#3a3a3a", "5V": "#d62728", "3V3": "#ff7f0e"}
    col = lambda n: NETCOL.get(n, "#b87333")
    halo = [pe.withStroke(linewidth=2.2, foreground="white")]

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
            draw_geom(ax, slot(x, y, M3_D, M3_SLOT), fc="white", ec="#555", lw=0.8, zorder=5)
        for n, (x, y) in pin.items():
            used = n in USE
            ax.add_patch(Circle((x, y), PIN_HOLE / 2, fc="white" if not used else "#222", ec="#222", lw=0.6, zorder=7))
        for ref, val, leads, body, d in parts:
            draw_geom(ax, body, fc="none", ec="#6a1b9a", lw=1.1, ls="--", zorder=6)
            for pos, net, mark in leads:
                ax.add_patch(Circle(pos, d / 2, fc="#6a1b9a", ec="#222", lw=0.4, zorder=7))

    # ---- board view (pad map)
    fig, ax = plt.subplots(figsize=(11, 10.5))
    board(ax)
    for name, (w, net) in wins.items():
        draw_geom(ax, w, fc="none", ec="#00a0c0", lw=0.9, zorder=8)
    for n, (x, y) in pin.items():
        left = x < cx
        used = n in USE
        lab = n.replace("IO", "GPIO") + (f" = {USE[n]}" if used and USE[n] not in ("5V", "GND", "3V3") else "")
        ax.text(x + (-10.9 if left else 10.9) - (9 if left else -9), y, lab, ha="right" if left else "left", va="center",
                fontsize=8, color="#111" if used else "#aaa", fontweight="bold" if used else "normal")
        ax.plot([x + (-1.0 if left else 1.0), x + (-19.6 if left else 19.6)], [y, y], color="#111" if used else "#ccc", lw=0.5, ls=":", zorder=3)
    LABROW = {'H1': 0, 'H3': 1, 'H2': 2, 'H4': 0, 'H5': 1, 'H6': 2}
    LABX = {'H1': -6, 'H3': -3, 'H2': 0, 'H4': 0, 'H5': 3, 'H6': 7}
    for c in connections:
        hid, (x, y), net, comp, term, wc, lab = c
        ax.add_patch(Circle((x, y), WIRE_HOLE / 2, fc="white", ec="#111", lw=0.9, zorder=9))
        txt = f"{hid} {lab}" + (f" ({GPIO[net]})" if net in GPIO else "")
        ax.annotate(txt, (x, y), xytext=(x + LABX[hid], -4.0 - 2.4 * LABROW[hid]), ha="center", fontsize=8, fontweight="bold",
                    arrowprops=dict(arrowstyle="-", lw=0.5, color="#555"), zorder=10)
    for (p, net) in spares:
        ax.add_patch(Circle(p, WIRE_HOLE / 2, fc="none", ec="#111", lw=0.9, zorder=9))
        ax.annotate("spare GND", p, xytext=(p[0] + 6, -4.0), ha="center", fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.5, color="#555"))
    ax.text(5.9, 29.0, "C1\n1000 uF", ha="center", va="bottom", fontsize=8, color="#6a1b9a", fontweight="bold", path_effects=halo, zorder=11)
    ax.text(X_5V + 0.9, Y_CAP + 1.6, "+", fontsize=11, color="#d62728", fontweight="bold", path_effects=halo, zorder=11)
    ax.text(X_CAPN - 0.4, Y_CAP + 1.6, "−", fontsize=11, color="#111", fontweight="bold", ha="right", path_effects=halo, zorder=11)
    ax.annotate("J1 servo header\n(−, +, S)", (X_5V, Y_HDR), xytext=(-14, 14), ha="center", fontsize=8, color="#6a1b9a", fontweight="bold",
                arrowprops=dict(arrowstyle="-", lw=0.5, color="#6a1b9a"))
    ax.text(cx, H - 11, "ESP32-C3 SuperMini\n(on the OTHER side,\nUSB at the notch)", ha="center", va="center", fontsize=8, color="#1565c0", path_effects=halo, zorder=11)
    ax.text(cx, H + 2.2, "USB-C", ha="center", fontsize=9, color="#1565c0")
    for (x, y), t in zip(MOUNT, ("M3 → base insert", "M3 → base insert", "M3 → adapter post", "M3 → adapter post")):
        ax.text(x, y + (4.2 if y > 20 else -4.6), t, ha="center", fontsize=7, color="#555", path_effects=halo, zorder=11)
    from matplotlib.lines import Line2D
    ax.legend(handles=[Rectangle((0, 0), 1, 1, fc=col("GND")), Rectangle((0, 0), 1, 1, fc=col("5V")), Rectangle((0, 0), 1, 1, fc=col("3V3")),
                       Rectangle((0, 0), 1, 1, fc=col("x")), Line2D([], [], color="#00a0c0"), Line2D([], [], color="#1565c0", ls="--"), Line2D([], [], color="#6a1b9a", ls="--")],
              labels=["GND", "5V", "3V3", "signal", "solder window in the cover", "module outline", "on-board part body (other side)"],
              loc="upper left", bbox_to_anchor=(1.0, 1.0), fontsize=8, frameon=False)
    ax.set_xlim(-34, W + 34); ax.set_ylim(-14, H + 5); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("Feeder PCB – board view (seen from the COVER side; module pin columns are mirrored)", fontsize=11)
    draw_geom(ax, labels, fc="#9aa0a6", ec="none", alpha=0.55, zorder=4)
    ax.text(W + 3, 2, "grey text = labels engraved\non the cover", fontsize=7.5, color="#777")
    plt.savefig(f"{NAME}_padmap.png", dpi=130, bbox_inches="tight"); plt.close()

    # ---- connected view
    fig, ax = plt.subplots(figsize=(14, 10.5))
    board(ax, faint=True)
    ax.text(cx, H - 11, "ESP32-C3 SuperMini\nplugs in from the other side", ha="center", va="center", fontsize=8, color="#1565c0", path_effects=halo, zorder=11)
    ax.text(5.9, 29.0, "C1 1000 uF\n(+ on the right)", ha="center", va="bottom", fontsize=7.5, color="#6a1b9a", fontweight="bold", path_effects=halo, zorder=11)
    ax.text(X_5V, Y_HDR + 2.4, "J1", ha="center", fontsize=7.5, color="#6a1b9a", fontweight="bold", path_effects=halo, zorder=11)

    def comp_box(x, y, w, h, title, terms, side):
        ax.add_patch(Rectangle((x, y), w, h, fc="#eef3f8", ec="#333", lw=1.0, zorder=3))
        ax.text(x + w / 2, (y - 1.5) if side == "top" else (y + h + 1.0), title, ha="center", va="top" if side == "top" else "bottom", fontsize=9, fontweight="bold")
        pts = {}
        for i, t in enumerate(terms):
            if side == "top":
                tx, ty = x + w * (i + 0.5) / len(terms), y + h
                ax.text(tx, ty - 1.8, t, ha="center", va="top", fontsize=8)
            else:
                tx, ty = (x + w if side == "right" else x), y + h * (len(terms) - i - 0.5) / len(terms)
                ax.text(tx + (-1.5 if side == "right" else 1.5), ty, t, ha="right" if side == "right" else "left", va="center", fontsize=8)
            pts[t] = (tx, ty)
        return pts

    btn = comp_box(-4.0, -27.0, 14.0, 9.0, "Push button\n(base wall)", ["NO", "C"], "top")
    hx = comp_box(22.0, -27.0, 26.0, 9.0, "HX711 board (in the scale pan)\n", ["VCC", "SCK", "GND", "DT"], "top")
    srv = comp_box(-38.0, 6.0, 14.0, 12.0, "Servo plug", ["− brown", "+ red", "S orange"], "right")
    ax.add_patch(Rectangle((56.0, -29.0), 24.0, 13.0, fc="#f0f0f0", ec="#999", lw=0.8, zorder=3))
    ax.text(68.0, -22.5, "Load cell\n(4 wires to the HX711,\nnot on this board)", ha="center", va="center", fontsize=7, color="#777")
    ax.plot([48.0, 56.0], [-22.5, -22.5], color="#999", lw=2.5, zorder=2)
    term = {"Push button 22 mm": btn, "HX711 board": hx}
    lane = {"H1": -7.0, "H2": -9.0, "H3": -15.0, "H4": -13.0, "H5": -11.0, "H6": -9.0}
    for hid, (x, y), net, comp, t, wc, lab in connections:
        tx, ty = term[comp][t]
        yl = lane[hid]
        ax.plot([x, x, tx, tx], [y, yl, yl, ty], color=wc, lw=2.0, zorder=8, solid_joinstyle="round", path_effects=[pe.withStroke(linewidth=3.2, foreground="white")])
        ax.add_patch(Circle((x, y), WIRE_HOLE / 2 + 0.2, fc=wc, ec="#111", lw=0.6, zorder=9))
        ax.text(x + 1.5, y + 0.2, hid, fontsize=7.5, fontweight="bold", path_effects=halo, zorder=12)
        ax.text(tx + 0.8, ty + 1.2, hid, fontsize=7.5, fontweight="bold", path_effects=halo, zorder=12)
    for (p, net) in spares:
        ax.add_patch(Circle(p, WIRE_HOLE / 2 + 0.2, fc="none", ec="#111", lw=0.9, zorder=9))
        ax.text(p[0] + 1.6, p[1] - 2.6, "spare", fontsize=7, zorder=12, path_effects=halo)
    for (lead, tname, wc) in (((X_5V - PITCH, Y_HDR), "− brown", "#8b4513"), ((X_5V, Y_HDR), "+ red", "#d62728"), ((X_5V + PITCH, Y_HDR), "S orange", "#ff7f0e")):
        tx, ty = srv[tname]
        ax.plot([tx, tx + 6 + (lead[0] - 5.0), lead[0]][0:1] + [tx + 3.0 + 1.6 * ["− brown", "+ red", "S orange"].index(tname)] * 2 + [lead[0]],
                [ty, ty, lead[1] - 0.0, lead[1]][0:2] + [0.5 - 1.8 * ["S orange", "+ red", "− brown"].index(tname)] * 0 + [lead[1], lead[1]][0:2],
                color=wc, lw=2.0, zorder=8, alpha=0.0)
        ax.plot([tx, -20.0 + 2.2 * ["− brown", "+ red", "S orange"].index(tname), -20.0 + 2.2 * ["− brown", "+ red", "S orange"].index(tname), lead[0], lead[0]],
                [ty, ty, 1.5 - 1.7 * ["S orange", "+ red", "− brown"].index(tname) - 4.0, 1.5 - 1.7 * ["S orange", "+ red", "− brown"].index(tname) - 4.0, lead[1]],
                color=wc, lw=2.0, zorder=8, ls=(0, (4, 1.5)), path_effects=[pe.withStroke(linewidth=3.2, foreground="white")])
    ax.text(-31.0, 1.5, "the servo plug pushes straight onto J1\n(dashed = which plug pin goes on which header pin)", ha="center", va="top", fontsize=7.5, color="#444")
    tbl = "WIRES  (hole → label on the cover → goes to → colour → GPIO)\n" + "\n".join(
        f"  {hid}  {lab:4s} → {comp}: {t:3s}  {dict([('#f2c200','yellow'),('#111111','black'),('#ff7f0e','orange'),('#1f77b4','blue'),('#2ca02c','green')])[wc]:6s} {GPIO.get(net, '')}"
        for hid, pos, net, comp, t, wc, lab in connections)
    tbl += "\n\nON-BOARD PARTS  (soldered directly, body on the module side)\n" + \
        "  C1  1000 uF electrolytic   between 5V (+) and GND (−)\n  J1  3-pin header           GND (−) / 5V (+) / SERVO (S) = GPIO1\n  U1  ESP32-C3 SuperMini     USB-C at the notch"
    ax.text(W + 9, H + 2, tbl, fontsize=8, family="monospace", va="top")
    ax.set_xlim(-42, W + 78); ax.set_ylim(-32, H + 5); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("Feeder PCB – connected view (cover side up): what goes into each hole", fontsize=11)
    plt.savefig(f"{NAME}_connected.png", dpi=125, bbox_inches="tight"); plt.close()

    # ---- 1:1 cutting template, A4
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 210); ax.set_ylim(0, 297); ax.axis("off")
    ax.text(15, 282, "Feeder PCB – copper cutting template, print at 100 % (no scaling)", fontsize=12, fontweight="bold")
    ax.add_patch(Rectangle((15, 270), 50, 3, fc="#111")); ax.text(68, 270.3, "check: this bar must measure exactly 50 mm", fontsize=9)
    ox, oy = 20, 205
    ax.text(ox, oy + H + 6, "Assembled layout (cover side)", fontsize=10, fontweight="bold")
    draw_geom(ax, affinity.translate(outline, ox, oy), fc="none", ec="#777", lw=0.6, zorder=1)
    for n, g in copper.items():
        draw_geom(ax, affinity.translate(g, ox, oy), fc=col(n), ec="#111", lw=0.3, alpha=0.9, zorder=2)
    for n, (x, y) in pin.items():
        ax.add_patch(Circle((x + ox, y + oy), 0.5, fc="white", ec="#111", lw=0.3, zorder=3))
    ax.text(ox + W + 8, oy + H - 2, "Every trace is made of plain rectangles.\nOverlap them at the corners and solder the\noverlap through the round window there.\n\nGND = dark, 5V = red, 3V3 = orange, signals = copper.", fontsize=8.5, va="top")
    ax.text(15, 190, "Strips to cut (width × length, mm)", fontsize=10, fontweight="bold")
    x, y = 15, 180
    for n, w, L in sorted(pieces, key=lambda p: -p[2]):
        if x + L > 195:
            x, y = 15, y - 11
        ax.add_patch(Rectangle((x, y), L, w, fc=col(n), ec="#111", lw=0.4))
        ax.text(x, y - 3.4, f"{n}  {w:.1f} × {L:.1f}", fontsize=7)
        x += L + 9
    fig.savefig(f"{NAME}_cut_template.pdf"); plt.close()
    print("ok")
