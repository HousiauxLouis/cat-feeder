"""Interference / clearance checks for the whole assembly (build 2). Overlaps must all be 0."""
import math
import full_feeder_v2 as F
import base_v3 as B
from full_feeder_v2 import cyl, box
P = F.P
SM = F.SM
S = SM
servo = S.box(S.HX-6.1, S.HX+6.1, S.BR_OUT-6.8, S.BR_OUT+15.9, S.HZ-S.SERVO_OFF-11.4, S.HZ-S.SERVO_OFF+11.4)
servo += S.box(S.HX-6.1, S.HX+6.1, S.BR_OUT, S.BR_OUT+2.5, S.HZ-S.SERVO_OFF-16.2, S.HZ-S.SERVO_OFF+16.2)
bad = []


def chk(name, a, b, need_gap=None, r=15):
    v = (a ^ b).volume()
    g = a.min_gap(b, r)
    flag = v > 0.01 or (need_gap is not None and g < need_gap - 1e-3)
    if flag:
        bad.append(name)
    print(f"  {'!!' if flag else '  '} {name:42s} overlap {v:8.2f}  gap {g:5.2f}")


# ---------------- electronics stand-ins (feeder coordinates) ----------------
xb0, xb1 = F.PCB_X_TOP, F.PCB_X_TOP + P.H
yb0, yb1 = F.PCB_YC - P.W / 2, F.PCB_YC + P.W / 2
board = P.extrude(P.outline, 0, F.Z_MALE_OUT - F.PCB_Z).mirror((1, -1, 0)).rotate((0, 0, 180)).translate((F.PCB_X_TOP + P.H, F.PCB_Y_MAX, F.PCB_Z))   # real outline (corner cut)
# LOLIN32: its PCB (into the wall pocket), the USB-C receptacle (USB_OH past the PCB edge), the parts on top
z1 = F.Z_MOD + P.MOD_PCB_T
module = box(F.MOD_X_EDGE, F.MOD_X_EDGE + P.MOD_L, F.MOD_Y0, F.MOD_Y1, F.Z_MOD, z1)
module += box(F.MOD_X_EDGE - P.USB_OH, F.MOD_X_EDGE + 7.3, F.USB_Y - F.USB_RW / 2, F.USB_Y + F.USB_RW / 2, z1, z1 + F.USB_RH)
module += box(F.MOD_X_EDGE + 8.0, F.MOD_X_EDGE + P.MOD_L, F.MOD_Y0, F.MOD_Y1, z1, z1 + 3.5)     # ESP32 can, regulator, charger
pins = None
for pos in list(P.pin.values()) + [l[0] for pt in P.parts for l in pt[2]] + [c[1] for c in P.connections]:
    x, y = F.b2f(*pos)
    p = cyl(2.6, 1.0, z=F.PCB_Z - 2.6, x=x, y=y)
    pins = p if pins is None else pins + p
tall = None                                       # bodies on the module side: C1 can 20 mm, 22 mm buzzer 12 mm (guess), servo plug on J1 22 mm
for ref, _, leads, body, _, _ in P.parts:
    h = {"C1": 20.0, "BZ1": 12.0, "J1": 22.0}.get(ref, 3.0)
    c = body.centroid
    x, y = F.b2f(c.x, c.y)
    bx0, by0, bx1, by1 = body.bounds
    t = box(x - (by1 - by0) / 2, x + (by1 - by0) / 2, y - (bx1 - bx0) / 2, y + (bx1 - bx0) / 2, F.Z_MALE_OUT, F.Z_MALE_OUT + h)
    tall = t if tall is None else tall + t
for ref, comp, xs, yj, body in P.headers:          # JST PH header + plug (8 mm) + cable bend (~10 mm)
    bx0, by0, bx1, by1 = body.bounds
    (xa, ya), (xb_, yb_) = F.b2f(bx0, by0), F.b2f(bx1, by1)
    tall += box(min(xa, xb_), max(xa, xb_), min(ya, yb_), max(ya, yb_), F.Z_MALE_OUT, F.Z_MALE_OUT + 18.0)
bolt = cyl(3.0, 7.0, z=F.FLOOR_T, x=-F.LEG_POS, y=-F.LEG_POS) + cyl(4.2, 3.6, z=F.FLOOR_T + 3.0, x=-F.LEG_POS, y=-F.LEG_POS)   # plinth bolt boss + M4 head

fixed = {"base": F.base, "hopper": F.hopper_asm}
if F.FLAP:
    fixed["flap"] = F.flap
module_parts = {"housing": SM.housing, "roof": SM.roof, "bracket": SM.bracket, "servo(approx)": servo, "coupler": SM.coupler,
                "shelf": SM.shelf, "key_shaft": SM.key_shaft}
print("feeder x shelf module")
for a, ma in fixed.items():
    for b, mb in module_parts.items():
        chk(f"{a} x {b}", ma, mb)
chk("base x hopper", F.base, F.hopper_asm)
print("hopper bosses on the module tabs (0.2 mm gap wanted)")
chk("hopper x housing (tabs)", F.hopper_asm, SM.housing, need_gap=0.2 - 0.01)
print("shelf tilt")
for t in (-3, 0, 10, 18, 22):
    print("   tilt", t, "shelf-hopper gap", round(SM.rotY(SM.shelf, t).min_gap(F.hopper_asm, 30), 2),
          " shelf-base gap", round(SM.rotY(SM.shelf, t).min_gap(F.base, 30), 2))
btn = F.cyl(32, 15.0).rotate((-90, 0, 0)).translate((F.BUTTON_X, F.BODY/2-3-32, F.BUTTON_Z))
print("button body zone")
for b, mb in module_parts.items():
    chk(f"button zone x {b}", btn, mb)
chk("button zone x 18650 holder", btn, F.holder_18650)
chk("button adapter x base (sleeve in the hole, flange on the face)", F.btn_adapter, F.base)
print("electronics")
elec = {"PCB": board, "LOLIN32": module, "pins under PCB": pins, "parts on PCB": tall, "18650 holder": F.holder_18650}
for a, ma in elec.items():
    for b, mb in {"base": F.base, "housing": SM.housing, "bracket": SM.bracket, "servo": servo, "coupler": SM.coupler, "hopper": F.hopper_asm, "plinth bolt": bolt}.items():
        if a == "PCB" and b == "base":
            continue                                       # it sits on the standoffs (contact)
        chk(f"{a} x {b}", ma, mb, r=20)
chk("PCB x base (standoffs touch, rest clear)", board, F.base - box(-200, 200, -200, 200, -10, F.PCB_Z), r=5)
chk("18650 holder x PCB stack", F.holder_18650, board + module + tall, r=20)
print("PCB install: set down 2.8 mm from the wall, slide back (slots allow 3.0)")
stack = board + module + tall
chk("PCB stack 2.8 mm forward x base", stack.translate((2.8, 0, 0)), F.base, r=10)
chk("PCB stack 2.8 mm forward, 30 mm higher x base (0.5 wanted)", stack.translate((2.8, 0, 30.0)), F.base, need_gap=0.5, r=10)
from manifold3d import CrossSection, JoinType
_L = F.MOD_X_EDGE - P.USB_OH + F.BODY / 2 + 20
plug = CrossSection.square((8.4 - 2.6, 0.01), center=True).offset(1.3, JoinType.Round).extrude(_L)   # plug shell 8.4 x 2.6
plug = plug.rotate((90, 0, 0)).rotate((0, 0, 90)).translate((-F.BODY / 2 - 20, F.USB_Y, F.USB_Z))
chk("USB-C plug shell x base (0.5 mm wanted)", plug, F.base, need_gap=0.45, r=5)
print(f"   wall skin in front of the pocket {F.POCKET_SKIN:.2f} mm; receptacle face {F.MOD_X_EDGE - P.USB_OH:.1f}, "
      f"outer wall {-F.BODY / 2:.1f} -> cable overmold stops {F.MOD_X_EDGE - P.USB_OH + F.BODY / 2:.1f} mm short of the port")
print("screws from below (screwdriver shafts r 4 through the open plinth)")
for (x, y) in SM.MOUNT:
    drv = cyl(B.PL_H - 1.0, 4.0, z=-B.PL_H - 1.0, x=x, y=y)   # r 4: a real driver shaft + a little room (r 1.5 passed at 2.7 mm and was too tight)
    chk(f"driver to module ear ({x:.0f},{y:.0f}) x plinth", drv, B.plinth, r=10)
    chk(f"screw head ({x:.0f},{y:.0f}) x plinth", cyl(1.6, 2.9, z=-1.6, x=x, y=y), B.plinth, r=5)
for s in (-1, 1):                                          # hopper screws, put in on the bench before the unit goes in
    drv = cyl(SM.HOP_TAB_Z0 - SM.FLOOR_Z - 1, 1.5, z=SM.FLOOR_Z, x=SM.HOP_TAB_X, y=s * SM.HOP_TAB_Y)
    chk(f"driver to hopper tab y{s * SM.HOP_TAB_Y:+.0f} x housing", drv, SM.housing, r=10)
print("scale")
plinth_l = B.plinth.translate((-B.CX, 0, B.PL_H))
bp_l = B.bottom_plate.translate((-B.CX, 0, B.PL_H))
chk("pan x plinth", B.pan, plinth_l, r=5)
chk("pan x bottom plate", B.pan, bp_l, r=5)
chk("bottom plate x plinth", B.bottom_plate, B.plinth, r=5)
chk("plate x pan", B.plate, B.pan, r=5)
chk("plate x lock heads", B.plate, B.lock_head, r=5)
print("spigot-housing gap", round(F.hopper_asm.min_gap(SM.housing, 5), 2))
print("volume of hopper interior (L):", round(F.kibble.volume()/1e6 - (F.kibble ^ F.box(-200,200,-200,200,F.Z0+F.HOP_H-12, 1000)).volume()/1e6, 2))
print(f"USB-C centre y {F.USB_Y:.1f} z {F.USB_Z:.1f} | PCB standoffs {[tuple(round(v, 1) for v in m) for m in F.pcb_mounts]} + support {[tuple(round(v, 1) for v in m) for m in F.pcb_supports]}")
print("PROBLEMS:", bad if bad else "none")
