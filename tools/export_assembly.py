"""Export every build-2 part in its ASSEMBLED position (feeder frame) as STLs + spec.json for the
assembly-viewer skill (github.com/HousiauxLouis/claude-skills).
usage: .venv/bin/python tools/export_assembly.py OUT_DIR      (then: python3 build_viewer.py OUT_DIR/spec.json VIEW_DIR)"""
import sys, os, json, numpy as np, trimesh
src = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
out = os.path.abspath(sys.argv[1]); os.makedirs(os.path.join(out, "stl"), exist_ok=True)
os.chdir(src); sys.path.insert(0, src); sys.path.insert(0, os.path.join(src, "pcb"))
import full_feeder_v2 as F, base_v3 as B, plate_cover as PC
from shapely.ops import unary_union
SM, P = F.SM, F.P
box, cyl = F.box, F.cyl
def tm(m):
    if isinstance(m, trimesh.Trimesh): return m
    mm = m.to_mesh(); return trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
manifest = []
EXPLODE = {"hopper": [0, 0, 150], "hopper_ext": [0, 0, 215], "sleeve": [0, 0, 150], "lid": [0, 0, 260], "seal": [0, 0, 240],
           "housing": [0, 0, 40], "roof": [0, 0, 75], "shelf": [0, 0, 40], "key_shaft": [0, 40, 40], "coupler": [0, 70, 40],
           "bracket": [0, 90, 40], "servo": [0, 90, 40], "plinth": [0, 0, -50], "bottom_plate": [0, 0, -110],
           "pan": [110, 0, -60], "plate": [110, 0, -20], "cover": [110, 0, 10], "bowl": [110, 0, 80], "cell": [110, 0, -40],
           "hx711": [110, -20, -45], "hx_cradle": [110, -20, -55], "lock_screws": [110, 0, -60], "pcb_cover": [0, 0, -20], "pcb_male": [0, 0, 10],
           "copper": [0, 0, -5], "lolin32": [0, 0, 30], "pcb_parts": [0, 0, 40], "holder": [0, 0, 25], "btn_adapter": [0, 40, 0]}
XRAY = {"hopper", "sleeve", "lid", "seal"}
# material of each printed part (3D Builds artifact; matches the print/ projects); the rest are PLA
MATERIAL = {k: "PETG" for k in ("base", "hopper", "hopper_ext", "lid", "plinth", "bottom_plate", "pan", "hx_cradle",
                                 "plate", "cover", "btn_adapter")}
MATERIAL["seal"] = "TPU"
def save(key, m, label, group, kind="print", file=None):
    t = tm(m); t.export(f"{out}/stl/{key}.stl")
    e = {"key": key, "label": label, "group": group, "kind": kind, "file": file, "stl": f"stl/{key}.stl"}
    if key in EXPLODE: e["explode"] = EXPLODE[key]
    if key in XRAY: e["xray"] = True
    if group == "Electronics": e["keepColor"] = True
    if kind == "print": e["material"] = MATERIAL.get(key, "PLA")
    manifest.append(e); print(f"{key:16s} {len(t.faces):7d} faces")
toF = lambda m: m.translate((B.CX, 0, -B.PL_H))
Z0 = F.Z0
# printed parts -----------------------------------------------------------
save("base", F.base, "Base", "Body", file="01_base")
save("housing", SM.housing, "Shelf housing", "Dispenser", file="02_shelf_housing")
save("roof", SM.roof, "Housing roof", "Dispenser", file="02b_housing_roof")
save("shelf", SM.shelf, "Shelf", "Dispenser", file="03_shelf")
save("key_shaft", SM.key_shaft, "Key shaft", "Dispenser", file="04_key_shaft")
save("coupler", SM.coupler, "Servo coupler", "Dispenser", file="05_servo_coupler")
save("bracket", SM.bracket, "Servo bracket", "Dispenser", file="06_servo_bracket")
save("hopper", F.hopper_asm, "Hopper", "Hopper", file="07_hopper")
save("sleeve", F.sleeve.translate((0, 0, Z0)), "Sleeve (one piece)", "Hopper", file="08_sleeve")
save("hopper_ext", F.hopper_ext_asm, "Hopper extension ring (repair: only for a hopper printed at the old 200 mm height)", "Hopper", file="07c_hopper_extension_ring")
save("lid", F.lid_asm, "Lid", "Hopper", file="09_lid")
save("seal", F.gasket_asm, "Lid seal (TPU)", "Hopper", file="09b_lid_seal_TPU")
save("plinth", B.plinth, "Plinth", "Body", file="10_plinth")
save("btn_adapter", F.btn_adapter, "Button adapter (19 mm button in the 22 mm hole)", "Body", file="19_button_adapter")
save("bottom_plate", B.bottom_plate, "Plinth bottom plate", "Body", file="10b_plinth_bottom_plate")
save("pan", toF(B.pan), "Scale pan", "Scale", file="16_scale_pan")
save("plate", toF(B.plate), "Scale plate", "Scale", file="17_scale_plate")
save("cover", toF(PC.cover), "Scale plate cover + bowl edge", "Scale", file="18_scale_plate_cover")
# PCB plates ----------------------------------------------------------------
e = 0.02
male = P.solid([(P.outline - P.male_holes, 0, P.BASE_T), (P.allcu - P.male_holes, P.BASE_T - e, P.BASE_T + P.RIDGE_H)])
open_ = unary_union([P.windows, P.cover_holes])
fem = P.solid([(P.outline - P.allcu.buffer(P.CLEAR, join_style=2) - open_, 0, P.GROOVE_D), (P.outline - open_, P.GROOVE_D - e, P.FEMALE_T)])
cu = P.extrude(P.allcu - P.male_holes, P.BASE_T + P.RIDGE_H - 0.02, P.BASE_T + P.RIDGE_H + 0.06)
M = np.array([[0, -1, 0, F.PCB_X_TOP + P.H], [-1, 0, 0, F.PCB_Y_MAX], [0, 0, 1, 0], [0, 0, 0, 1.0]])
def place(t, z0):
    t = tm(t).copy(); t.apply_transform(np.diag([1, 1, -1, 1.0])); t.apply_translation((0, 0, P.FEMALE_T))
    t.apply_transform(M); t.apply_translation((0, 0, z0)); return t
save("pcb_cover", place(fem, F.PCB_Z), "PCB cover (female)", "Electronics", file="feeder_pcb_female")
save("pcb_male", place(male, F.PCB_Z + P.FEMALE_T), "PCB male plate", "Electronics", file="feeder_pcb_male")
save("copper", place(cu, F.PCB_Z + P.FEMALE_T), "Copper tape", "Electronics", kind="hardware")
# bought parts / stand-ins --------------------------------------------------
servo = box(SM.HX-6.1, SM.HX+6.1, SM.BR_OUT-6.8, SM.BR_OUT+15.9, SM.HZ-SM.SERVO_OFF-11.4, SM.HZ-SM.SERVO_OFF+11.4)
servo += box(SM.HX-6.1, SM.HX+6.1, SM.BR_OUT, SM.BR_OUT+2.5, SM.HZ-SM.SERVO_OFF-16.2, SM.HZ-SM.SERVO_OFF+16.2)
save("servo", servo, "Servo MG90S (approx.)", "Dispenser", kind="hardware")
z1 = F.Z_MOD + P.MOD_PCB_T
lol = box(F.MOD_X_EDGE, F.MOD_X_EDGE + P.MOD_L, F.MOD_Y0, F.MOD_Y1, F.Z_MOD, z1)
lol += box(F.MOD_X_EDGE - P.USB_OH, F.MOD_X_EDGE + 7.3, F.USB_Y - F.USB_RW / 2, F.USB_Y + F.USB_RW / 2, z1, z1 + F.USB_RH)
lol += box(F.MOD_X_EDGE + 8.0, F.MOD_X_EDGE + P.MOD_L, F.MOD_Y0, F.MOD_Y1, z1, z1 + 3.5)
save("lolin32", lol, "LOLIN32 Lite", "Electronics", kind="hardware")
tall = None
for ref, _, leads, body, _, _ in P.parts:
    h = {"C1": 20.0, "BZ1": 12.0, "J1": 11.0}.get(ref, 3.0)
    c = body.centroid; x, y = F.b2f(c.x, c.y); bx0, by0, bx1, by1 = body.bounds
    t = box(x - (by1 - by0) / 2, x + (by1 - by0) / 2, y - (bx1 - bx0) / 2, y + (bx1 - bx0) / 2, F.Z_MALE_OUT, F.Z_MALE_OUT + h)
    tall = t if tall is None else tall + t
for ref, comp, xs, yj, body in P.headers:
    bx0, by0, bx1, by1 = body.bounds
    (xa, ya), (xb_, yb_) = F.b2f(bx0, by0), F.b2f(bx1, by1)
    tall += box(min(xa, xb_), max(xa, xb_), min(ya, yb_), max(ya, yb_), F.Z_MALE_OUT, F.Z_MALE_OUT + 6.0)
save("pcb_parts", tall, "PCB parts + JST headers", "Electronics", kind="hardware")
save("holder", F.holder_18650, "18650 + holder", "Electronics", kind="hardware")
save("cell", toF(B.cell), "Load cell 5 kg", "Scale", kind="hardware")
save("hx_cradle", toF(B.hx_cradle), "HX711 cradle", "Scale", file="16b_hx711_cradle")
save("hx711", toF(B.hx711), "HX711 board", "Scale", kind="hardware")
save("lock_screws", toF(B.lock_head), "Tray lock screws", "Scale", kind="hardware")
save("bowl", toF(PC.bowl), "Bowl", "Scale", kind="hardware")
for e in manifest:                       # print-oriented STL of each printed part -> Bambu project via the viewer
    if e["kind"] == "print" and e.get("file"):
        for d in ("out_v3", "pcb"):
            if os.path.exists(f"{src}/{d}/{e['file']}.stl"):
                e["print_stl"] = f"{d}/{e['file']}.stl"; break
spec = {"print": {"project_dir": src, "dir": "print", "app": "BambuStudio"},
        "title": "Cat Feeder Assembly", "heading": "Cat feeder · build 2 assembly",
        "builds_url": "https://claude.ai/artifact/FQhuW8ebpPDG5XnJNw6nEK",   # 3D Builds copy (build_3dbuilds.py)
        "axes": "units mm · x toward the bowl · z up", "xray_label": "hopper",
        "groups": ["Body", "Dispenser", "Hopper", "Scale", "Electronics"], "parts": manifest}
json.dump(spec, open(f"{out}/spec.json", "w"), indent=1)
print("spec ->", f"{out}/spec.json")
