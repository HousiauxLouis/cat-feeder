#!/usr/bin/env python3
"""Native Bambu Studio project (.3mf) for ONE part, plus a sidecar that lets the viewer tell
"default" from "customized" (saved again in Bambu Studio) and "outdated" (the STL changed since).

Python standard library only.  Format follows projects saved by Bambu Studio 2.x (same as the
patron-3d-puzzle skill): object mesh in 3D/Objects/object_1.model, Metadata/model_settings.config,
Metadata/project_settings.config (without it Bambu loads geometry only).

    python3 make_3mf.py --stl out_v3/01_base.stl --out print/01_base.3mf [--settings x.json] [--name 01_base]

Sidecar <out>.json: {"stl": ..., "stl_sha256": ..., "created_sha256": ...}
  customized = sha256(3mf) != created_sha256      outdated = sha256(stl) != stl_sha256
"""
import argparse, datetime, hashlib, json, os, struct, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
BAMBU_VERSION = "02.07.00.00"
NS = ('xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
      'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
      'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"')


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def read_stl(path):
    data = open(path, "rb").read()
    tris = []
    if len(data) >= 84 and 84 + struct.unpack("<I", data[80:84])[0] * 50 == len(data):
        n = struct.unpack("<I", data[80:84])[0]
        for k in range(n):
            f = struct.unpack_from("<12f", data, 84 + k * 50)
            tris.append((f[3:6], f[6:9], f[9:12]))
    else:
        pts = [tuple(map(float, l.split()[1:4])) for l in data.decode("ascii", "ignore").splitlines() if l.strip().startswith("vertex")]
        tris = [tuple(pts[i:i + 3]) for i in range(0, len(pts) - 2, 3)]
    idx, verts, faces = {}, [], []
    for t in tris:
        f = []
        for p in t:
            key = (round(p[0], 4), round(p[1], 4), round(p[2], 4))
            if key not in idx:
                idx[key] = len(verts); verts.append(key)
            f.append(idx[key])
        if len(set(f)) == 3:
            faces.append(f)
    return verts, faces


def _sig(v, ntri):
    """Shape fingerprint that ignores where the mesh sits: triangle count + mean squared distance to the centroid."""
    n = len(v); c = [sum(p[i] for p in v) / n for i in range(3)]
    return (ntri, sum((p[0] - c[0]) ** 2 + (p[1] - c[1]) ** 2 + (p[2] - c[2]) ** 2 for p in v) / n)


def stl_sig(stl):
    v, f = read_stl(stl)
    return _sig(v, len(f))


def project_sigs(out):
    """Fingerprints of every mesh inside a 3MF (normal parts and modifiers)."""
    import re
    z = zipfile.ZipFile(out); sigs = []
    for n in z.namelist():
        if n.endswith(".model"):
            for mesh in re.findall(r"<mesh>(.*?)</mesh>", z.read(n).decode(), flags=re.S):
                v = [tuple(map(float, a)) for a in re.findall(r'<vertex x="([-\d.e]+)" y="([-\d.e]+)" z="([-\d.e]+)"', mesh)]
                if v:
                    sigs.append(_sig(v, mesh.count("<triangle ")))
    return sigs


def has_shape(out, stl, sigs=None):
    """True when the project really contains the STL's current shape. Catches a project saved in Bambu Studio
    while it still had the OLD shape open after a rebuild had put the new one in (the sidecar can't see that)."""
    a = stl_sig(stl)
    return any(b[0] == a[0] and abs(b[1] - a[1]) <= 1e-4 * a[1] + 0.01 for b in (sigs if sigs is not None else project_sigs(out)))


def _uuid(kind, n):
    return f"{n:08x}-{kind:04x}-4c03-9d28-80fed5dfa1dc"


def write_3mf(stl, out, settings=None, name=None):
    name = name or os.path.splitext(os.path.basename(out))[0]
    ps = json.load(open(settings or os.path.join(HERE, "x2d_project_settings.json")))
    ps["version"] = BAMBU_VERSION
    try:
        xs = [float(p.split("x")[0]) for p in ps["printable_area"]]; ys = [float(p.split("x")[1]) for p in ps["printable_area"]]
        bx, by = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    except Exception:
        bx = by = 128.0
    v, f = read_stl(stl)
    x0 = min(p[0] for p in v); x1 = max(p[0] for p in v); y0 = min(p[1] for p in v); y1 = max(p[1] for p in v); z0 = min(p[2] for p in v)
    dx, dy, dz = bx - (x0 + x1) / 2, by - (y0 + y1) / 2, -z0          # centred on the plate, standing on it
    vs = "".join(f'<vertex x="{x + dx:.4f}" y="{y + dy:.4f}" z="{z + dz:.4f}"/>' for x, y, z in v)
    ts = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in f)
    path = "/3D/Objects/object_1.model"
    today = datetime.date.today().isoformat()
    z = {}
    z[path.lstrip("/")] = ('<?xml version="1.0" encoding="UTF-8"?>\n'
                           f'<model unit="millimeter" xml:lang="en-US" {NS}>\n <metadata name="BambuStudio:3mfVersion">1</metadata>\n <resources>\n'
                           f'  <object id="1" p:UUID="{_uuid(1, 1)}" type="model">\n   <mesh>\n    <vertices>{vs}</vertices>\n'
                           f'    <triangles>{ts}</triangles>\n   </mesh>\n  </object>\n </resources>\n <build/>\n</model>\n')
    z["3D/3dmodel.model"] = ('<?xml version="1.0" encoding="UTF-8"?>\n'
                             f'<model unit="millimeter" xml:lang="en-US" {NS}>\n'
                             f' <metadata name="Application">BambuStudio-{BAMBU_VERSION}</metadata>\n'
                             ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
                             f' <metadata name="CreationDate">{today}</metadata>\n <metadata name="ModificationDate">{today}</metadata>\n'
                             ' <metadata name="Origin">assembly-viewer</metadata>\n'
                             f' <metadata name="Title">{name}</metadata>\n <resources>\n'
                             f'  <object id="2" p:UUID="{_uuid(1, 2)}" type="model">\n   <components>\n'
                             f'    <component p:path="{path}" objectid="1" p:UUID="{_uuid(0x10, 1)}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
                             f'   </components>\n  </object>\n </resources>\n <build p:UUID="{_uuid(3, 1)}">\n'
                             f'  <item objectid="2" p:UUID="{_uuid(2, 2)}" transform="1 0 0 0 1 0 0 0 1 0 0 0" printable="1"/>\n </build>\n</model>\n')
    z["3D/_rels/3dmodel.model.rels"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                                        f' <Relationship Target="{path}" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>\n')
    z["Metadata/model_settings.config"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
                                           f'  <object id="2">\n    <metadata key="name" value="{name}"/>\n    <metadata key="extruder" value="1"/>\n'
                                           f'    <part id="1" subtype="normal_part">\n      <metadata key="name" value="{name}"/>\n'
                                           '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n      <metadata key="extruder" value="1"/>\n    </part>\n  </object>\n'
                                           '  <plate>\n    <metadata key="plater_id" value="1"/>\n    <metadata key="plater_name" value=""/>\n    <metadata key="locked" value="false"/>\n'
                                           '    <model_instance>\n      <metadata key="object_id" value="2"/>\n      <metadata key="instance_id" value="0"/>\n'
                                           '      <metadata key="identify_id" value="101"/>\n    </model_instance>\n  </plate>\n</config>\n')
    z["Metadata/project_settings.config"] = json.dumps(ps, indent=4, ensure_ascii=False)
    z["[Content_Types].xml"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
                                ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
                                ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
                                ' <Default Extension="png" ContentType="image/png"/>\n <Default Extension="gcode" ContentType="text/x.gcode"/>\n</Types>\n')
    z["_rels/.rels"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                        ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>\n')
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    order = ["[Content_Types].xml", "_rels/.rels", "3D/3dmodel.model", "3D/_rels/3dmodel.model.rels"]
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as zz:
        for key in order + sorted(k for k in z if k not in order):
            zi = zipfile.ZipInfo(key, date_time=(2026, 1, 1, 0, 0, 0)); zi.compress_type = zipfile.ZIP_DEFLATED
            zz.writestr(zi, z[key])                     # fixed timestamps: same STL -> same bytes
    side = {"stl": stl, "stl_sha256": sha256(stl), "created_sha256": sha256(out)}
    json.dump(side, open(out + ".json", "w"), indent=1)
    return side


def status(stl, out):
    """'missing' | 'default' | 'custom' | 'outdated' (custom, but the STL changed) | 'stale' (default, STL changed)"""
    if not os.path.exists(out):
        return "missing"
    try:
        side = json.load(open(out + ".json"))
    except Exception:
        return "custom"                                  # a project saved by hand, no sidecar
    custom = sha256(out) != side.get("created_sha256")
    changed = os.path.exists(stl) and sha256(stl) != side.get("stl_sha256")
    if custom and not changed and os.path.exists(stl) and not has_shape(out, stl):
        changed = True                                   # saved over the new shape with an old one
    return ("outdated" if changed else "custom") if custom else ("stale" if changed else "default")

def replace_mesh(out, stl):
    """Bambu Studio's "Replace with STL", done on the file: put the current STL's mesh into a project the user saved,
    keeping every setting. Only for one object with one normal part (extra modifier parts are kept as they are).
    Returns True when done; the sidecar's stl_sha256 is updated so the project shows as customised again."""
    import re
    zin = zipfile.ZipFile(out); files = {n: zin.read(n) for n in zin.namelist()}; infos = {n: zin.getinfo(n) for n in zin.namelist()}; zin.close()
    cfg = files["Metadata/model_settings.config"].decode()
    objs = re.findall(r'<object id="(\d+)">(.*?)</object>', cfg, flags=re.S)
    if len(objs) != 1:
        return False
    oid, body = objs[0]
    normals = re.findall(r'<part id="(\d+)" subtype="normal_part"', body)
    if len(normals) != 1:
        return False
    pid = normals[0]
    root = files["3D/3dmodel.model"].decode()
    comp = re.search(r'<component p:path="([^"]+)" objectid="%s"' % pid, root)
    if not comp:
        return False
    path = comp.group(1).lstrip("/")
    v, f = read_stl(stl)
    lo = [min(p[i] for p in v) for i in range(3)]; hi = [max(p[i] for p in v) for i in range(3)]
    c = [(lo[i] + hi[i]) / 2 for i in range(3)]; half_h = (hi[2] - lo[2]) / 2
    vs = "".join(f'<vertex x="{x - c[0]:.4f}" y="{y - c[1]:.4f}" z="{z - c[2]:.4f}"/>' for x, y, z in v)
    ts = "".join(f'<triangle v1="{a}" v2="{b}" v3="{d}"/>' for a, b, d in f)
    m = files[path].decode()
    pat = re.compile(r'(<object id="%s"[^>]*>\s*<mesh>\s*)<vertices>.*?</triangles>' % pid, flags=re.S)
    if not pat.search(m):
        return False
    files[path] = pat.sub(lambda mm: mm.group(1) + f"<vertices>{vs}</vertices>\n    <triangles>{ts}</triangles>", m, count=1).encode()
    # keep x/y placement on the plate, stand the new mesh on the plate (Bambu keeps meshes centred, placed by z = half height)
    def lift(t):
        n = t.split(); n[11] = f"{half_h:g}"; return " ".join(n)
    root = re.sub(r'(<item objectid="%s"[^>]*transform=")([^"]+)(")' % oid, lambda mm: mm.group(1) + lift(mm.group(2)) + mm.group(3), root)
    files["3D/3dmodel.model"] = root.encode()
    cfg = re.sub(r'(<assemble_item object_id="%s" instance_id="0" transform=")([^"]+)(")' % oid, lambda mm: mm.group(1) + lift(mm.group(2)) + mm.group(3), cfg)
    cfg = re.sub(r'(key="source_offset_z" value=")[^"]+(")', lambda mm: mm.group(1) + f"{half_h:g}" + mm.group(2), cfg)
    cfg = re.sub(r'face_count="\d+"', f'face_count="{len(f)}"', cfg)
    files["Metadata/model_settings.config"] = cfg.encode()
    for n in [n for n in files if n.startswith("Metadata/plate_") or n in ("Metadata/top_1.png", "Metadata/pick_1.png")]:
        if n.endswith(".gcode") or n.endswith(".md5") or n.endswith(".json"):
            del files[n]                                  # stale slicing results of the old shape
    tmp = out + ".tmp"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as zz:
        for n, b in files.items():
            zi = zipfile.ZipInfo(n, date_time=infos[n].date_time); zi.compress_type = zipfile.ZIP_DEFLATED
            zz.writestr(zi, b)
    os.replace(tmp, out)
    try:
        side = json.load(open(out + ".json"))
    except Exception:
        side = {"stl": stl, "created_sha256": ""}
    side["stl_sha256"] = sha256(stl)
    json.dump(side, open(out + ".json", "w"), indent=1)
    return True



# ---------------------------------------------------------------------------------------------- groups
def _bed(ps):
    try:
        xs = [float(p.split("x")[0]) for p in ps["printable_area"]]; ys = [float(p.split("x")[1]) for p in ps["printable_area"]]
        return min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys)
    except Exception:
        return 0.0, 0.0, 256.0, 256.0


def settings_from(project):
    """project_settings of an existing project (to print a group with the settings of one of its parts)"""
    return json.loads(zipfile.ZipFile(project).read("Metadata/project_settings.config"))


def group_key(names):
    return "g_" + hashlib.sha1("+".join(sorted(names)).encode()).hexdigest()[:8]


def _pack(items, W, D, gap=6.0, margin=4.0):
    """shelf packing of footprints (w, d) on W x D plates; returns [(plate, cx, cy)] per item (same order)"""
    order = sorted(range(len(items)), key=lambda i: -items[i][1])
    out = [None] * len(items); plate, x, y, row_d = 0, margin, margin, 0.0
    for i in order:
        w, d = items[i]
        if w > W - 2 * margin or d > D - 2 * margin:          # too big for the margins: alone, centred
            if x > margin or y > margin:
                plate += 1
            out[i] = (plate, W / 2, D / 2); plate += 1; x, y, row_d = margin, margin, 0.0; continue
        if x + w > W - margin:
            x, y, row_d = margin, y + row_d + gap, 0.0
        if y + d > D - margin:
            plate += 1; x, y, row_d = margin, margin, 0.0
        out[i] = (plate, x + w / 2, y + d / 2); x += w + gap; row_d = max(row_d, d)
    return out


def write_group(members, out, settings=None, settings_project=None, title=None):
    """One Bambu project holding several parts (members = [(name, stl)]), packed on as few plates as possible.
    Meshes are stored centred (as Bambu saves them) and placed by the build item transforms."""
    if settings_project:
        ps = settings_from(settings_project)
    else:
        ps = json.load(open(settings or os.path.join(HERE, "x2d_project_settings.json")))
    ps["version"] = BAMBU_VERSION
    bx0, by0, W, D = _bed(ps)
    meshes = []
    for name, stl in members:
        v, f = read_stl(stl)
        lo = [min(p[i] for p in v) for i in range(3)]; hi = [max(p[i] for p in v) for i in range(3)]
        c = [(lo[i] + hi[i]) / 2 for i in range(3)]
        meshes.append((name, stl, [(x - c[0], y - c[1], z - c[2]) for x, y, z in v], f, hi[0] - lo[0], hi[1] - lo[1], (hi[2] - lo[2]) / 2))
    place = _pack([(m[4], m[5]) for m in meshes], W, D)
    nplates = max(p for p, _, _ in place) + 1
    import math
    fr = math.sqrt(nplates); cols = int(round(fr)) + (1 if fr > round(fr) else 0)
    z, root_objs, build, rels, cfg_objs = {}, [], [], [], []
    plates = [[] for _ in range(nplates)]
    for k, ((name, stl, v, f, w, d, hz), (pl, cx, cy)) in enumerate(zip(meshes, place), start=1):
        path = f"/3D/Objects/object_{k}.model"
        vs = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{zz:.4f}"/>' for x, y, zz in v)
        ts = "".join(f'<triangle v1="{a}" v2="{b}" v3="{cc}"/>' for a, b, cc in f)
        z[path.lstrip("/")] = ('<?xml version="1.0" encoding="UTF-8"?>\n'
                              f'<model unit="millimeter" xml:lang="en-US" {NS}>\n <metadata name="BambuStudio:3mfVersion">1</metadata>\n <resources>\n'
                              f'  <object id="{k}" p:UUID="{_uuid(1, k)}" type="model">\n   <mesh>\n    <vertices>{vs}</vertices>\n'
                              f'    <triangles>{ts}</triangles>\n   </mesh>\n  </object>\n </resources>\n <build/>\n</model>\n')
        oid = 1000 + k
        col, row = pl % cols, pl // cols
        tx, ty = bx0 + cx + col * W * 1.2, by0 + cy - row * D * 1.2
        root_objs.append(f'  <object id="{oid}" p:UUID="{_uuid(2, oid)}" type="model">\n   <components>\n'
                         f'    <component p:path="{path}" objectid="{k}" p:UUID="{_uuid(0x10, k)}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
                         '   </components>\n  </object>\n')
        build.append(f'  <item objectid="{oid}" p:UUID="{_uuid(3, oid)}" transform="1 0 0 0 1 0 0 0 1 {tx:.4f} {ty:.4f} {hz:.4f}" printable="1"/>\n')
        rels.append(f' <Relationship Target="{path}" Id="rel-{k}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n')
        cfg_objs.append(f'  <object id="{oid}">\n    <metadata key="name" value="{name}"/>\n    <metadata key="extruder" value="1"/>\n'
                        f'    <part id="{k}" subtype="normal_part">\n      <metadata key="name" value="{name}"/>\n'
                        '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n      <metadata key="extruder" value="1"/>\n    </part>\n  </object>\n')
        plates[pl].append(oid)
    cfg_pl = ""
    for i, oids in enumerate(plates):
        cfg_pl += (f'  <plate>\n    <metadata key="plater_id" value="{i + 1}"/>\n    <metadata key="plater_name" value=""/>\n    <metadata key="locked" value="false"/>\n'
                   + "".join(f'    <model_instance>\n      <metadata key="object_id" value="{o}"/>\n      <metadata key="instance_id" value="0"/>\n'
                             f'      <metadata key="identify_id" value="{100 + o}"/>\n    </model_instance>\n' for o in oids) + '  </plate>\n')
    today = datetime.date.today().isoformat()
    z["3D/3dmodel.model"] = ('<?xml version="1.0" encoding="UTF-8"?>\n'
                             f'<model unit="millimeter" xml:lang="en-US" {NS}>\n'
                             f' <metadata name="Application">BambuStudio-{BAMBU_VERSION}</metadata>\n <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
                             f' <metadata name="CreationDate">{today}</metadata>\n <metadata name="ModificationDate">{today}</metadata>\n'
                             f' <metadata name="Origin">assembly-viewer</metadata>\n <metadata name="Title">{title or "group"}</metadata>\n <resources>\n'
                             + "".join(root_objs) + f' </resources>\n <build p:UUID="{_uuid(4, 1)}">\n' + "".join(build) + ' </build>\n</model>\n')
    z["3D/_rels/3dmodel.model.rels"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                                        + "".join(rels) + '</Relationships>\n')
    z["Metadata/model_settings.config"] = '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n' + "".join(cfg_objs) + cfg_pl + '</config>\n'
    z["Metadata/project_settings.config"] = json.dumps(ps, indent=4, ensure_ascii=False)
    z["[Content_Types].xml"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
                                ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
                                ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
                                ' <Default Extension="png" ContentType="image/png"/>\n <Default Extension="gcode" ContentType="text/x.gcode"/>\n</Types>\n')
    z["_rels/.rels"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                        ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>\n')
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    order = ["[Content_Types].xml", "_rels/.rels", "3D/3dmodel.model", "3D/_rels/3dmodel.model.rels"]
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as zz:
        for key in order + sorted(k for k in z if k not in order):
            zi = zipfile.ZipInfo(key, date_time=(2026, 1, 1, 0, 0, 0)); zi.compress_type = zipfile.ZIP_DEFLATED
            zz.writestr(zi, z[key])
    side = {"group": True, "title": title, "members": [{"name": n, "stl": s, "stl_sha256": sha256(s)} for n, s in members],
            "plates": nplates, "created_sha256": sha256(out)}
    json.dump(side, open(out + ".json", "w"), indent=1)
    return side


def group_status(out):
    if not os.path.exists(out):
        return "missing"
    side = json.load(open(out + ".json"))
    custom = sha256(out) != side.get("created_sha256")
    changed = any((not os.path.exists(m["stl"])) or sha256(m["stl"]) != m["stl_sha256"] for m in side["members"])
    if custom and not changed:
        sigs = project_sigs(out)
        changed = not all(has_shape(out, m["stl"], sigs) for m in side["members"])   # an old shape saved back
    return ("outdated" if changed else "custom") if custom else ("stale" if changed else "default")


def replace_group_meshes(out):
    """Replace with STL for every member of a saved group project (matched by object name), settings kept."""
    import re
    side = json.load(open(out + ".json")); by_name = {m["name"]: m for m in side["members"]}
    zin = zipfile.ZipFile(out); files = {n: zin.read(n) for n in zin.namelist()}; infos = {n: zin.getinfo(n) for n in zin.namelist()}; zin.close()
    cfg = files["Metadata/model_settings.config"].decode(); root = files["3D/3dmodel.model"].decode()
    for oid, body in re.findall(r'<object id="(\d+)">(.*?)</object>', cfg, flags=re.S):
        name = re.search(r'<metadata key="name" value="([^"]*)"', body).group(1)
        normals = re.findall(r'<part id="(\d+)" subtype="normal_part"', body)
        m = by_name.get(name)
        if m is None or len(normals) != 1:
            return False
        pid = normals[0]
        obj = re.search(r'<object id="%s"[^>]*>(.*?)</object>' % oid, root, flags=re.S)
        comp = obj and re.search(r'<component p:path="([^"]+)" objectid="%s"' % pid, obj.group(1))
        if not comp:
            return False
        path = comp.group(1).lstrip("/")
        v, f = read_stl(m["stl"])
        lo = [min(p[i] for p in v) for i in range(3)]; hi = [max(p[i] for p in v) for i in range(3)]
        c = [(lo[i] + hi[i]) / 2 for i in range(3)]; half_h = (hi[2] - lo[2]) / 2
        vs = "".join(f'<vertex x="{x - c[0]:.4f}" y="{y - c[1]:.4f}" z="{z - c[2]:.4f}"/>' for x, y, z in v)
        ts = "".join(f'<triangle v1="{a}" v2="{b}" v3="{d}"/>' for a, b, d in f)
        mm = files[path].decode()
        pat = re.compile(r'(<object id="%s"[^>]*>\s*<mesh>\s*)<vertices>.*?</triangles>' % pid, flags=re.S)
        if not pat.search(mm):
            return False
        files[path] = pat.sub(lambda q: q.group(1) + f"<vertices>{vs}</vertices>\n    <triangles>{ts}</triangles>", mm, count=1).encode()
        def lift(t):
            n = t.split(); n[11] = f"{half_h:g}"; return " ".join(n)
        root = re.sub(r'(<item objectid="%s"[^>]*transform=")([^"]+)(")' % oid, lambda q: q.group(1) + lift(q.group(2)) + q.group(3), root)
        cfg = re.sub(r'(<assemble_item object_id="%s" instance_id="0" transform=")([^"]+)(")' % oid, lambda q: q.group(1) + lift(q.group(2)) + q.group(3), cfg)
        m["stl_sha256"] = sha256(m["stl"])
    files["3D/3dmodel.model"] = root.encode(); files["Metadata/model_settings.config"] = cfg.encode()
    for n in [n for n in files if n.startswith("Metadata/plate_") and (n.endswith(".gcode") or n.endswith(".md5") or n.endswith(".json"))]:
        del files[n]
    tmp = out + ".tmp"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as zz:
        for n, b in files.items():
            zi = zipfile.ZipInfo(n, date_time=infos[n].date_time); zi.compress_type = zipfile.ZIP_DEFLATED; zz.writestr(zi, b)
    os.replace(tmp, out)
    json.dump(side, open(out + ".json", "w"), indent=1)
    return True


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--stl"); ap.add_argument("--out", required=True)
    ap.add_argument("--settings"); ap.add_argument("--name")
    ap.add_argument("--member", action="append", help="group mode: NAME=path/to.stl (repeat)")
    ap.add_argument("--settings-from", help="group mode: take the print settings of this existing project")
    ap.add_argument("--title")
    a = ap.parse_args()
    if a.member:
        print(json.dumps(write_group([tuple(m.split("=", 1)) for m in a.member], a.out, a.settings, a.settings_from, a.title)))
    else:
        print(json.dumps(write_3mf(a.stl, a.out, a.settings, a.name)))
