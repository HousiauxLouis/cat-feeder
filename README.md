# DIY automatic cat feeder

3D-printed cat feeder with a tilting-shelf dispenser, a load-cell scale under the bowl and an ESP32-C3 controller.
The feeder tops the bowl up to a target weight when it runs low.

- **CAD** (Python + manifold3d): `full_feeder_v2.py`, `shelf_module.py`, `base_v3.py`, `plate_cover.py`, `pcb_adapter.py`
- **Build 2 (current design, battery powered)**: STLs in `out_v3/`, DIY PCB for the WEMOS LOLIN32 Lite in `pcb/`,
  firmware `firmware/feeder_v4/` (18650, buzzer, low-battery warning), guide [`docs/ASSEMBLY.md`](docs/ASSEMBLY.md)
- **Build 1 (first feeder, USB powered)**: STLs in `out_v2/`, firmware `firmware/feeder_v3/` (ESP32-C3 SuperMini),
  PCB in `legacy/pcb_esp32c3_build1/`, guide [`docs/ASSEMBLY_build1.md`](docs/ASSEMBLY_build1.md)
- **Old designs**: `legacy/` (reference only)

## Build

```bash
python3 -m venv .venv && .venv/bin/pip install "manifold3d==3.5.5" trimesh shapely mapbox_earcut matplotlib numpy
(cd pcb && ../.venv/bin/python make_pcb.py)
.venv/bin/python full_feeder_v2.py && .venv/bin/python base_v3.py && .venv/bin/python plate_cover.py
.venv/bin/python check_v2.py   # interference checks, must end with "PROBLEMS: none"

arduino-cli compile --fqbn esp32:esp32:lolin32-lite firmware/feeder_v4
```

See `CLAUDE.md` for design notes, wiring and firmware settings.
