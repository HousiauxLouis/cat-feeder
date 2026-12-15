# DIY automatic cat feeder

3D-printed cat feeder with a tilting-shelf dispenser, a load-cell scale under the bowl and an ESP32-C3 controller.
The feeder tops the bowl up to a target weight when it runs low.

- **CAD** (Python + manifold3d): `full_feeder_v2.py`, `shelf_module.py`, `base_v3.py`, `plate_cover.py`, `pcb_adapter.py`
- **Printable STLs**: `out_v2/` (+ `pcb/` for the DIY PCB plates and adapter)
- **Firmware**: `firmware/feeder_v3/feeder_v3.ino` (ESP32-C3 SuperMini, servo, HX711)
- **DIY copper-tape PCB**: `pcb/make_pcb.py`
- **Assembly guide**: [`docs/ASSEMBLY.md`](docs/ASSEMBLY.md)
- **Old designs**: `legacy/` (reference only)

## Build

```bash
pip install "manifold3d==3.5.5" trimesh shapely mapbox_earcut matplotlib numpy   # manifold3d 4.x breaks the scripts
python3 full_feeder_v2.py && python3 base_v3.py && python3 plate_cover.py && python3 pcb_adapter.py
(cd pcb && python3 make_pcb.py)
python3 check_v2.py   # interference checks, overlaps must be 0

arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc firmware/feeder_v3
```

See `CLAUDE.md` for design notes, wiring and firmware settings.
