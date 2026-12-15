# CLAUDE.md — DIY automatic cat feeder (Louis)

This file is project memory for Claude Code. Read it fully before touching anything.

## Who / how to work with the user
- Louis, Brussels. Writes in English or French; **answer in the language of his message**.
- He has **already printed and assembled everything**. Never change a printed part unless he asks; if a fix
  needs a reprint, say which part(s) and why. Prefer fixes on small/cheap parts.
- He often asks to **undo** a change: keep changes minimal and easy to revert; mention what changed.
- Keep answers concise; state assumptions (dimensions you guessed, hardware you assumed).
- After any CAD change: re-run the checks (below), regenerate only the changed STLs, update `docs/ASSEMBLY.md`.

## Hardware (as built)
- ESP32-C3 SuperMini, USB powered. Servo MG90S-type ("MF90", metal gear; an SG90 died). 22 mm side push button.
- Scale: 5 kg bar load cell (75 mm, M4, hole pitch: close pair 7.2 mm, ends 61 mm) + HX711 board (VCC on 3V3).
  Load-cell wires → HX711: red E+, black E−, white A−, green A+.
- **Actual wiring (firmware follows this):** servo signal GPIO4, button GPIO3 (to GND, INPUT_PULLUP),
  HX711 DT GPIO5, SCK GPIO7, BOOT button GPIO9, onboard LED GPIO8 (active LOW).
  ⚠ The DIY PCB design (`pcb/make_pcb.py`) still routes servo→GPIO1 and button→GPIO0. Louis rewired by hand.
  If the PCB is regenerated, update its pinout to 4/3 or tell him.
- Small kibble, hopper ~2.6 L (~1.2 kg). Bowl: bought, 145 mm top / 130 mm bottom / 37 mm tall.

## History (why it looks like this)
1. v1 rotating pocket disc (`legacy/full_feeder_v1_rotating_disc.py`, `legacy/make_feeder_disc_bearing.py`): jammed, kibble stuck on the funnel.
2. Scoop module (`legacy/scoop_module.py`): servo too weak / abandoned.
3. **Tilting shelf, "angle of repose" module** (`shelf_module.py`): kibble rests on a shelf under a lip; the servo tips the
   shelf (+ shake), a portion slides off into a 45° chute. Tested: works well. → v2 feeder built around it.
4. Legs + spring/micro-switch scale → **plinth + round scale tray** (`base_v3.py`), then the switch scale → **bar load cell + HX711**.
5. ESP32 cradle → **DIY copper-tape PCB** + adapter on existing base bosses (`pcb/`).
6. Bowl ring + clip → **scale plate cover** (`plate_cover.py`, part 18 + 18b ring).

## Layout of this folder
```
README.md           short overview for GitHub
full_feeder_v2.py   main feeder (base, hopper, sleeve, lid, flap…), imports shelf_module as SM
shelf_module.py     shelf, housing, key shaft, servo coupler, servo bracket
base_v3.py          plinth, scale pan, scale plate, load-cell geometry; imports full_feeder_v2 as F
plate_cover.py      scale plate cover + bowl edge ring; imports base_v3 as B
pcb_adapter.py      adapter plate for the PCB (run from project root; adds pcb/ to sys.path)
pcb/make_pcb.py     DIY PCB (male/female plates, pad map, cut template PDF) — run inside pcb/
check_v2.py         interference/gap checks for the whole assembly
firmware/feeder_v3/feeder_v3.ino   current firmware
out_v2/             CURRENT STLs (all match what is printed)
docs/ASSEMBLY.md    print/assembly guide, part table, hardware list   docs/images/ renders
legacy/             old designs, reference only
```
Scripts also export obsolete parts into out_v2 (10_legs_x4, 12_bowl, 13_name_letters, 14/15 ESP32 cradle/clip,
16_scale_base, 17b/17c bowl ring+clip, 18_bowl_pegs, 19_switch_shims). They are **not used** — delete after regenerating.

### Current parts
01 base · 02 shelf_housing · 03 shelf · 04 key_shaft · 05 servo_coupler · 06 servo_bracket · 07 hopper ·
08a/08b sleeve rings + 08c/08d see-through slat bars (64 bars, wood PLA) · 09 lid · 09b lid seal (TPU) ·
10 plinth · 11 flap (hung on a filament hinge) · 16 scale_pan · 17 scale_plate · 18 scale_plate_cover · 18b bowl_edge_ring ·
pcb: feeder_pcb_male, feeder_pcb_female, feeder_pcb_adapter. Print orientations are in docs/ASSEMBLY.md.

## Environment / commands
```bash
pip install --break-system-packages "manifold3d==3.5.5" trimesh shapely mapbox_earcut matplotlib numpy
# manifold3d 4.x removed FillRule -> scripts fail; pin 3.5.x
python3 full_feeder_v2.py      # 01–11 (+ obsolete)
python3 base_v3.py             # 10, 16, 17 (+ obsolete)
python3 plate_cover.py         # 18, 18b (prints clearance checks)
python3 pcb_adapter.py         # pcb/feeder_pcb_adapter.stl
(cd pcb && python3 make_pcb.py)
python3 check_v2.py            # overlaps must all be 0
```
Renders were made with pyvista (offscreen) / matplotlib slices; Blender `bpy` for photo renders (optional).

Firmware compile check (arduino-cli, esp32 core 2.0.x):
```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc firmware/feeder_v3
```
Quirk seen with an old ctags: auto-generated prototypes came out typeless. Keep `servoWrite()` as the first function
after the LEDC `#if/#endif` block and define functions before use, so no prototypes are needed.

## CAD conventions
- Units mm. x forward (flap/bowl side), y right (button/servo side), z up. Base bottom z=0. Body square BODY=180, corner radius BODY_R.
- Library: manifold3d (CrossSection, Manifold, batch_hull, batch_boolean, offset with JoinType, min_gap), trimesh export, shapely for PCB.
- Checks used after every change: `(a ^ b).volume()` ≈ 0 for overlap, `a.min_gap(b, r)` for clearance,
  watertight check, overhang/bridge area from face normals (each script prints these).
- FDM tolerances used: 0.2–0.3 mm sliding fits, heat-set M3/M4 inserts in base/plinth.

### Key design facts
- Shelf module: shelf on hinge (M4 pivot left side), key shaft T6 into servo coupler; coupler lever with a return
  **spring** (Louis uses a spring, not a rubber band) onto a stop post; lever 2.5 mm from housing wall.
  Servo bracket moved out 3 mm, horn slot 6 mm deep, M3×20. Lip = hopper spigot front wall, 20 mm over shelf;
  spigot back wall ("tongue") goes down to 1 mm above the shelf (stops crumbs). Duct 38×56. 45° chute ends at (87, 8).
- Plinth 68 mm tall, same M4 inserts as the old legs; round bay BAY_R 80.4 centred at CX 148.5.
- Scale pan PAN_R 80 (inner 77, rim 16), locked to plinth with one M3×16 at LOCK_Z 19 (back tab → plinth wall → hook block).
- Scale plate PLATE_R 75.5, underside Z_FREE 21.2, top 25.2. Carried **only** by the load cell: fixed end bolted down to a
  pan pad, free end bolted up to a plate boss (4× M4×10, slots for pitch 9.8–12.6). HX711 on 2 posts (M3×6, one slotted).
- Former overload-stop wells at (±62,0),(0,±62): Ø6.2×5.4 deep, Ø2.6 hole — now used by the cover's 4 pegs + M2×10/12 screws.
- Plate cover: 2.5 mm deck, 2 mm skirt 1.5 mm off the pan, down to 1.5 mm above the floor (room for load-cell bending);
  outline = R 83.5 circle + back box minus plinth outline offset +1 mm (follows plinth incl. its r24 corners).
  Bowl seat centred 5.5 mm toward the plinth (rim 2.4 mm from bay wall). Clearances: plinth 1.0, pan 1.2, floor 1.5, flap 9.8.
- PCB 43×44 mm; top two holes on base floor M3 inserts (x=-78, y=-40±17.5), M3×12 there, M3×10 into adapter posts.
  Adapter puts the module where the old cradle was (USB-C at the wall hole).

## Firmware (firmware/feeder_v3/feeder_v3.ino)
- Servo via LEDC PWM (no library). HX711 bit-banged; median of 9 samples (~10 Hz). Tare offset + calibration factor in NVS
  (Preferences) → survive reboot.
- Settings: REST_ANGLE 96, TILT_DIR −1, TILT_DEG 20, SHAKE_DEG 20 (peak = TILT+SHAKE), MAX_TILT 40,
  MIN_GRAMS 40, TARGET_GRAMS 70, BOWL_EMPTY_MS 8000, REFILL_WAIT_MS 5000, LONG_PRESS_MS 2000.
- Auto meal: bowl below MIN_GRAMS for BOWL_EMPTY_MS → burst, wait 5 s, weigh, repeat until TARGET_GRAMS;
  max 8 bursts per meal (then pause 10 min — likely empty hopper/jam); max 16 bursts/hour.
  Readings < −40 g (bowl removed) or > 600 g are ignored.
- Side button: short press = fill to TARGET (does nothing if already ≥ target, LED 1 blink; no bowl → 2 blinks;
  scale not ready → one plain burst). Manual meals ignore the hourly cap and auto-mode off. Long press 2 s = tare (3 blinks).
- Serial (115200): `r` rest, `t` tilt, `c` cycle, `<angle>`, `a` auto on/off, `w` weight, `z` tare, `k <grams>` calibrate.

## Open ideas / known risks (not done)
- Empty-hopper detection (e.g. 3 bursts adding < 2 g → LED alarm).
- Battery version: 18650 3500 mAh lasts ~2.4 days as-is; ~4 weeks with light sleep, HX711 power-down, servo power via MOSFET.
- With MAX_TILT 40 the shelf edge passes 1–1.6 mm from the chute between 25–32° tilt: possible kibble pinch.
