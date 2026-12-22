# CLAUDE.md — DIY automatic cat feeder (Louis)

This file is project memory for Claude Code. Read it fully before touching anything.

## Who / how to work with the user
- Louis, Brussels. Writes in English or French; **answer in the language of his message**.
- **Build 1** (ESP32-C3, USB) is printed and in use: `out_v2/`, `firmware/feeder_v3`, `legacy/pcb_esp32c3_build1/`
  and `docs/ASSEMBLY_build1.md` describe it — never change those files. The scripts now model **build 2**
  (LOLIN32 Lite + 18650, `out_v3/`). Once build 2 is printed, the same rule applies to it: never change a printed
  part unless he asks; if a fix needs a reprint, say which part(s) and why. Prefer fixes on small/cheap parts.
- He often asks to **undo** a change: keep changes minimal and easy to revert; mention what changed.
- Keep answers concise; state assumptions (dimensions you guessed, hardware you assumed).
- After any CAD change: re-run the checks (below), regenerate only the changed STLs, update `docs/ASSEMBLY.md`.

## Hardware, build 2 (in design, Dec 2026)
- WEMOS LOLIN32 Lite (USB-C version, JST-PH battery socket on the USB edge, no BOOT button, LED GPIO22 active LOW)
  + one 18650 in a holder in the base. **Servo straight on the battery** (Louis' choice, no boost / no MOSFET).
  Button LED is red, rated 3–6 V → GPIO13 via R1 68 Ω; it lights both ways (no polarity, tested by Louis). Passive piezo BZ1 22 mm (pins 10 mm) on GPIO25, on a PCB tab. Battery divider 100k/100k → GPIO36.
- Pins (PCB `pcb/make_pcb.py` and `firmware/feeder_v4` agree): servo 27, button 4, button LED 13, buzzer 25,
  VBAT 36, HX711 DT 18 / SCK 17, HX711 VCC on 3V3.
- LOLIN32 Lite pin rows read from Louis' photo (components up, antenna up): left VP VN EN 34 35 32 33 25 26 27 14 12 G,
  right 3V 22 19 23 18 5 17 16 4 0 2 15 13. `PIN1_FROM_USB_EDGE` 13.1 mm and USB/JST offsets are photo estimates.
- Mechanical changes vs build 1: hopper screwed to the shelf module (2 tabs + bosses, M3 from below), module ears
  screwed from BELOW through the floor (inserts in the ears; front ears moved to x 70 so a driver clears the plinth),
  scale tray locked with 2 screws (arch 44 wide), floor slot for the scale wires, plinth bottom plate (10b), hopper + sleeve 26 mm taller, one-piece sleeve (08), no flap (no hinge lugs on the base),
  PCB on 3 base standoffs (no adapter) against the back wall: LOLIN32 JST socket REMOVED (battery wires on its pads),
  module edge in a wall pocket, USB-C-sized hole. Bottom plate: round-head M3 in pockets. Holder: 1 M2 insert.

## Hardware, build 1 (as built)
- ESP32-C3 SuperMini, USB powered. Servo MG90S-type ("MF90", metal gear; an SG90 died). 22 mm side push button.
- Scale: 5 kg bar load cell (75 mm, M4, hole pitch: close pair 7.2 mm, ends 61 mm) + HX711 board (VCC on 3V3).
  Load-cell wires → HX711: red E+, black E−, white A−, green A+.
- **Actual wiring (firmware follows this):** servo signal GPIO4, button GPIO3 (to GND, INPUT_PULLUP),
  HX711 DT GPIO5, SCK GPIO7, BOOT button GPIO9, onboard LED GPIO8 (active LOW).
  ⚠ Its DIY PCB (`legacy/pcb_esp32c3_build1/make_pcb.py`) still routes servo→GPIO1 and button→GPIO0; Louis rewired by hand.
- Small kibble, hopper ~2.6 L (~1.2 kg) in build 1; build 2 hopper HOP_H 226 (+26 mm) = 3.33 L usable, 1 kg at 300 g/L. Bowl: bought, 145 mm top / 130 mm bottom / 37 mm tall.

## History (why it looks like this)
1. v1 rotating pocket disc (`legacy/full_feeder_v1_rotating_disc.py`, `legacy/make_feeder_disc_bearing.py`): jammed, kibble stuck on the funnel.
2. Scoop module (`legacy/scoop_module.py`): servo too weak / abandoned.
3. **Tilting shelf, "angle of repose" module** (`shelf_module.py`): kibble rests on a shelf under a lip; the servo tips the
   shelf (+ shake), a portion slides off into a 45° chute. Tested: works well. → v2 feeder built around it.
4. Legs + spring/micro-switch scale → **plinth + round scale tray** (`base_v3.py`), then the switch scale → **bar load cell + HX711**.
5. ESP32 cradle → **DIY copper-tape PCB** + adapter on existing base bosses (now `legacy/pcb_esp32c3_build1/`).
6. Bowl ring + clip → **scale plate cover** (`plate_cover.py`, part 18 + 18b ring; build 2: ring merged into 18).
7. Build 2 (second feeder): battery + LOLIN32 Lite, new PCB, hopper screwed down, 2-screw tray lock, bottom plate.

## Layout of this folder
```
README.md           short overview for GitHub
full_feeder_v2.py   main feeder (base, hopper, sleeve, lid, flap…), imports shelf_module as SM
shelf_module.py     shelf, housing, key shaft, servo coupler, servo bracket
base_v3.py          plinth, scale pan, scale plate, load-cell geometry; imports full_feeder_v2 as F
plate_cover.py      scale plate cover (build 2: bowl edge merged in); imports base_v3 as B
pcb/make_pcb.py     build-2 DIY PCB (LOLIN32 Lite); importable (geometry only), outputs under __main__
tools/export_assembly.py  all parts in assembled position + spec.json for the assembly-viewer skill
check_v2.py         interference/gap checks for the whole assembly (PCB, battery, screws from below…); "PROBLEMS: none"
firmware/feeder_v4/ build-2 firmware (LOLIN32 Lite, battery, buzzer, light sleep)
firmware/feeder_v3/ build-1 firmware (ESP32-C3) — frozen
out_v3/             build-2 STLs (written by the scripts)
print/              build-2 Bambu Studio projects (+ .3mf.json sidecars), opened by the viewer's Print buttons
out_v2/             build-1 STLs (match what is printed) — frozen
docs/ASSEMBLY.md    build-2 guide; docs/ASSEMBLY_build1.md = build 1   docs/images/ renders
legacy/             old designs + build-1 PCB/adapter, reference only
```
Obsolete parts (legs, printed bowl, letters, ESP32 cradle/clip, spring scale, bowl rings) are still modelled but
no longer exported.

### Current parts
01 base · 02 shelf_housing · 02b housing_roof (build 2) · 03 shelf · 04 key_shaft · 05 servo_coupler · 06 servo_bracket · 07 hopper ·
07c hopper_extension_ring (repair: Louis printed a 200 mm hopper from an outdated project; glued on, 6 mm lip, PETG like the hopper) · 08 sleeve (build 2: one piece, closed skin, 64 slats alternating full / 1.5 mm lower, plain rings at both ends — bottom one on the hopper chamfer, flush with the band, top one 8 mm under the lid — wood PLA, wood-grain modifier + 6 mm brim in its Bambu project; build 1 = 08a/08b rings + 64 glued bars) · 09 lid · 09b lid seal (TPU) ·
10 plinth · 10b plinth_bottom_plate (build 2) · 11 flap (build 1 only; build 2 has none, `FLAP = False` drops the base's hinge lugs) · 16 scale_pan · 16b hx711_cradle (build 2) · 19 button_adapter (build 2: Louis' button is 19 mm, body 19 / head 21.75, base hole 22.4; collar, flange 28 × 1.6 outside, made in full_feeder_v2) · 17 scale_plate ·
18 scale_plate_cover (build 2: bowl edge merged, printed upright with supports; 18b ring = build 1 only) · pcb: feeder_pcb_male, feeder_pcb_female. Print orientations: docs/ASSEMBLY.md.
Changed in build 2 vs build 1: 01, 02 (+ new 02b roof), 07, 08, 10, 16, 17, 18 (18b merged into it) (+ new 10b and PCB; 11 flap dropped); all others identical.

## Environment / commands
```bash
python3 -m venv .venv && .venv/bin/pip install "manifold3d==3.5.5" trimesh shapely mapbox_earcut matplotlib numpy
# manifold3d 4.x removed FillRule -> scripts fail; pin 3.5.x. .venv/ is git-ignored; use .venv/bin/python below.
(cd pcb && ../.venv/bin/python make_pcb.py)   # PCB first: the base reads its geometry (standoffs, USB position)
.venv/bin/python full_feeder_v2.py      # 01–11 -> out_v3/
.venv/bin/python base_v3.py             # 10, 10b, 16, 17
.venv/bin/python plate_cover.py         # 18 (prints clearance checks)
.venv/bin/python check_v2.py            # must end with "PROBLEMS: none"
```
Assembly viewer: https://claude.ai/artifact/DLkCCYS3kaPaR97cBPd9wR, installed as desktop app
"~/Applications/Claude Apps/Cat Feeder Assembly.app" (quit + reopen it after republishing: a plain open keeps the old page) (3D page, built by the `assembly-viewer` skill from
`.venv/bin/python tools/export_assembly.py <dir>` -> stl/ + spec.json; refresh it after CAD changes when asked).
`print/` = one Bambu Studio project per printed part (made by the viewer build, X2D defaults). Louis tunes and saves them
in Bambu Studio; never regenerate or overwrite a saved one (the build only refreshes untouched ones). Commit them.
3D Builds: https://claude.ai/artifact/FQhuW8ebpPDG5XnJNw6nEK (same assembly as a Claude 3D Builds artifact: measure, comment,
export; the viewer's "Open in 3D Builds" button; updated by the skill's build_3dbuilds.py with the viewer).
Wiring page: https://claude.ai/artifact/K7mKHghC3YyferCTACPfWb (J1–J5, HW-031 HX711 + load cell, PCB pictures).
Renders were made with pyvista (offscreen) / matplotlib slices; Blender `bpy` for photo renders (optional).

Firmware compile check (arduino-cli; installed esp32 core is 4.0.0, the sketches also keep a 2.x LEDC fallback):
```bash
arduino-cli compile --fqbn esp32:esp32:lolin32-lite firmware/feeder_v4          # build 2
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc firmware/feeder_v3  # build 1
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
- Scale pan PAN_R 80 (inner 77, rim 16), locked to plinth with two M3×16 at LOCK_Z 19, y ±8 (back tab → plinth wall → hook block).
  Build 2: arch 44 wide, tongue 42, hook block y −21..13, wire hole y 15..18 z 6. Plinth posts end 5 above the floor
  (bottom plate 10b, 4 × round-head M3 into inserts in the post bottoms, heads in pad pockets; notch for tongue/hook).
- Scale plate PLATE_R 75.5, underside Z_FREE 21.2, top 25.2. Carried **only** by the load cell: fixed end bolted down to a
  pan pad, free end bolted up to a plate boss (4× M4×10, slots for pitch 9.8–12.6). HX711 on 2 posts (M3×6, one slotted) in build 1; build 2 uses an HW-031 board (24.8×16.2, no holes, photo estimate HXN_*) in cradle 16b screwed on those posts (M3×8). Load cell build 2: 75.4 mm long, fits the same pad/boss.
- Cover screw points (former overload-stop wells) build 2: (56,0),(−62,0),(0,±62) — +x moved from 62 so every head is inside the
  bowl edge. Wells Ø6.2×5.4 for the cover pegs, M2 insert hole Ø3.2×4.5 under each well (M2_INS_L 4), Ø2.6 below for the tip.
  Cover: M2 round head, hole Ø2.4, head pocket Ø4.6×2.0; M2×10 (12 fits).
- Plate cover: 2.5 mm deck, 2 mm skirt 1.5 mm off the pan, down to 1.5 mm above the floor (room for load-cell bending);
  outline = R 83.5 circle + back box minus plinth outline offset +1 mm (follows plinth incl. its r24 corners).
  Bowl seat centred 5.5 mm toward the plinth (rim 2.4 mm from bay wall). Clearances: plinth 1.0, pan 1.2, floor 1.5, flap 9.8.
- Build-2 PCB rev 3 (diy-pcb skill update): pins/leads BESIDE the copper (tangent, solder bridge), never through it;
  all off-board cables on JST PH 2.0 headers J2 cell, J3 LOLIN32 battery pads, J4 HX711, J5 button (servo keeps J1 2.54).
  Rev 4: R1 (7.62 mm, rev 6: 5 mm above J5 so the LEDA strip is 6.5 mm long) and R2/R3 below the module, resistors >= 3 mm from the module outline (MOD_KEEP, asserted).
  Rev 5: BZ1 22 mm on a tab past the rail end (board y -15.5..0, x 12..36 = feeder x -11.7..+3.8, y -44.4..-68.4; clear of
  the base, standoffs unchanged); GND rail split for the BUZ strip, left GND strip joins the G pin at the top instead.
  49.5×75 mm + buzzer tab (90.5 long there), cover side down at z 15 on 3 base standoffs (M3 inserts, 3 mm slots: set down ~3 mm from the wall,
  slide back) + a 4th support post (no screw). Board x −86.7..−11.7, y −81.9..−32.4 (2 mm from the housing); the corner near
  the base's rounded corner is cut (CORNER_C/R, asserted in full_feeder_v2). Module sticks out MOD_OH 1.6 into a wall
  pocket (skin 0.98); USB-C at y −63.9 z 23.9, hole 10×3.6 + slot 1.2 up (PCB_STACK_UP: plates thicker with solder blobs); cable overmold stops 1.2 mm from the port (USB_OH 0.5
  is an estimate). `b2f()` maps board → feeder.
  18650 holder 77×21 between rails at x −50, y −23..54, M2 insert hole at its middle. Scale-wire floor slot at (12, −68).
- Plinth posts end 5 mm above the floor; bottom plate 2.5 mm + 5 mm pads under the posts with 6.6×2.8 head pockets.
- Housing roof 02b (`SM.roof`): separate part on the side-wall top edges, x 24.4..82.8 (0.4 from spigot / hopper lip),
  cheeks over the steep front edge to x 86.6, a nose (vertical + 55°) closes the slot under
  the hopper lip to x 86.6; 2 × M3×8 into inserts in pads at x 50, y ±34.4. Pad tops follow the roof
  plane (7.5°), so insert + screw holes are tilted 7.5° (normal to the roof), square to the faces. Shelf goes in first.
- Hopper → module: tabs at x 21, y ±38, z 90–96 (gussets), hopper bosses 0.2 mm above, M3 insert, M3×10 from below.
  Module ears 6 mm with inserts from below; ears at (−31.5, ±18), (70, ±35.4); M3×8 up through the floor.
- Build-1 PCB 43×44 mm on an adapter over the old floor bosses (legacy/pcb_esp32c3_build1).

## Firmware build 2 (firmware/feeder_v4/feeder_v4.ino)
- Same feeding logic as v3. Tilt self-calibrates (replaces TILT_DEG/SHAKE_DEG): peakDeg starts at 14°,
  ±2° after each auto burst (+4 from the 2nd burst in a row < 1 g) so one burst adds 3–8 g; base tilt = peak/2; range 8–40; saved in NVS ("peak"),
  `l` restarts it, `l <deg>` sets it; > 24 g in one burst -> -6°. Caps: 16 bursts/meal (then retry in 10 min), 32/hour.
  Hopper empty = 4 bursts in a row < 1 g, or 8 in a row < 3 g (trickle when nearly empty): button LED ON steadily, no auto
  meal; a button press clears it. A run of too-small bursts (< 3 g) is undone (angle back to the last angle that gave
  >= 3 g) on hopper empty, button press, meal stop, or > 16 g after 3+ small bursts (refilled). Reason: Louis' nearly
  empty hopper trickled 0.4–3 g per burst, the angle climbed to 40°, and the first burst after the refill gave 117 g.
- Single button (GPIO4). LEDC servo on channel 0, buzzer on channel 2 (other timer).
- Long press tare → beep (3 low beeps if HX711 silent). `b` battery mV, `p` beep. 3 quick presses (or `s`) → deep sleep
  (falling beep; servo line LOW + HX711 SCK HIGH held, ext0 wake on GPIO4; one press wakes = reset, rising beep,
  auto mode ON again). A single press therefore acts 0.5 s after release (TAP_GAP_MS). Battery < 3450 mV → button LED
  flashes every 5 s at 3450 → every 10 s at ≤ 3200 mV (slower = emptier) until > 3600 mV (button LED: only low battery and,
  steady, hopper empty; short-press feedback = 1 beep full / 2 beeps no bowl) (VBAT_CAL to trim). CPU 80 MHz; light sleep
  100 ms between HX711 samples when idle (awake 5 min after boot / Serial input; GPIO4 low wakes it).
  Battery life untested: estimate 5–8 days on a 3400 mAh cell (HX711 ~4.5 mA always on + MF90 idle 4–10 mA, web figures).

## Firmware build 1 (firmware/feeder_v3/feeder_v3.ino)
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
- Build 2 battery life: measure servo idle current; if high, add a MOSFET to cut servo power, and power down the HX711.
- Build 2 not test-printed: check LOLIN32 pin rows vs the pad map, PIN1_FROM_USB_EDGE, USB_DX and USB_OH before printing
  the PCB plates and the base.
- With MAX_TILT 40 the shelf edge passes 1–1.6 mm from the chute between 25–32° tilt: possible kibble pinch.
