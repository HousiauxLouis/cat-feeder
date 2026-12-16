# DIY cat feeder v2 – print & assembly guide

Same feeder as v1 (base, hopper, slat sleeve, lid, flap, ESP32-C3), now standing on a full plinth with a round scale tray for a bought bowl,, but the rotating disc is replaced by the **tilting shelf** you tested. The shelf module stands on the base floor, and the hopper funnel now ends in a wide spigot that drops into the module's duct. The spigot's front wall is the lip over the shelf. Its back wall goes on down to 1 mm above the shelf, so crumbs can't get into the crack behind the shelf.

What's gone: bottom plate, disc, rollers, top plate, spacers, the anti-jam rubber strip, the 3 posts and the ramp in the base.

Hopper capacity: about 2.6 L, roughly 1.2 kg of kibble. Minimum print bed: 190 × 190 mm. The hopper is 205 mm tall.

## Parts

| # | File | Colour | Print orientation / notes |
|---|------|--------|---------------------------|
| 01 | base | dark | As exported (open top up). No supports. |
| 02 | shelf_housing | any | Upright, as exported. Supports only for the small round parts on the servo side (pads, band posts, bearing hole). Same part as T1 of the test module. |
| 03 | shelf | any | Top face down. |
| 04 | key_shaft | any | Standing. 100% infill. |
| 05 | servo_coupler | any | Flat, as exported. The lever sits 2.2 mm above the bed (room for the spring's hook): supports (touching the build plate) under it. 100% infill. |
| 06 | servo_bracket | any | Plate on the bed, pillars up. |
| 07 | hopper | dark | Upside down (open top on the bed), as exported. No supports: the funnel is 60–68°. |
| 08a | sleeve_ring_bottom | wood PLA | Flat, pockets up. No supports. |
| 08b | sleeve_ring_top | wood PLA | Flat, as exported (slots up). No supports. |
| 08c/08d | sleeve_bar ×64 | wood PLA | Lying flat (174 mm). 08d = a plate of 16 bars: print it 4 times. |
| 09 | lid | dark | Upside down (flat top on the bed). |
| 09b | lid_seal_TPU | TPU (95A) | Flat. |
| 10 | plinth | wood PLA or dark | Upright, as exported. No supports. Replaces the 4 legs: full base under the feeder, 68 mm tall, with a round bay at the front for the bowl tray. |
| 11 | flap | wood PLA | Flat. Now 63 mm wide to cover the wider outlet. |
| 14a | feeder_pcb_male | PETG/ASA | Ridges up, as exported. DIY PCB, plate 1: one ridge per copper trace. |
| 14b | feeder_pcb_female | PETG/ASA | As exported (grooves up). DIY PCB, plate 2: cover with the solder windows and labels. |
| 15 | feeder_pcb_adapter | any | As exported, no supports (one 20 mm bridge). Carries the PCB on the two floor bosses of the base; replaces the ESP32 cradle and clip. |
| 16 | scale_pan | dark | Upright, as exported, no supports. Round tray with the pad for the load cell, the HX711 tray and the lock tab at the back. |
| 17 | scale_plate | dark | Upside down, as exported: flat top on the bed, no supports. Bolts onto the free end of the load cell. |
| 18 | scale_plate_cover | dark | Upside down, as exported (top face on the bed), no supports. Screws onto the plate through its 4 former stop holes; skirt down to 1.5 mm above the floor; back edge follows the plinth (1 mm gap), around its rounded corners too. |
| 18b | bowl_edge_ring | dark | Upside down, as exported. Presses into the groove of the cover: holds a bowl 130 mm at the bottom. |

**If you already printed the test module:** parts 02–06 are the same as T1, T2, T6, T3 and T5, so reuse them. Only the test hopper (T4) is replaced by the real hopper.

## Hardware

- **Shelf module → base floor:** 4 × M3 × 10 screws and 4 M3 nuts. The nuts sit in the hex recesses under the base floor.
- **Shelf pivot:** 1 × M4 bolt as the axle on the left side, as in the test module.
- **Servo bracket:** 3 × M3 × 20 screws into the pads of the housing. **Servo:** 2 × M2 × 8 screws.
- **Return band:** 1 small rubber band or hair elastic, lever → hook post.
- **Plinth:** 4 × M4 heat inserts (in the top of its 4 posts), 4 × M4 × 12 bolts from inside the base: the same inserts and bolts as the legs.
- **PCB + adapter:** the 2 M3 heat inserts already in the base floor bosses, 2 × M3 × 12 and 2 × M3 × 10 screws.
- **Flap hinge:** 1 piece of 1.75 mm filament, about 80 mm long.
- **Button:** 1 × 22 mm metal push button in the side hole (wall 3 mm).
- **Electronics:** 470–1000 µF capacitor across the servo's + and −.

## Assembly order

1. Press the M3 inserts into the 2 bosses at the back-left of the base floor, and the M4 inserts into the 4 posts of the plinth. Bolt the base onto the plinth with the 4 × M4 × 12 (the bay faces the front, under the outlet).
2. Mount the PCB with the ESP32 on its adapter over the 2 floor bosses (see Electronics). The USB-C port sits right behind the hole in the back wall.
3. Build the shelf module as for the test: shelf, key shaft, M4 pivot, coupler with the lever pointing down, rubber band. Leave the servo off for now.
4. Put an M3 nut in each of the 4 hex recesses under the base floor (a bit of tape holds them). Set the module on the floor, **chute toward the front**: the end of the chute touches the inside of the front wall and lines up with the outlet. Screw the 4 ears down with M3 × 10.
5. Upload `feeder_v3.ino`. The servo goes to `REST_ANGLE` (90°). Fit the horn at that angle, then the servo and bracket (3 × M3 × 20), with the horn in the coupler slot and the servo tabs flat on the bracket.
6. Wire the servo, the side button and the HX711 to the ESP32 (see Electronics). The servo cable runs along the floor on the right, then to the back-left.
7. Hinge the flap with the filament pin.
8. **Sleeve (see-through kit):** put a drop of superglue in each pocket of the bottom ring (08a) and push the 64 bars in, 5 mm deep. Slide the bottom ring with its bars over the hopper from the top, down onto the hopper's chamfer. Put the top ring (08b) on the hopper top, then clip each bar top into its slot from the outside, with a dot of glue. The lid skirt covers the top ring and holds the bars. Then set the hopper on the base. The spigot at the bottom of the funnel drops into the module duct (0.4 mm play all round), and the hopper rests on the base, not on the module. The back wall of the spigot sticks out 19 mm under the hopper: don't set the hopper down on it when it's off the feeder. Put the seal in the lid and press the lid on.
9. Build the scale tray (see below). Pass the switch wire through the hole at the back of the tray, lay it beside the hook block, and lower the feeder so the bay wall of the plinth drops between the tray and the hook block: the tray is now locked to the feeder. Inside the plinth, bring the wire up through one of the two small holes in the base floor (front corners) to the ESP32.

## First run

1. With the hopper empty, send `r`, `t`, `c` in the Serial Monitor. Check the shelf tips **forward** (front edge down); if not, change `TILT_DIR`. The sketch starts with your `-1`.
2. Fill the hopper. Nothing must come out at rest, even when you tap the feeder.
3. Calibrate the scale (`z`, then `k <grams>`, see below). With the bowl empty, a meal then starts after 8 s: one burst, 5 s pause, weigh, and so on until `TARGET_GRAMS` is in the bowl.

**Serial commands:** `a` switches automatic mode on or off, `w` shows the weight, `z` zeroes the scale, `k <grams>` calibrates it. The scale settings are described in the scale section below.

## Electronics (DIY PCB)

The ESP32-C3 SuperMini plugs into a home-made board: two printed plates with copper tape between them (files in the `pcb` folder: pad map, connected view, 1:1 cutting template, generator script).

| What | Where on the PCB | ESP32 pin |
|---|---|---|
| Servo | header J1, plug order −, +, S | GPIO 1 |
| Side button | pads BTN and GND | GPIO 0 |
| HX711 VCC / GND | pads 3V3 and GND | 3V3 / GND |
| HX711 DT | pad DT | GPIO 5 |
| HX711 SCK | pad SCK | GPIO 7 |
| Capacitor C1, 470–1000 µF | on the board, across 5V and GND next to J1 | – |

`feeder_v3.ino` already uses these pins. Power: USB-C through the back wall.

**Building the board:**
1. Cut the copper strips with the 1:1 template and lay them on the ridges of the male plate; overlap them at the corners.
2. Push the ESP32 (USB at the notch), the capacitor (+ toward the board's middle) and the 3-pin header through from the smooth side of the male plate.
3. Press the cover on and solder every pin, lead and corner through its window. Solder the button and HX711 wires into their holes.

**Mounting it in the base (no change to the base):**
1. Remove the old cradle. Set the adapter on the floor so its two big caps sit over the two floor bosses.
2. Lay the PCB on the adapter, ESP32 on top, USB-C toward the hole in the back wall.
3. Two M3 × 12 through the PCB's top holes and the caps into the floor inserts; two M3 × 10 through the bottom holes into the adapter's posts. The four holes are slots: slide the board until the USB-C port sits just behind the wall hole, then tighten.

## Scale tray (load cell + HX711)

**How it works:** the bowl stands on a round plate that is carried only by a bar load cell. The back end of the bar is bolted down onto the tray; the front end is bolted up to the plate. Tray and plate never touch each other. The HX711 board reads the bar and the ESP32 knows the weight of kibble in the bowl, in grams. No springs, no switch, nothing to adjust mechanically.

**Parts:**
- 1 bar load cell, 75 mm long, M4 holes (the model assumes a 12.7 × 12.7 mm section).
- 1 HX711 board (34 × 21 mm, 2 mounting holes on one short edge) + 2 × M3 × 6 screws.
- 4 × M4 × 10 socket-head screws: 2 from under the tray, 2 from the top of the plate.
- 1 × M3 × 16 screw: locks the tray to the plinth.
- 4 × M3 × 16 screws: adjustable overload stops in the plate.
- Your bowl (up to 145 mm wide; 37 mm tall leaves 5.8 mm under the feeder).

**Assembly:**
1. **Bar onto the tray:** lay the bar on the pad between the two small walls, with its **wire end at the back** (feeder side) and the arrow on its end label pointing **down**. Turn the tray over and fit 2 × M4 × 10 from below; the heads sink flush into the tray. The hole nearest the middle of the bar is a slot, so the screws find the threads whatever the exact spacing.
2. **HX711:** solder the 4 load-cell wires (red → E+, black → E−, white → A−, green → A+) and 4 wires for the ESP32 (VCC, GND, DT, SCK). Screw the board onto its two posts beside the bar with 2 × M3 × 6 (or M2.5) through its two mounting holes; the hole edge goes at the back and the other end rests on the small bar. One post has a slot, so hole spacings from 14 to 17 mm fit. Pass the 4 ESP32 wires through the oval hole at the back of the tray.
3. **Lock the tray to the feeder:** lay the wires beside the hook block and lower the feeder so the bay wall of the plinth drops between the tray and the hook block. From inside the tray, push the M3 × 16 through the hole in the raised tab, through the plinth wall, into the hook block.
4. **Plate:** set the plate on the front end of the bar (the boss under the plate has two small walls that sit astride the bar; the notch in the plate's edge goes at the back). Fit 2 × M4 × 10 from the top; the heads sink flush under the bowl.
5. **Plate cover:** set the cover on the plate so its 4 pegs drop into the 4 wells (no stop screws in them), then 4 × M2 × 10 (or × 12) from the top; the heads sink flush. Press the bowl edge ring into the groove of the cover (it also hides the front screw).
6. The skirt of the cover stops 1.5 mm above the floor: if someone leans on the bowl, the skirt lands on the floor before the load cell is overloaded. Check that it does not touch the floor in normal use (`w` must not change when you lift the feeder 1 mm at the front).
7. Check that the plate does not touch the tray anywhere (1.5 mm all round) and that no wire touches the plate or the free half of the bar.

**Wiring:** HX711 VCC → **3V3** pad, GND → GND pad, DT → DT pad (GPIO 5), SCK → SCK pad (GPIO 7) of the PCB. Inside the plinth the 4 wires go up through one of the two small holes in the base floor (front corners) to the ESP32.

**Calibration (once, Serial Monitor at 115200, line ending = Newline):**
1. Empty bowl on the plate → send `z`.
2. Put a known weight in the bowl (100–300 g; weigh it on a kitchen scale) → send `k 200` (use your weight in grams).
3. Send `w` to read the weight. Automatic feeding starts once the scale is calibrated.

Redo `z` with the bowl empty whenever it no longer reads about 0 g (a load cell drifts by a few grams with temperature and time).

**Settings in `feeder_v3.ino`:** `MIN_GRAMS` (a meal starts below this), `TARGET_GRAMS` (the feeder gives bursts until the bowl holds this much), `MAX_BURSTS_PER_MEAL`, `MAX_BURSTS_PER_HOUR`. The feeder never dispenses when the bowl is missing or when something heavy (the cat) is on the plate.

A different bowl or bar: set `BOWL_D`, `BOWL_H`, `CELL_W`, `CELL_H`, `HOLE_PITCH` at the top of `base_v3.py` and re-export.
