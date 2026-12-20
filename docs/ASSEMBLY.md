# DIY cat feeder – build 2: print & assembly guide

This is the second feeder. It is the same tilting-shelf feeder as build 1 ([`ASSEMBLY_build1.md`](ASSEMBLY_build1.md)), with these changes:

- **Battery powered.** A WEMOS LOLIN32 Lite and one 18650 cell replace the USB-powered ESP32-C3. The USB-C port sits right behind a USB-C-sized hole in the back wall and charges the battery.
- **Everything goes on one DIY PCB** (`pcb/`): the servo header, the button, the HX711, the battery, the buzzer, and the parts the circuit needs.
- **Piezo buzzer.** It beeps when you tare (long press on the button).
- **Low-battery warning.** The red LED in the button flashes once a second when the battery needs charging.
- **The hopper is screwed to the dispenser** from below, so pulling the lid can't lift the hopper and spill kibble.
- **The scale tray is locked to the plinth with 2 screws** (was 1), so it stays aligned.
- **A hole in the base floor** lets the scale wires go from the plinth up to the PCB.
- **A bottom plate closes the plinth.**

![Base layout](images/base_v3_layout.png)

## Parts (`out_v3/`)

| # | File | Changed since build 1? | Print orientation / notes |
|---|------|---|---|
| 01 | base | **yes** | As exported (open top up). No supports. New: 3 PCB standoffs, a pocket in the back wall for the LOLIN32's edge with a USB-C-sized hole, battery rails with an M2 insert hole, scale-wire slot, ear screws from below. The old ESP32 bosses are gone. |
| 02 | shelf_housing | **yes** | Upright, as exported, same supports as before. New: thicker ears (6 mm) with inserts from below, front ears at x 70, two hopper tabs on gussets (no support needed), 2 pads (45° gussets) with M3 inserts for the roof; their holes are square to the sloped pad top (7.5° from vertical), so press the insert in square to the pad, not straight down. |
| 02b | housing_roof | **new** | Flat, as exported (top face on the bed), no supports. Covers the open top of the housing in front of the lip, so kibble kicked up by the shake can't jump over the side walls into the base. |
| 03–06 | shelf, key_shaft, servo_coupler, servo_bracket | no | As in build 1. |
| 07 | hopper | **yes** | Upside down, as exported, no supports. New: 2 bosses under the funnel for the hopper screws; **26 mm taller** (3.33 L usable, about 1 kg of light kibble at 300 g/L). |
| 07c | hopper_extension_ring | **repair** | Only if your hopper was printed at the old height (200 mm, before the +26 mm). Print top rim down, lip up, no supports, same filament as the hopper (its project copies the hopper's settings: PETG); ~1 h 15, 48 g. Glue it on the hopper's top rim (CA or epoxy) with its 6 mm lip inside the hopper (0.15 mm play): the sleeve hides the joint, the lid closes on the ring. |
| 08 | sleeve | **yes** | Wood PLA, upright as exported (chamfer end on the bed), no supports. 182 × 182 × 212 mm, about 420 g. Plain ring at the bottom (sits on the hopper's chamfer, flush with the hopper band) and at the top (8 mm visible under the lid); it stands on the 1.6 mm bottom edge, so its Bambu project adds a 6 mm brim. One piece instead of build 1's 2 rings + 64 glued bars: closed skin, the 64 slats alternate full height / 1.5 mm lower. Same fit on the hopper and under the lid. **Wood grain:** its Bambu project `print/08_sleeve.3mf` has a wood-grain modifier (tilted growth rings, fuzzy skin on the outer wall inside them; made by `tools/wood_grain.py`), giving arched fibre bands on every side (`docs/images/sleeve_wood_grain.png`); about 21 h 20 to print. Best with wood PLA or matte brown PLA; finish with oil rather than sanding. |
| 09 / 09b | lid / TPU seal | no | As in build 1. |
| 10 | plinth | **yes** | Upright, as exported. New: wider arch (44 mm), 2 lock-screw holes, posts end 5 mm above the floor with M3 inserts underneath. |
| 10b | plinth_bottom_plate | **new** | Flat, as exported (screw-head pockets on the bed). 2.5 mm plate with a 5 mm pad under each post. |
| 11 | flap | **removed** | Build 2 has no flap: the base has no hinge lugs or pin hole, the outlet stays open. |
| 16 | scale_pan | **yes** | Upright, as exported, no supports. New: wider tongue and hook block, 2 lock screws, wire hole moved to y +15, the +x landing pad moved to x 56 (with the cover screw above it). |
| 16b | hx711_cradle | **new** | Flat, as exported (walls up), no supports, ~2 g. For the HW-031 HX711 (≈ 24.8 × 16.2 mm, no mounting holes): screws onto the pan's 2 HX711 posts with 2 × M3 × 8 (was M3 × 6) and rests on the far-end rest. Drop the board in components up and press: 2 lips clip its long edges. The pin edges stay open: VCC/SCK/DT/GND toward the back (−x), E+/E−/A−/A+/B−/B+ toward the front. Solder the wires straight on the pads (no header pins: no room under the plate for Dupont plugs). |
| 19 | button_adapter | **new** | Flange face on the bed (as exported), no supports, ~1 g. For a 19 mm button (body Ø19, head Ø21.75: it slips through the base's 22.4 mm hole). Push its sleeve into the hole from outside, put the button through it, and tighten the button's nut inside: it clamps flange + wall (4.6 mm, the button takes 5 max). |
| 17 | scale_plate | **yes** | Upside down, as exported. Wider notch for the two lock-screw heads. The 4 cover holes now take **M2 heat inserts** (Ø3.2 × 4.5 at the bottom of each Ø6.2 well); the +x hole moved from x 62 to 56 so it sits inside the bowl edge. |
| 18 | scale_plate_cover | **yes** | **One part now: the bowl edge (18b) is merged into the cover.** Print upright (skirt on the bed) with supports under the deck and the 4 pegs (tree supports work); the visible top stays clean. Holes for M2 round-head screws: Ø2.4 through, Ø4.6 × 2.0 pocket for the head. |
| pcb | feeder_pcb_male / feeder_pcb_female | **new** | PETG or ASA. Male: ridges up. Female: as exported (grooves up). |

The adapter (15) and the ESP32-C3 cradle are no longer used: the PCB screws straight onto the base standoffs.

## Hardware

| Where | What |
|---|---|
| Base → plinth | 4 × M4 heat inserts (plinth post tops) + 4 × M4 × 12 bolts from inside the base (same as build 1) |
| PCB → base | 3 × M3 heat inserts (standoffs) + 3 × M3 × 8; a 4th standoff under the cut corner just supports the board |
| Shelf module → base floor | 4 × M3 heat inserts **pressed into the bottom of the 4 ears** + 4 × M3 × 8 **from below**, through the floor (no nuts any more) |
| Roof → shelf housing | 2 × M3 heat inserts (pads on the housing side walls, from the top) + 2 × M3 × 8 |
| Hopper → shelf module | 2 × M3 heat inserts in the hopper bosses + 2 × M3 × 10 up through the module tabs |
| Bottom plate → plinth | 4 × M3 heat inserts (bottom of the posts) + 4 × M3 × 8 round head (pan or button head; the heads sit in 6.6 × 2.8 mm pockets) |
| Scale tray → plinth | **2** × M3 × 16 |
| Scale | as build 1: 4 × M4 × 10, 2 × M3 × 8 (HX711 cradle 16b), cover 4 × M2 heat inserts (in the plate wells) + 4 × M2 × 10 round head (pan or button head; × 12 also fits) |
| Shelf module | M4 pivot bolt, 3 × M3 × 20 (servo bracket), 2 × M2 × 8 (servo), return spring |
| 18650 holder | 1 × M2 heat insert (pressed into the floor from the top, in the middle of the holder seat) + 1 × M2 screw through the hole in the middle of the holder |

**Electronics:**
- WEMOS LOLIN32 Lite with male headers, soldered pins down, with the plastic spacer under the board.
- One protected 18650 cell and a single-cell 18650 holder with wires. The holder is assumed to be 77 × 21 mm.
- **Remove the LOLIN32's JST battery socket** (hot air, or cut it and clean the pads). A short cable from J3 is soldered to its two pads; this lets the board sit against the back wall.
- MG90S servo.
- Push button with a red LED rated 3–6 V: a 22 mm one fits the hole as is; a 19 mm one (head ≤ 21.75) goes in with the button adapter (19).
- HX711 board and the 5 kg bar load cell.
- A 4-pin plug and socket (Dupont or JST-XH) in the HX711 cable, inside the plinth, so the scale tray can come off.
- Copper tape for the DIY PCB.
- **JST PH 2.0 mm:** 2 × 2-pin straight headers (B2B-PH-K-S), 2 × 4-pin straight headers (B4B-PH-K-S), and the matching pre-crimped cables (2 × 2-pin, 2 × 4-pin, ~15–20 cm). Pre-crimped cables have no fixed colour order: check each one against the table below before powering up.
- On-board parts:
  - **J1:** 3-pin header, 2.54 mm (the servo keeps its own plug)
  - **C1:** 1000 µF 10 V electrolytic, 10 mm can, 5 mm lead spacing
  - **R1:** 68 Ω
  - **R2, R3:** 100 kΩ each
  - **BZ1:** passive piezo buzzer, 22 mm, pins 10 mm apart. It sits on a tab at the end of the board opposite the USB (the board is 90.5 mm long there).

## Electronics (DIY PCB)

Files in `pcb/`:
- `feeder_pcb_padmap.png`: board view
- `feeder_pcb_connected.png`: what plugs into each connector
- `feeder_pcb_cut_template.pdf`: 1:1 copper cutting template
- `make_pcb.py`: the generator

![Connected view](../pcb/feeder_pcb_connected.png)

No wire goes through the board. Every pin and lead comes up **beside** its copper strip, never through it; you solder pin and copper together in the cover window. Every off-board part plugs into a JST PH header. The headers sit on the module side, so the cables plug in from above.

| Connector | Pin | Net | Goes to | GPIO |
|---|---|---|---|---|
| J2 (cell) | 1 / 2 | BAT+ / GND | 18650 holder + / − | – |
| J3 (ESP bat) | 1 / 2 | BAT+ / GND | LOLIN32 battery pads (where the JST socket was) + / −. **Check the polarity on the silkscreen.** | – |
| J4 (HX711) | 1 / 2 / 3 / 4 | SCK / GND / DT / 3V3 | HX711 SCK / GND / DT / VCC | 17 / – / 18 / – |
| J5 (button) | 1 / 2 / 3 / 4 | BTN / GND / LED+ / GND | button NO / C / LED / LED (the LED lights both ways: no polarity) | 4 / – / 13 via R1 / – |
| J1 (servo) | − + S | GND / BAT+ / SERVO | servo plug brown / red / orange | 27 |
| BZ1 (on the tab) | | BUZ / GND | 22 mm piezo buzzer | 25 |
| R2/R3 | | | battery voltage divider | 36 (VP) |

Pin 1 of each JST header is engraved "1" on the cover and drawn as a square in both pictures. The J references are also engraved on the module side of the male plate.

**Power.** The servo runs straight from the battery (3.0–4.2 V). It has a bit less torque than on 5 V; C1 smooths the current peaks.

**Without a cell in the holder the servo doesn't move**, even with USB plugged in. The LOLIN32 charges the cell through USB-C.

**Building the board:**
1. Cut the copper strips with the 1:1 template and lay them on the ridges of the male plate, whole: there are no holes to punch. Overlap them at the corners. The GND spine, the left GND strip and the buzzer strip are each in two pieces (longer than the tape), overlapped under a window.
2. From the smooth side of the male plate, push through the LOLIN32 pins, J1, the 4 JST PH headers and the leads of C1, R1–R3 and BZ1. Each one comes up beside its strip. The LOLIN32 goes components up, with the USB-C at the notch end. Bend the wire leads (C1, R1–R3, BZ1) over onto the copper next to their hole.
3. Press the cover on and screw it down. Solder every pin and lead through its window, heating pin and copper together so the solder bridges the small gap. Then solder the corners.
4. Check for shorts with a multimeter, especially between the JST pins (2.0 mm apart).
5. Solder the J3 cable's free end to the LOLIN32's battery pads, and the J2, J4 and J5 cables to the holder, the HX711 lead and the button. Plug the cables in last.

**Check before printing the plates and the base:** compare the pin labels on your board with `feeder_pcb_padmap.png`. Three values come from your photo; measure them, set them at the top of `pcb/make_pcb.py`, and regenerate (PCB first, then the base):
- `PIN1_FROM_USB_EDGE` (13.1 mm): from the board's USB edge to the centre of the G pin.
- `USB_DX` (6.1 mm): USB-C centre from the board's centre line.
- `USB_OH` (0.5 mm): how far the USB-C receptacle's face sticks out past the board's edge. The cable's plug body stops at the outside of the wall, 1.2 mm in front of the port; that's like a thick phone case, so most cables reach.

The module sticks out 1.6 mm past the plates' edge; it goes into a pocket in the back wall. The plates have one corner cut round to clear the base's rounded corner, so there are 3 screws plus a 4th support post (no screw) under that corner.

## Assembly order

1. **Inserts:**
   - base PCB standoffs (3 × M3; the 4th, smaller one has no insert)
   - plinth post tops (4 × M4) and post bottoms (4 × M3)
   - bottom of the 4 shelf-module ears (4 × M3)
   - the 2 hopper bosses (2 × M3)
2. **Bolt the base onto the plinth** with the 4 × M4 × 12 from inside the base. The bay faces the front.
3. **Button** in the side wall, with its J5 cable soldered on. Run the cable along the back to the PCB.
4. **PCB.**
   - Plug the J4 cable in and pass it down through the slot in the floor, in front of the board. Plug in J3 (LOLIN32 battery pads) and J5.
   - Set the board on its 4 standoffs about 3 mm from the back wall, module side up, USB-C toward the wall. Slide it back until the module's edge sits in the wall pocket and the USB-C port lines up with the hole (the screw holes are 3 mm slots). Fix it with 3 × M3 × 8.
5. **18650 holder** between the two rails behind the shelf module, one M2 screw in its middle hole; plug its cable into J2. Leave the cell out for now.
6. **Upload `firmware/feeder_v4/feeder_v4.ino`** through USB-C, with board "WEMOS LOLIN32 Lite".
7. **Shelf module.**
   - Build it as before: shelf, key shaft, M4 pivot, coupler, spring.
   - Put the cell in, plug the servo onto J1, and let it go to `REST_ANGLE`.
   - Fit the horn at that angle, then the servo and bracket.
   - Check the shelf tilts freely, then lay the roof (02b) on the side walls (its tongue goes between the two short wall ends behind the lip) and fix it with 2 × M3 × 8 into the pads. It has to go on before the hopper.
8. **Hopper + module = one unit.**
   - Set the hopper upside down (open top on the table, the way it was printed) and lower the module upside down over the spigot.
   - Drive 2 × M3 × 10 through the two module tabs into the hopper bosses.
   - Then slide the sleeve (08) over the hopper from the top until it sits on the hopper's chamfer (no glue), and fit the lid.
9. **Set the unit into the base.**
   - The servo plug is already on J1, so lower the unit carefully and keep the cable clear.
   - The 4 ears land on the 4 floor holes.
   - From below, through the plinth (bottom plate off), screw 4 × M3 × 8 up through the floor into the ear inserts.
10. **Scale tray.** Build it as in build 1, then:
    - Run the HX711 wires out through the hole in the back of the pan, over the tongue beside the hook block, and into the plinth.
    - Lower the feeder so the plinth's bay wall drops between the tray and the hook block.
    - Fix it with **2** × M3 × 16 from inside the pan.
    - Inside the plinth, plug the HX711 wires into the lead that comes down from the PCB.
    - Cover: press an M2 insert into the bottom of each of the plate's 4 wells first (before the plate goes on). Set the cover on with its pegs in the wells and fix it with 4 × M2 × 10 round head. All 4 heads are inside the bowl edge.
11. **Bottom plate:** 4 × M3 × 8 round head into the posts.

To take the hopper off later: remove the bottom plate, undo the 4 ear screws from below, and lift the hopper and the module out together.

## First run

1. Open the Serial Monitor at 115200 baud. The feeder stays awake for 5 minutes after power-up and after every Serial command.
2. Hopper empty: send `r`, `t`, `c` and check that the shelf tips **forward**.
3. Calibrate the scale: `z` with the empty bowl, then `k <grams>` with a known weight. A long press on the button also tares; it beeps when the zero is saved, and gives three low beeps if the HX711 doesn't answer.
4. Send `b` to read the battery. If a multimeter on the cell disagrees, set `VBAT_CAL` = multimeter ÷ reading.

**Low battery:** below 3.45 V at rest, the button's red LED flashes once a second. It stops above 3.6 V. Plug a USB-C charger into the back.

**Battery life:** the ESP32 sleeps between scale readings (light sleep, roughly 2–3 mA with the HX711). How long a 3500 mAh cell lasts depends mostly on how much the servo draws at rest, which I haven't measured. Expect roughly 2–6 weeks. With `LIGHT_SLEEP = false` it is only 4–5 days.

The scale part and its settings are unchanged; see the scale section in [`ASSEMBLY_build1.md`](ASSEMBLY_build1.md).
