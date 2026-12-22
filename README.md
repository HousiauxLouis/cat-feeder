<h1 align="center">DIY automatic cat feeder</h1>

<p align="center">
  A 3D-printed feeder that weighs the bowl and tops it up on its own.<br>
  A tilting-shelf dispenser with no auger and no rotating disc, so kibble has nothing to jam in.<br>
  A load-cell scale, an ESP32 on a home-made copper-tape PCB, and an 18650 backup battery.
</p>

<p align="center">
  <img src="docs/images/3d/feeder.png" alt="The cat feeder: hopper with wooden slat sleeve on top, base with the dispenser, bowl on its scale in front" width="420">
</p>

<p align="center">
  <a href="https://claude.ai/artifact/FQhuW8ebpPDG5XnJNw6nEK"><b>Explore it in 3D</b></a> ·
  <a href="docs/ASSEMBLY.md"><b>Assembly guide</b></a> ·
  <a href="#build-the-files"><b>Build the files</b></a>
</p>

---

## How it works

<table>
<tr>
<td width="52%"><img src="docs/images/3d/section.png" alt="Cut through the middle of the feeder: hopper funnel, shelf module with its chute, bowl on the scale"></td>
<td>

**1. Hopper.** About 3.3 L, or roughly 1 kg of kibble. A funnel leads down to the shelf module.

**2. Shelf, resting level.** Kibble falls onto a small shelf under a lip. It forms a heap at its natural slope, the
*angle of repose*, and stops by itself. No gate or flap is needed, and a spring holds the shelf level whenever the
servo is unpowered.

**3. Servo tips and shakes.** The servo tilts the shelf forward past that slope, then shakes it a few times. A small
portion walks off the front edge into a 45° chute, and the bowl catches it.

**4. Back to level.** The flow stops on its own as soon as the shelf is level again.

**5. Scale.** The bowl sits on a plate carried only by a 5 kg bar load cell. The HX711 board weighs it about ten
times per second.

</td>
</tr>
</table>

### The feeding logic

```mermaid
flowchart LR
  W[Weigh the bowl] -->|below 40 g for 8 s| M[Meal starts]
  M --> B[Tilt + shake<br>one small portion]
  B --> S[Wait 5 s, weigh]
  S -->|below 70 g| B
  S -->|70 g reached| W
  S -->|4 portions gave nothing| E[Hopper empty:<br>button LED on]
```

- **Top-up, not timed meals.** When the bowl drops below **40 g**, the feeder dispenses small portions until it holds
  **70 g**.
- **Self-calibrating tilt.** The right angle depends on the kibble and the spring. The feeder starts with a small
  angle and adjusts it after every portion, aiming for **3–8 g** each time. The learnt angle is saved, so it survives
  restarts.
- **Hopper empty.** Several portions that give almost nothing turn the button's red LED on. Refill, press the button,
  and the shelf goes back to the last angle that worked, so a full hopper doesn't spill.
- **Safety limits.** Nothing is dispensed when the bowl is missing or the cat stands on the plate. The firmware also
  caps the number of portions per meal and per hour.

### The button

| Press | Does |
|---|---|
| Short | Fills the bowl to 70 g now: 1 beep if it is already full, 2 beeps if there is no bowl |
| Hold 2 s | Tare with the empty bowl in place (beep) |
| 3 quick presses | Deep sleep, with a falling beep. One press wakes it, with a rising beep |
| Red LED | Steady: hopper empty. Slow blink: battery low, and the slower it blinks, the emptier the battery |

---

## Inside

<p align="center">
  <img src="docs/images/3d/inside.png" alt="Base with the hopper removed: shelf module and servo in the middle, PCB with the LOLIN32 at the back left, bowl on the scale in front" width="640">
</p>

- **Electronics.** A WEMOS LOLIN32 Lite (ESP32) sits on a two-plate printed PCB. The copper tape is clamped between
  the plates, and the USB-C port lines up with a hole in the back wall. The 18650 cell in the base keeps it running
  through power cuts.
- **Pins and parts.** Servo on GPIO 27, button on 4, button LED on 13, piezo buzzer on 25, battery sense on 36,
  HX711 on 18 / 17. See the [PCB wiring view](pcb/feeder_pcb_connected_top.png).
- **Printing.** PETG for the base, hopper and scale, PLA for the shelf module, wood PLA for the slat sleeve, TPU for
  the lid seal. Ready-made Bambu Studio projects are in [`print/`](print/).

---

## Material list

<table>
<tr><td valign="top" width="50%">

**Electronics**

| Qty | Part |
|---|---|
| 1 | WEMOS LOLIN32 Lite, USB-C version (ESP32) |
| 1 | 18650 Li-ion cell (3400 mAh used) + single-cell holder |
| 1 | Micro servo MG90S type, metal gears (MF90 used) |
| 1 | Bar load cell 5 kg, 75 mm, M4 holes |
| 1 | HX711 board, HW-031 (≈ 24.8 × 16.2 mm) |
| 1 | 22 mm push button with red LED (3–6 V) |
| 1 | Passive piezo buzzer 22 mm, pins 10 mm apart |
| 1 | Capacitor 1000 µF 10 V electrolytic |
| 1 + 2 | Resistors ¼ W: 68 Ω, 2 × 100 kΩ |
| 2 + 2 | JST PH 2.0 headers + cables: 2-pin (B2B-PH-K-S), 4-pin (B4B-PH-K-S) |
| 1 | 3-pin 2.54 mm header (servo plug) |
| – | Copper tape (strips up to 50 mm long), solder, hookup wire |
| 1 | USB-C cable + 5 V charger |

**Other**

| Qty | Part |
|---|---|
| 1 | Bowl, ≈ 145 mm top / 130 mm bottom / 37 mm tall |
| 1 | Small return spring for the shelf lever |

</td><td valign="top">

**Screws and heat-set inserts**

| Qty | Part | Where |
|---|---|---|
| 4 | M4 heat-set insert | plinth post tops |
| 4 | M4 × 12 | base → plinth |
| 4 | M4 × 10 | load cell |
| 1 | M4 bolt | shelf pivot |
| 15 | M3 heat-set insert | PCB, plinth, module ears, roof, hopper |
| 11 | M3 × 8 | PCB, module ears, roof, HX711 cradle |
| 4 | M3 × 8 round head | bottom plate |
| 2 | M3 × 10 | hopper → module |
| 2 | M3 × 16 | scale tray lock |
| 3 | M3 × 20 | servo bracket |
| 5 | M2 heat-set insert | scale plate (4), battery holder (1) |
| 4 | M2 × 10 round head | plate cover |
| 2 | M2 × 8 | servo |
| 1 | M2 screw | battery holder |

**Filament**

| Material | Parts |
|---|---|
| PETG | base, plinth, bottom plate, hopper, lid, scale pan, plate, cover, HX711 cradle, button adapter |
| PLA | shelf module (housing, roof, shelf, shaft, coupler, bracket) |
| Wood PLA | slat sleeve |
| TPU | lid seal |
| PETG or ASA | PCB plates |

</td></tr>
</table>

Exact print orientations and every screw's place are in the [assembly guide](docs/ASSEMBLY.md).

---

## Repository

| Path | What |
|---|---|
| `full_feeder_v2.py`, `shelf_module.py`, `base_v3.py`, `plate_cover.py` | CAD in Python ([manifold3d](https://github.com/elalish/manifold)) |
| `pcb/make_pcb.py` | DIY PCB generator: printable plates, pad map, wiring view, copper cutting template |
| `check_v2.py` | Interference and clearance checks for the whole assembly |
| `out_v3/`, `print/` | STLs and Bambu Studio projects (build 2, current) |
| `firmware/feeder_v4/` | Arduino firmware for build 2 (LOLIN32 Lite, battery, buzzer, self-calibrating tilt) |
| `docs/ASSEMBLY.md` | Build 2 assembly guide |
| `out_v2/`, `firmware/feeder_v3/`, `docs/ASSEMBLY_build1.md` | Build 1, the first feeder (ESP32-C3, USB powered), kept as built |
| `legacy/` | Earlier designs: rotating disc, scoop |

## Build the files

```bash
python3 -m venv .venv && .venv/bin/pip install "manifold3d==3.5.5" trimesh shapely mapbox_earcut matplotlib numpy
(cd pcb && ../.venv/bin/python make_pcb.py)          # PCB first: the base reads its geometry
.venv/bin/python full_feeder_v2.py && .venv/bin/python base_v3.py && .venv/bin/python plate_cover.py
.venv/bin/python check_v2.py                         # must end with "PROBLEMS: none"

arduino-cli compile --fqbn esp32:esp32:lolin32-lite firmware/feeder_v4
```

First calibration in the serial monitor (115200 baud): put the empty bowl on the plate and send `z`, then put a known
weight in it and send `k <grams>`. `CLAUDE.md` holds the detailed design notes, wiring and firmware settings.

<p align="center"><sub>3D views rendered from the <a href="https://claude.ai/artifact/FQhuW8ebpPDG5XnJNw6nEK">3D Builds model</a> of the assembly.</sub></p>
