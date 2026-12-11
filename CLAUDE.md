# Project: ESP32-S3 mini drone flight controller (brushed 1S whoop)

Summary of earlier chat sessions, written to be continued in Claude Code. Working language: Indonesian in chat; the documents in this repository are in English.

## Goal
Make a flight controller PCB for a 65 mm mini drone. Spec:
- brushed coreless motors (0702/0802), 1S LiPo battery
- control over WiFi from a phone
- target firmware: **ESP-Drone** (github.com/espressif/esp-drone), with the same pin map as the ESP32-S2-Drone V1.2 board

## Environment on this PC (Windows)
- **KiCad 9.0.5** in `D:\KiCad`
  - Python with the `pcbnew` module: `D:\KiCad\bin\python.exe`
  - CLI: `D:\KiCad\bin\kicad-cli.exe`
- **Node 24** and **Java Temurin JRE 25** (used by Freerouting) are installed.
- **The Freerouting plugin** is installed through the KiCad PCM, and the KiCad API is enabled.
- **The `kicad-mcp-server` plugin** (261 tools) is active on the account, but its server fails to start in Claude desktop. Two suspected causes: a name clash of the `kicad` server with the `kicad-mcp` plugin, or its Python not finding KiCad on drive D. The error log has not been checked. The `kicad-mcp` plugin (analysis only) is disabled.
- In Claude Code the most reliable way is to use `kicad-cli` and `D:\KiCad\bin\python.exe` with `import pcbnew` directly.

## Folder contents
| File | Notes |
|---|---|
| `drone_fc.kicad_pro/.kicad_sch/.kicad_pcb` | KiCad project. The board is **placed and routed**; only the remaining issues below are left |
| `drone.kicad_sym`, `sym-lib-table` | Project symbols. All pins are passive |
| `generator/` | Python scripts that produce the schematic and the placement, plus analysis tools. See Generator |
| `riwayat_perbaikan/` | 11 `fix_*.py` scripts **already applied** to the board (2026-11-28/29). Documentation only; do not run them again on the current board. Contents in the table below. Moved here on 2026-11-29 (`fix_cam.py` and `fix_solderpads.py` were adjusted so their paths still point at the project root) |
| `drone.3dshapes/` | Cosmetic VRML 3D models for U1 and J6 (installed by `fix_3dmodels.py`) |
| `drone.pretty`, `fp-lib-table` | Project footprint library: `SolderPad_Batt_J1` and `SolderPad_Motor_J2`..`J5` (one per reference, because the free space in each corner differs) |
| `BOM_drone_fc.csv`, `README.md` | BOM (LCSC column filled in) and user documentation |
| `DRC.rpt` | Latest DRC report |
| `produksi/` | JLCPCB order files: `gerber/`, `drone_fc_gerber_jlcpcb.zip`, `BOM_JLCPCB.csv` and `CPL_JLCPCB.csv` (2026-11-29). Rebuild them whenever the board changes. `render/` holds 3D renders from `kicad-cli pcb render` |
| `3d/` | 3D model of the drone in OpenSCAD (`drone.scad`, `fc_pcb.scad`), frame, tray and camera mount STLs (`stl/cam_mount.stl`), renders, and `render.ps1` (7 collision checks). OpenSCAD 2021.01 is at `D:\OpenSCAD\openscad.com` |
| `generator/gen_scad.py` | Exports the PCB geometry to `3d/pcb_data.scad`. Rerun it whenever the PCB changes. The U1 body is extended by 0.5 mm toward the antenna (`ANTENNA_EXTEND`, datasheet length 20.5 mm) |
| `sim/live/` | **Real-time flight simulator (2026-11-30).** `live/server.py` (tornado, port 8765): 1 kHz live session + three.js r147 viewer (vendored) in a MATLAB figure style (`static/css/figure.css`), phone remote `/hp`, recording → standalone replay HTML (`ekspor.py`, markers `/*__X__*/`), 5 demos. Design `sim/DESAIN_TERBANG.md`, plan `sim/RENCANA_TERBANG.md`. JS tests: `node --test "live/tests_js/*.test.js"`. User guide: README section "Flight simulator" |
| `sim/web/` | **One-file flight simulator (2026-11-30)**, made with the `interactive-physics-sim` skill. `drone_model.js` = JS translation of the plant, MPU-6050, ESP-Drone firmware, trim, SimSession and the live-session rules. `export_data.py` → `data/drone_data.json` (parameters, mass parts per gram, IMU/remap from the PCB, defines, mesh). `build.py` → `drone_sim.html` (1.5 MB, three.js and scene.js/input.js from `live/static` inlined; `lib/` = a copy of the skill's web engine). Contract `tests/test_web_kontrak.py`: JS = Python to ~1e-14. **If the Python sim changes, change drone_model.js too; the contract test fails if you forget** |
| `sim/field/` | **Field test (2026-12-02)**, made with the `project-field-test` skill: fly it yourself in a room with gates, no parameter panels. `gate.js` = preflight gate (current result: A marginal P1/F2, B no camera, C stock IMU remap = fail). Engine = `sim/web/drone_model.js` + `live/static/js/scene.js`. `build.py` → `field_test.html` + `scene.json` + `preflight.json`; check `node check_field.mjs` (13). `serve_field.py` (stdlib, self-signed HTTPS in `cert/`, WS relay) so an iPhone can be a tilt controller. Guide: `sim/field/README.md` |
| `sim/` | **Stability simulation (2026-11-29).** Python (Anaconda `D:\Anaconda\python.exe`): 6-DOF plant + MPU-6050 model + translation of the ESP-Drone firmware at commit `9d5a4f8` (`sim/firmware/`, C reference in `sim/ref/esp-drone/`). `run_checks.py` → `hasil/laporan.md`, 15 checks, about 155 s. Design: `sim/DESAIN.md`, plan: `sim/RENCANA.md`. Tests: `python -m pytest` (169 tests with `-m "slow or not slow"`, including `sim/live/`; 2026-11-30). See Simulation below |

Contents of `riwayat_perbaikan/` (all applied):

| File | Notes |
|---|---|
| `fix_regout.py` | REGOUT fix, **already applied** (2026-11-28). Documentation only. Do not run it again on the fixed board |
| `fix_zones.py` | Pour zone net fix, **already applied** (2026-11-28). Documentation only |
| `fix_bbl1.py` | TPS63001 switch node fix (TODO 2), **already applied** (2026-11-28). Documentation only |
| `fix_m3.py` | M3_NEG and VBAT fix for motor M3 (TODO 3), **already applied** (2026-11-28). Documentation only |
| `fix_solderpads.py` | Option C, **already applied** (2026-11-28): J1–J5 replaced by solder pads. Has a guard, so it changes nothing if run again |
| `fix_power.py` | VBAT/GND power distribution (TODO 4), **already applied** (2026-11-29): 11 vias, 3 stubs and 30 widened VBAT tracks, written as an explicit list. Has a guard |
| `fix_silk.py` | Silkscreen tidy-up (TODO 5), **already applied** (2026-11-29). Has a guard (stops if the text "RST" already exists) |
| `fix_j7j9.py` | Excludes J7–J9 from the BOM and position files in the PCB, **already applied** (2026-11-29). Safe to run again |
| `fix_3dmodels.py` | **Cosmetic** replacement 3D models for U1, U2, U3 and J6, because the originals are missing in KiCad 9 (2026-11-29). U1 and J6 use home-made VRML boxes. `gen_scad.py` uses `HEIGHT_OVERRIDE` so heights for the collision checks still follow the datasheets |
| `fix_cam.py` | Camera power pads J10, **already applied** (2026-11-29). Has a guard |
| `fix_vina.py` | TPS63001 VINA RC filter (R29/C18), **already applied** (2026-11-29). Has a guard (stops if R29 exists) |

## Design (current final)
- **Board:** 29×29 mm, 4 layers, 1.0 mm thick, ENIG, JLCPCB rules. 1.6 mm NPTH mounting holes on a 25.5 mm (whoop) pattern, drawn as circles on Edge.Cuts. Board centre at (100, 100) mm, and the FRONT side is at small y.
- **Layers** (zone nets correct since 2026-11-28):
  - F.Cu: signals and GND pour (`GND_POUR`, net /GND)
  - In1.Cu: solid GND, one unbroken plane of about 722 mm²
  - In2.Cu: **mixed** type, with signals and a VBAT pour (`VBAT_POUR`, net /VBAT). Its fill is one connected area of about 419 mm², and isolated islands are removed automatically
  - B.Cu: signals and GND pour
  - Pads connect to the pours with thermal reliefs. 4 GND pads are set to **solid** because they only got 1 spoke: U2 pin 3, J6 A1/B12, and C11 pad 2
- **U1 ESP32-S3-MINI-1-N8**
  - The footprint is `RF_Module:ESP32-S2-MINI-1`, because KiCad 9 has no S3-MINI-1 yet. **Match its dimensions and pads against the S3 datasheet.**
  - Placed at (102.5, 91.0), on the top side. The antenna part sticks out about 5 mm beyond the front edge, as Espressif recommends.
- **U2 TPS63001DRCR**: buck-boost with a fixed 3.3 V output. FB tied to VOUT, PS/SYNC to GND, EN to VSYS. Footprint `Package_SON:Texas_DRC0010J`.
  - **VINA (pin 8) through an RC filter since 2026-11-29** (`fix_vina.py`), as in TI's typical application: R29 100 Ω 0201 from VSYS and C18 100 nF 0201 to GND. Both are on the bottom side in the gap between U2 and U3 (R29 at (95.95, 98.40), C18 at (96.85, 98.40)); the courtyard gap there is only 1.81 mm, so 0402 does not fit. C18 has its own GND via at (96.85, 97.45). The old B.Cu loop pin 6 ↔ pin 8 is removed.
  - **Note:** the TPS63802 was planned at first, but the KiCad library has no footprint for its DLA package.
- **Inductor L1:** 2.2 µH size 1008, at (89.9, 101.65), bottom side. **Pad 1 (BB_L1) at the top**, level with U2 pin 4, and pad 2 (BB_L2) at the bottom. This orientation was rotated 180° on 2026-11-28.
  - BB_L1: pin 4 → pad 1, 1.75 mm, 0.4–0.5 mm wide, no via.
  - BB_L2: pin 2 → down through the gap between L1 pad 1 and U2 pin 1 → pad 2, 2.7 mm, 0.4 mm wide.
  - +3V3 from the pin 1/pin 10 loop to C7 runs under L1 pad 2, around the NPTH peg hole of J6, 0.25 mm wide.
  - Via CC2 moved to (91.55, 101.95).
- **Power path:**
  - USB → B5819W (D5) → VSYS
  - Battery → PMOS DMG2305UX (Q5) as an ideal diode → VSYS. Q5's gate from VBUS with a 100k pulldown (R20).
- **U3 MPU-6050** on I2C0 (SDA IO11, SCL IO10, INT IO12), address 0x68, on the **bottom side**. So the axes must be flipped in the firmware (`sensors_mpu6050`).
  - **C12 (REGOUT) is 0201** at (101.87, 95.315), top-right of pin 10. REGOUT is routed short from pin 10 on B.Cu.
  - Pin 9 (AD0=GND) is no longer bridged to pin 11. Pin 9 now has its own via at (99.75, 95.88), connected over F.Cu to pad 61 (GND) of U1. One M2_G segment on F.Cu was moved to y 96.33 to make room for that via.
- **Motors:**
  - Driver: 4× AO3400A low-side, 47 Ω gate, 10k pulldown, B5819W flyback
  - **No connectors since 2026-11-28 (option C):** J2–J5 are solder pads for the motor wires on the bottom side. Pad 1 = VBAT (+, with a "+" mark on the silkscreen), pad 2 = M*_NEG. The old pads stay in place and were enlarged into the free space. Sizes 0.8–1.33 × 1.72–2.6 mm with 0.625–0.8 mm gaps between pads. The smallest pad is VBAT of J5 (0.8 × 1.72 mm). Every pad is ≥ 1.95 mm from a mounting hole centre, because a frame post of d 3.2 mm sits there. J3 pad 2 and J5 pad 2 are right at that limit (1.96 mm), so the wires on those two pads must leave away from the post. Before: vertical PicoBlade 53398.
  - Order: M1 front-right J2 (IO5), M2 rear-right J3 (IO6), M3 rear-left J4 (IO3), M4 front-left J5 (IO4)
  - Every M*_NEG track on B.Cu is now 0.5 mm. B.Cu VBAT tracks are 0.5–1.0 mm (widened where they fit, 2026-11-29).
  - **Power distribution (2026-11-29, `fix_power.py`, analysed with `generator/power_solve.py`):**
    - **VBAT vias 0.6/0.3** at (97.85, 113.3) [below J1], (92.45, 88.65) [J5], (107.55, 110.8) [J3], (107.4, 94.0) and (105.92, 95.4) [J2 path, joining the B.Cu track to the In2 VBAT track], and (103.363, 107.274).
    - **GND vias 0.6/0.3** at (102.7, 111.75), (103.5, 111.8) and (102.75, 112.55) [beside the GND pad of J1], (93.313, 104.2) [Q3], and (94.35, 91.937) [Q4].
    - Test load: 4 motors at 1.5 A each, plus Q5 at 0.5 A. **VBAT drop from J1:** M1 44, M2 19, M3 8, M4 46, Q5 46 mV (before: up to 89 mV).
    - **Hottest via:** VBAT 1.8 A at (98.5, 113.3), before 2.9 A. GND 1.5 A, before 5.1 A in one 0.45/0.2 via (105.285, 111.618).
  - **M3 (J4/D13):** M3_NEG from the drain of Q3 runs straight down at x 95.5 to J4 pad 2 and D13 pad 2.
  - **VBAT for J4/D13 goes through the In2 pour.** Topologically it cannot go over B.Cu, because M3_NEG blocks it. The route: VBAT vias (0.6/0.3) at (91.1, 111.8) and (89.7, 112.85) → bottom In2 strip → via (98.5, 113.3) at the bottom end of J1 pad 1. Vias (97.2, 109.5) and (97.25, 108.75) join J1 to the part of the pour above the USB_D_N track on In2. The 0.18 mm VBAT track at the bottom edge (D13–D12) is removed.
  - To open a corridor for M3_NEG: the I2C1_SCL pull-up branch from R13 was moved to x 97.15 with a via (97.15, 107.25), and the LED_G jump through In2 was replaced by a direct F.Cu track.
- **Other:**
  - LEDs: R IO8, G IO9, B IO7. Series resistors: red 1 kΩ (R8), green/blue 330 Ω (R9/R10, since 2026-11-29)
  - VBAT/2 to IO2
  - USB-C to IO19/IO20 with USBLC6 ESD
  - Buzzer: IO39/IO38
  - UART0
  - 1.27 mm SMD expansion header: I2C1 IO40/41, SPI CS34/MOSI35/CLK36/MISO37, EXT IO1
  - Battery: pigtail solder pads J1 on the bottom side (since 2026-11-28; before: vertical JST PH). Pad 1 VBAT 1.08 × 5.5 mm, pad 2 GND 1.65 × 5.5 mm, both solidly connected to the pours.
  - J1–J5 are excluded from the BOM and the position files, both in the symbols (`in_bom no`) and in the footprints.
  - **FPV camera (J10, 2026-11-29):** power solder pads for an analog 5.8 GHz 25 mW AIO camera, for example the BETAFPV H01 (2.9–5.5 V, 3.6 g) or the Caddx Beetle (2.5–5.5 V). The camera uses no ESP32 GPIO, and its video goes to FPV goggles or a receiver.
    - Location: top side, front-left: footprint `drone:SolderPad_Cam_J10` at (91.55, 87.3). Pad 1 "+" (VBAT) at (92.45, 87.3), joined by a 0.5 mm F.Cu track to the VBAT via (92.45, 88.65). Pad 2 "−" (GND) at (90.65, 87.3), solid to the F.Cu GND pour.
    - Pads are 1.0 × 1.6 mm, not assembled, labelled "CAM" on the silk. The "FRONT ^" text moved slightly to (90.70, 90.15).
    - In `design.py`, new parts are **always added at the end of the list** (now R29 and C18 come after J10), because the UUIDs from `gen_sch.py` are generated in order.
    - The camera mount in the 3D model **is done** (2026-11-29). See TODO 9.
  - **J7 (buzzer), J8 (1x10 expansion) and J9 (UART) are also pads only since 2026-11-29.** None of them is assembled by JLC, and they are excluded the same way: `bom=False` in `design.py`, `in_bom no` in the symbol, and `exclude_from_bom` + `exclude_from_pos_files` in the footprint (`fix_j7j9.py`). The 1.27 mm SMD header footprints stay, so wires or a header can be soldered by hand.
- **Net classes** (patterns in `.kicad_pro` MUST use the `/` prefix, for example `/VBAT`):

  | Class | Nets | Track width |
  |---|---|---|
  | Power | /VBAT, /VBUS | 0.5 mm |
  | Motor | /M*_NEG | 0.5 mm |
  | 3V3 | /+3V3, /VSYS, /BB_L* | 0.3 mm |
  | USB | /USB_D_* | 0.2 mm |
  | Default | everything else | 0.127 mm, clearance 0.127 mm |

## Latest status (DRC, 2026-11-29, after TODO 0–5 and the J1–J5 solder pads)
- 0 errors, **0 unconnected items**, 0 schematic parity issues (`kicad-cli pcb drc --schematic-parity`).
- 5 silkscreen warnings remain, all expected:
  - 4 because the silk lines of J6 (USB-C) and U1 (antenna) cross the board edge, since both parts stick out on purpose.
  - 1 because one silk line of the D5 footprint lies over a pad. That part is clipped by the mask automatically when the Gerbers are made.
- 98 vias (C18's GND via added 2026-11-29).
- Board backups are in `drone_fc-backups/`: `drone_fc.kicad_pcb.sebelum-regout`, `.sebelum-zona`, `.sebelum-bbl1`, `.sebelum-m3`, `.sebelum-padsolder`, `.sebelum-power`, `.sebelum-silk`, `.sebelum-j7j9`, `.sebelum-3dmodel`, `.sebelum-cam`, `.sebelum-vina` and `.sebelum-led` ("sebelum" = before). Also `drone_fc.kicad_sch.sebelum-padsolder`, `.sebelum-j7j9`, `.sebelum-cam`, `.sebelum-vina` and `.sebelum-led`, and `BOM_drone_fc.csv.sebelum-lcsc`, `.sebelum-vina` and `.sebelum-led`.

## TODO before ordering (by priority)
0. ~~Pour zones without a net~~ **Done 2026-11-28.** Cause: `gen_pcb.py` wrote net names without the `/`, so the zone nets were lost after Update PCB from Schematic. The generator is fixed. See also `fix_zones.py`.
1. ~~REGOUT not connected~~ **Done 2026-11-28.** See the U3 notes in Design and `fix_regout.py`.
2. ~~0.1 mm BB_L1 taking a long detour~~ **Done 2026-11-28.** The cause was L1 mounted the wrong way round: the BB_L1 pad was at the bottom while pin 4 is above pin 2. L1 was rotated 180°. See the L1 notes in Design and `fix_bbl1.py`.
3. ~~0.1 mm M3_NEG and 0.18 mm VBAT~~ **Done 2026-11-28.** It turned out J4 (M3) used to get VBAT only through that 0.18 mm track. See the Motor notes in Design and `fix_m3.py`.
4. ~~Narrow VBAT necks~~ **Done 2026-11-29** with a DC analysis of VBAT and GND. See "Power distribution" under Motors. Left over, and not fixable without moving parts:
   - Two 0.5 mm VBAT segments at the top end of J1, (99.0, 106.88) → (101.4, 105.82), about 2.7 A at full load. The gap is only 0.825 mm, squeezed between the GND pad of C1 and the GND pad of J1. Widening them needs C1 moved or rotated.
   - The 0.45/0.2 GND vias at the sources of Q1/Q3/Q4 and at (105.285, 111.618) still carry about 1.5 A each. There is no room for extra vias near Q1, Q2 and U2.
   - The VBAT pour on In2 is still split by the U-shaped USB_D_N track on In2 (x 90–100.8, y 99–110.3).
5. ~~Tidy the silkscreen~~ **Done 2026-11-29** (`fix_silk.py`).
   - All reference texts are hidden from the silkscreen. They remain on the Fab layer, and JLC assembles from the BOM/CPL.
   - The old "FRONT ^" text (below U1) and "ESP32-S3 WHOOP FC" (overlapping J1) are removed.
   - New labels 0.8 mm high with 0.15 mm lines, placed automatically in areas free of pads, vias, holes, part bodies (Fab) and frame posts:
     - Bottom side: M1–M4 at the motor pads, BAT and "−" at J1 (completing the existing "+"), and WHOOP FC.
     - Top side: FRONT ^ and RST (above SW1).
   - **BOOT does not fit.** The lower button (SW2) = BOOT, and this is written in the README.
   - Silk warnings went from 144 to 5.
6. ~~Footprint, frame and LCSC~~ **Done 2026-11-29.**
   - **U1 footprint:** `RF_Module:ESP32-S2-MINI-1` was matched against the ESP32-S3-MINI-1 datasheet v1.7 (pp. 10–12, 42, 45), and it is **the same**.
     - 60 pads of 0.4 × 0.8 mm at a 0.85 pitch, with an 11.9 mm centre span.
     - 4 corner pads of 0.8 × 0.8 mm with 14 mm centre spacing.
     - 9 central 1.2 mm GND pads at a 1.65 pitch (4.5 mm block), the middle row 7.7 mm from the bottom edge of the module.
     - Antenna area 5.05 mm, the same as the footprint's keepout line.
     - Pin numbers 1–65 match the netlist: GND at 1, 2, 42, 43, 46–65; IO0 at pin 4; USB D−/D+ at 23/24; IO34–37 at 29/31/32/33; IO38–41 at 34–37; TXD0/RXD0 at 39/40; EN at 45.
     - The only difference is the footprint's Fab outline, 20.0 mm long while the module is 20.5 mm. The missing 0.5 mm is at the antenna end, so the real front end of the module is at y 80.75, not 81.25.
   - **Frame:** the frame from the 3D session is designed for this board. `check_prop_fc` and `check_frame_fc` were rerun on a copy with the U1 length corrected to 20.5 mm (`pcb_data.scad`, U1 y1 = 19.3), and **both still pass**. Since 2026-11-29 `gen_scad.py` applies the U1 length override (`ANTENNA_EXTEND`), so `pcb_data.scad` has U1 y1 = 19.3. The antenna area in `fc_pcb.scad` is also 5.05 mm per the datasheet (was 5.5).
   - **LCSC:** filled in for all 31 BOM rows (61 assembled parts; J1–J5, J7–J10 are pads). Every number was checked on the lcsc.com product page. The source is the `LCSC` map in `design.py`, and the BOM is made by `generator/gen_bom.py`. Basic/Extended status at JLC is not checked.
     - ESP32-S3-MINI-1-N8 = C2913206 (Extended, MSL3).
     - C13/CPOUT uses C1531, 50 V.
     - C12 0201 uses C76939 (Murata, 25 V).
   - **J7–J9:** the user decided to keep them as pads (not assembled). See the "Other" notes in Design.
7. ~~Export production files~~ **Done 2026-11-29.** All files are in `produksi/`:
   - `gerber/` holds 11 Gerber layers (Protel ext, `--no-x2 --no-netlist --subtract-soldermask`), decimal-mm Excellon drill files with separate PTH/NPTH, an X2 drill map, and the job file.
   - `drone_fc_gerber_jlcpcb.zip`.
   - `BOM_JLCPCB.csv`: 30 rows, 61 parts (since R29/C18 and R9/R10 330 Ω).
   - `CPL_JLCPCB.csv`: 19 top, 42 bottom.

   The full commands are in the README (section "Ordering from JLCPCB"). After the board changes, redo the export and run `generator/gen_jlc.py`.
   - The zone fills were checked up to date before the export.
   - Drill: 73 × 0.2 mm, 25 × 0.3 mm, 4 USB-C slots, and 2 NPTH 0.65 mm. The mounting holes are drawn as Edge.Cuts circles.
   - With parts on both sides, two-sided Standard PCBA is needed.
   - CPL rotations are not checked against the JLC library; check them in the JLC preview.
8. Before ordering, open the board once in the KiCad GUI for a visual and 3D check. Every change so far was made by script. Automatic renders are in `produksi/render/`; the last render showed nothing odd.
9. ~~FPV camera mount in the 3D frame~~ **Done 2026-11-29** (`3d/drone.scad`, section "KAMERA FPV AIO + DUDUKAN"; STL `3d/stl/cam_mount.stl`). Details for the user are in the README, section "FPV camera mount".
   - **Position:** the camera cannot sit in the front prop gap at the motor line. At Y = +23 the gap between prop sweeps is only 14.4 mm and between ducts 9.8 mm, while the camera is 14.8 mm. So the camera sits on top of the ESP32 shield, behind the antenna area.
     - Camera centre at X = +2.5 (centre of U1), bottom edge of the front face at (Y 10.5, Z 12.09), top at Z 23.8, 20° tilt.
     - Camera, wire and mount are neither above the antenna area (measured from the top of the module, starting 1 mm behind Y 14.25) nor in front of the antenna tip. The frontmost lens point is at Y 12.34.
     - The only part beside the antenna is the front-right foot ring: 1.2 mm of plastic on the PCB surface, 0.9 mm beside the module.
   - **Mount (a separate part):** two side walls stand on the PCB left and right of U1 (0.25 mm gap). Above the shield (Z ≥ 6.5) the walls step in 45° to fit the camera.
     - The right wall arches over SW1, SW2 and R6.
     - The front and rear base bars have flat undersides (bridges when printed), plus a rear stop with a cable notch, a front lip, and cable-tie holes in both walls.
     - The feet are rings on the 2 **front** FC holes only, 1.2 mm thick, so the front screws need to be 1.2 mm longer. The left foot link runs behind J10.
     - No feet to the rear holes, because the path is blocked by J7–J9 and the LEDs. In a frontal crash the moment pushes the rear of the walls onto the PCB.
     - Component clearances are cut automatically (`cm_clearance`: bbox of the top-side parts + 0.2 mm, J10 pads + 1.5 mm).
   - **Power wire:** leaves through the rear stop's notch, runs behind the left wall, forward outside the left wall at Z 8.4 (above USB-C and header J7), then down to J10. The wire only touches the FC at the J10 pads (checked with a section).
   - **New checks in `render.ps1`:** `check_prop_camera` (prop × camera, mount, wire, front screws), `check_camera_fc` (camera and mount × FC, frame, USB path), and `check_camera_antenna` (× the space above the antenna area from 1 mm behind it, and the space in front of the antenna tip). All three pass, and so do the four old checks.
   - **`cam_d` = 14 mm is still an estimate.** The BETAFPV listing only gives 47 × 14.8 × 12.5 including the antenna. Measure the camera you buy.
   - The mount weighs 0.87 g (PLA, 702 mm³).
   - `stl/frame.stl` also changed slightly, because the FC cut-out in the frame follows U1, which is now 0.5 mm longer. The frame weight stays 5.7 g.
10. Firmware: ESP-IDF is **not installed** on this PC yet (only git).
11. **Full connection check (2026-11-29): every connection is correct, board not changed.**
   - DRC 0 errors / 0 unconnected / parity 0, ERC 0, zone fills up to date. All 274 pads match `design.py`; the 29 NC pads are intentional.
   - Pinouts checked against the datasheets:
     - TPS63001 (SLVS520C p. 3).
     - MPU-6050 (PS-MPU-6000A rev 3.1 pp. 21–22): CLKIN/FSYNC/AD0 = GND, RESV 19/21 and CLKOUT NC, C12 100 nF, C13 2.2 nF 50 V, C15 10 nF.
     - ESP32-S3-MINI-1 (pins 1–65, strapping IO0/IO3/IO45/IO46 safe, IO35–37 free because the N8 variant has no PSRAM).
     - Discretes: AO3400A, DMG2305UX, B5819W, USBLC6, LEDs, and separate 5.1k USB-C CC resistors.
   - Q5 (ideal diode) and the flyback diode direction are correct too.
   - The MPU-6050 footprint has no EP, per §11.4.2 (the EP must not be soldered). There are no B.Cu tracks or vias in the EP area, and the In1 GND plane covers 100% of it. In2 has a +3V3 track (DC) under the EP; it is not an active signal, so it is accepted.
   - **The VINA RC filter is added** (R29/C18, see the U2 notes in Design).
   - **Open notes (not wrong connections, only departures from recommendations):**
     - Decoupling distances are fairly long:
       - C9/C10 about 16–18 mm from U1's 3V3 pin. This is damped because the module already has 10 µF + 1 µF + 3 × 0.1 µF inside.
       - C15 (VLOGIC) 6.6 mm from U3 pin 8.
       - C4–C7 3.9–6 mm from U2.
       - EN RC (R6/C11) about 15 mm from the EN pin.
     - ~~Green/blue LEDs dim with 1 kΩ (~0.3 mA)~~ **Done 2026-11-29:** R9/R10 changed to 330 Ω (C25104, UNI-ROYAL 0402WGF3300TCE, Basic), about 1–2 mA. Red (R8) stays 1 kΩ. Only the values changed, the layout is the same.

## Lessons / pitfalls
- The origin of a KiCad footprint is not the centre of its body, for example on headers and USB-C. For placement, compute from the courtyard. See `generator/placer.py` and `do_place.py`.
- U1's courtyard is wide because it includes the antenna keepout area.
- Freerouting on this board keeps re-routing without ever reaching 0 connections left. The best result came after In2 was changed to mixed. Stop Freerouting by clicking its canvas, and the result is imported into KiCad automatically.
- Already done: horizontal connectors were replaced by vertical ones, and THT headers by SMD ones, because the THT legs collided with parts on the bottom side.
- The area above pins 7–12 of U3 is very tight. The VBAT pad of D14 (M4 flyback) is 0.625 mm above the pin row, and below it is the IMU keepout. Every pin there can only leave upward. The empty pocket between D14, Q1, C14 and U3 is only 1.75 × 0.98 mm (courtyard), so 0402 does not fit. Going back to 0402 needs D14 moved first, including rerouting VBAT, M4_NEG and several vias.
- USB-C J6 (top side) has NPTH peg holes, one of them at (91.6, 102.89), right next to L1/U2. That hole also blocks tracks on B.Cu (hole clearance 0.2 mm). Its S1 shell pad is THT, so it is on B.Cu too.
- On F.Cu under U1 is the grid of pad 61 (GND) at x 100.25–104.75 and y 91.3–95.8. Signal vias cannot go there.
- When editing through `pcbnew`, collect every track to delete from a single `GetTracks()` first, then call `Remove`. 0201 footprints have paste pads without a number (`""`), so skip them when copying nets.
- To look at tight areas, use `generator/render_layer.py`. It renders one copper layer to PNG with PIL, zone fills included (KiCad's Python has no matplotlib).
- **`viaspot.py` is unreliable (checked 2026-11-29) and has been removed; use `generator/find_vias.py`.** The notes on the cause are still useful:
  - The "same-net zone" column was always empty, even for points in a pour. For example (93.0, 88.6), which is in the In2 VBAT pour.
  - On the latest board it also rejected points that are free, for example (93.2, 88.6).
  - The cause is similar to the SWIG pitfall above: the results of `HitTestFilledArea`/`Collide` change with call order and caches, so small fixes inside one process are not enough.
  - To check one point for certain, test `GetEffectiveShape(L).Collide()` for every item in a clean process, and call `fill.Area()` before `fill.Collide()`.
  - Still check by hand that the pour islands at both ends are the same: KiCad counts a pour as "one polygon" even when the connection takes a long way round.
- **KiCad 9 SWIG:** after the first `fp.Remove(...)`, the container wrappers (`Pads()`, `GraphicalItems()`, `Zones()`) on **every** object turn into a non-iterable `SwigPyObject`. Collect every list first, then do the `Remove`. See `fix_solderpads.py`.
- `pcbnew.FootprintSave()` fails when the `.pretty` folder is still empty, because the plugin type is not detected. Use `pcbnew.PCB_IO_KICAD_SEXPR().FootprintSave(lib, fp)`. Footprints from the bottom side are normalised to the front side automatically.
- Mounting holes need a **mechanical** keepout on the bottom side, not only electrical clearance. Frame posts are 3.2 mm in diameter. The 3D collision check (`3d/render.ps1`, `check_frame_fc`) caught this on J3.
- Courtyards of footprints with several pads are better made per pad. A bounding box can hit a neighbour's courtyard even when the pads do not (happened on J3/D12 and J4/D13).
- For power distribution analysis, use `generator/power_solve.py <pcb> <prefix> --quick [--net=GND]`. It computes voltage drop, current per via, and an A/mm map. Its grid is 0.05 mm with numpy CG; it takes about 1.5 minutes for VBAT and about 6 minutes for GND. Write `--net=GND` without the `/`, because Git Bash turns `/GND` into a path. To find room for vias, use `generator/find_vias.py`; it avoids every SMD pad, including U1's pad 61.
- Other Claude sessions also change the board (for example "Desain 3D drone OpenSCAD" for the solder pads). **Before overwriting `drone_fc.kicad_pcb`, compare it with the working copy (`cmp`).** If they differ, reapply the changes as an explicit list, as in `fix_power.py`.
- Silkscreen: `PCB_TEXT.GetBoundingBox()` is much looser than the glyphs (0.8 mm text measured about 1.46 mm tall). For collision checks use `TransformTextToPolySet(...).BBox()`. Text on B.Silkscreen must be `SetMirrored(True)`. Use `generator/render_silk.py` to see the result; side B is rendered as seen from below.
- Do not name temporary scripts after standard Python modules, for example `inspect.py`, because they shadow the real module (`pprint` → `dataclasses` → `inspect`).
- **`pcbnew.LoadBoard` reads the netclass rules from the `.kicad_pro` with the same name as the board.** When testing a copy of the board, copy its `.kicad_pro` too. Without it the default rules are used (clearance 0.2), the zone fills come out wrong, and `SaveBoard` writes a default `.kicad_pro` next to it.
- **Prop clearance in the 3D model.** The prop sweep is a cylinder of r = 15.8 mm (prop 15.5 + 0.3) at Z 6.7–10.28, centred on the motors (±22.98, ±22.98). The free front limit for a point at |X| = x is `22.98 − sqrt(R² − (22.98 − x)²)` (function `prop_free_y` in `drone.scad`). In the band |Y| < 7 the whole width is free, and the FC holes (±12.75) are under the prop disc, so anything above those holes must stay below Z ≈ 6.2.
- OpenSCAD 2021 exits with code 1 when the exported object is empty. For a collision check that means **OK**; `render.ps1` reads the text "top level object is empty" in the log, not the exit code.
- For ad-hoc checks on the 3D model, copy `drone.scad`, `fc_pcb.scad` and `pcb_data.scad` to the scratchpad, and add a new `part` branch in the copy. Remember: `use <fc_pcb.scad>` only brings modules and functions, not variables.
- The `if (part == ...)` chain in `drone.scad` ends with an `assert` for unknown parts. If you need to `echo` variables from a copy, put it at the **start** of the file, because lines at the end are never run. `tray.stl` (mirrored in z) and `cam_mount.stl` (lowered by `fc_top`) are exported in print position, not assembly position.
- In the simulator, `np.cross` on 3-element vectors is very slow (about 60% of the simulation time). Use `physics.cross3`.
- **Tornado's `StaticFileHandler` caches ETag hashes for the life of the process** (`static_hash_cache`), and the browser also caches JS without revalidation. So edited JS/CSS is not picked up even after a reload. `live/server.py` already uses `static_hash_cache=False` and `Cache-Control: no-cache`. If the browser still holds an old copy, call `fetch(url, {cache: "reload"})` for each file and reload.
- 3D viewer: the MATLAB `view(3)` camera is in the (−x, −y) quadrant, so the grid is drawn on the floor and on the walls x = +L/2 and y = +W/2. The view(3)/orbit projection is orthographic, while the "follow drone" mode is perspective.
- Do not write Python code containing Windows paths (`D:\KiCad\bin`) through a bash heredoc into a plain Python string. `\b` becomes a backspace and `\n` a newline. Use the Edit/Write tools.

## Generator (`generator/`)
- `design.py`: list of parts and the netlist. This is the design's source of truth.
- `gen_sch.py`: makes the `.kicad_sch` with deterministic UUIDs.
- `gen_pcb.py`: the empty board (outline, stackup, zones) and the `.kicad_pro`. Net names, zone nets and netclass patterns use the `/` prefix. Its netclass values match the current `.kicad_pro` (2026-11-28).
- `verify.py`: checks schematic connectivity from the file. Use: `python verify.py [path .kicad_sch]` (default `../drone_fc.kicad_sch`).
- `gen_jlc.py`: makes `produksi/CPL_JLCPCB.csv` (through `kicad-cli pcb export pos`), `produksi/BOM_JLCPCB.csv` (from `design.py`), and the Gerber zip. It also checks that the designators in the CPL and the BOM are the same.
- `gen_bom.py`: writes `BOM_drone_fc.csv` from `design.py`, including the LCSC column from the `LCSC` map, and skips parts with `bom=False`. (The old `mk_extra.py` was removed on 2026-11-29: its paths were stale and it rewrote the symbol library.)
- `do_place.py`, `placer.py`, `pcbparse.py`: placement from the real geometry.
- `route1.py`: A* router for one net.

If the schematic is regenerated, open the PCB and run Update PCB from Schematic (F8) with the re-link by reference option.

## Simulation (`sim/`, 2026-11-29)
- **Frames:** 3D model X right/Y front/Z up; body (firmware) x front/y left/z up = (Y, −X, Z) of the model; KiCad → model = (x−100, 100−y). Everything goes through `sim/geom_frames.py`.
- **IMU remap (`AxisRemap`)** is defined against the chip REGISTERS. Step 2.1 in the C code already swaps x↔y (accelRaw.y = reg X), so the firmware default = `AxisRemap((1,0,2),(-1,1,1))`. U3 on the bottom side needs `((1,0,2),(-1,-1,-1))`, meaning only the signs of Y and Z in step 2.4 are flipped (full lines in the README, section Firmware). `check_imu_orientasi`: the default remap diverges, the analytic remap is stable.
  - **Assumption:** the MPU-6050 datasheet axis convention (pin 1 top-left, +X right, +Y up) is used the same way by the sensor model and the analytic remap, so the simulation cannot test it. The datasheet PDF could not be opened (the TDK URL only returns an HTML page). A bench test is required (README).
- **Results (placeholder):**
  - Motor 0716 + 31 mm prop → 11.3 g/motor at 3.7 V, T/W ~1.07 with sag; the 31.9 g drone cannot hover (duty 0.97 > MAX_THRUST 0.916).
  - Dynamic checks use `Ctx.dyn_cfg` (thrust ×1.87 → T/W 2.0, exact because thrust ∝ kt).
  - Roll/pitch PM ~15°, GM ~8.3 dB at 8.4 Hz (placeholder motor time constant ~66 ms dominates). A 20° step overshoots 4% but settles in 0.73 s. Recovery from a knock in 0.86 s. Gust and weak motor OK.
  - Battery compensation (`ENABLE_THRUST_BAT_COMPENSATED`): PM about 17° (off: 14–15°), so it does no harm.
    - The firmware reads VBAT every 100 ms and holds it (`pm_esplane.c pmTask`, `sim/firmware/pm.py`).
    - The first version of the simulation fed the instantaneous voltage and gave PM 5°. That was an artefact and is fixed.
  - Battery current = Σ duty·i_motor (low-side switch + flyback diode). Hover current 2.27 A, about 6.3 minutes.
  - `sisa_kendali` (control margin) is computed against the firmware's maximum duty 234/256 (MAX_THRUST 60000), not 100%.
- **Estimator drift:** when held tilted, Mahony drags the estimate (the accelerometer only sees thrust), so the true angle is 26° while the estimate is 20° after 2 s. This is real behaviour, not a bug.
- **When the PCB/3D changes:** `data/geom.json` and `data/pcb_imu.json` store the hash of their sources and are rebuilt automatically when stale, through OpenSCAD and KiCad's Python.
- **Measured motor data:** `sim/data/ukur_motor.csv` → `fit_motor.py` → `data/motor_fit.json` (used automatically, status "ukur" = measured).

## Firmware (not started)
1. `idf.py set-target esp32s3`, then `menuconfig`: use the same pin map as S2-Drone V1.2, and choose the brushed motor type.
2. Flip the IMU axis signs because U3 is on the bottom side: **the signs of Y and Z of the gyro + accelerometer in step 2.4** of `sensors_mpu6050_hm5883L_ms5611.c` (simulation result, see the README).
3. Flash over USB-C: hold BOOT, press RESET.
