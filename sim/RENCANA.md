# Flight Stability Simulation: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Create a `sim/` folder with a Python simulator for this 65 mm whoop. One command
runs all stability checks with the real ESP-Drone logic, then writes an OK/FAIL report.

**Architecture:**
- A 6-degree-of-freedom physics plant: voltage-driven brushed motors and a 1S battery. Mass and
  geometry come from OpenSCAD and the PCB.
- An MPU-6050 model that gives raw readings in the frame of chip U3.
- A Python translation of the ESP-Drone modules, with gains read from the original headers, running
  per 1 kHz tick like `stabilizer.c`.
- Time-domain checks and frequency checks (multisine injection at the mixer input) built on top of
  that closed loop.

**Tech Stack:** Anaconda Python 3.11 (`D:\Anaconda\python.exe`) with numpy, scipy, matplotlib,
pytest, and python-control. KiCad Python only for `export_pcb.py`. OpenSCAD 2021.01 for
`export_geom.py`.

**Spec:** `sim/DESAIN.md` (approved 2026-11-29). Read it together with this plan.

## Global Constraints

- **Interpreter:**
  - All code and tests use `D:\Anaconda\python.exe`.
  - Tests are run from `D:\drone\sim` with `D:\Anaconda\python.exe -m pytest tests -q`.
  - Only `sim/export_pcb.py` uses `D:\KiCad\bin\python.exe`.
- **The only extra package is `control`** (python-control), installed with pip into Anaconda. Its
  version is recorded in `sim/ref/esp-drone/SUMBER.md` (sources).
- **Files outside `sim/` are not changed**, except README.md and CLAUDE.md in Task 17. The board,
  `3d/`, and the STLs are read only.
- **Firmware reference:** ESP-Drone commit `9d5a4f85199ea056f40472b2248e10dcb6988b5c`, target
  `CONFIG_TARGET_ESP32_S2_DRONE_V1_2`, with `CONFIG_IDF_TARGET_ESP32S3` also defined.
- **Units:**
  - The plant uses SI internally: m, kg, s, rad, N.
  - Firmware boundaries use firmware units: degrees, °/s, g, uint16 commands 0–65535, and
    int16 control.
- **Reference frames** (always through the functions in `geom_frames.py`, never convert inline):
  - KiCad: x right, y down the drawing (= rear of the drone), centre (100, 100) mm.
  - 3D model: X right, Y front, Z up, mm, board centre (0, 0).
  - Body (firmware/Crazyflie): x front, y left, z up.
  - World: z up.
- **Motor order:**
  - M1 front-right (J2), M2 rear-right (J3), M3 rear-left (J4), M4 front-left (J5).
  - README spin direction: `spin = (+1, -1, +1, -1)`, with +1 = CCW seen from above.
- **Language:** comments, messages, and reports in Indonesian (at the time; the repository's
  documents are now in English).
- **Module names must not clash with Python standard modules** (for example `types`, `platform`,
  `inspect`, `signal`). That is why `fw_types.py` and `filter_lpf2p.py` are used.
- **Performance:** the whole `run_checks.py` < 5 minutes on this PC.
- **D:\drone is not a git repo**, so there are no commit steps. Every task ends by running the
  whole test suite.
- **OpenSCAD:** use `D:\OpenSCAD\openscad.com`. Exit code 1 can mean an empty object, so always
  check the contents of the output file, not the exit code.
- **KiCad:** `pcbnew.LoadBoard` may point straight at `D:\drone\drone_fc.kicad_pcb` because the
  board is only read. Never call `SaveBoard`.

## Review Focus

1. **Swapped signs or frames** between KiCad, the model, and the body. This can make the IMU
   orientation conclusion wrong even when every unit test is green. Covered by `test_real_board_u3_axes`
   (Task 2) and `test_sign_conventions` (Task 5).
2. **A diverging simulation must end as FAIL in the report**, not as a NaN or an exception that
   stops the whole run. Covered by `test_wrong_gain_diverges_cleanly` (Task 11) and
   `test_check_exception_becomes_gagal` (Task 12).
3. **Placeholder numbers must not be hidden.** The report always contains the "Parameter belum
   pasti" (uncertain parameters) table. Covered by `test_report_lists_placeholders` (Task 12).
4. **A missing data file or an OpenSCAD failure** must give a message that names the command that
   fixes it. Covered by `test_missing_pcb_json_message` (Task 12) and `test_parse_echo_missing`
   (Task 2).
5. **The `#define` parser silently picks the wrong `#ifdef` branch.** The report prints the target
   and the gains in use. Covered by `test_defines_target_branch` (Task 1) and
   `test_report_prints_gains` (Task 12).

---

### Task 1: Project skeleton, firmware reference, `#define` parser

**Files:**
- Create: `sim/ref/esp-drone/` (23 files from the scratchpad `espdrone_ref/`) + `sim/ref/esp-drone/SUMBER.md`
- Create: `sim/firmware/__init__.py`, `sim/firmware/defines.py`
- Create: `sim/tests/conftest.py`, `sim/tests/test_defines.py`

**Interfaces:**
- Produces:
  - `REF_DIR: Path` (= `sim/ref/esp-drone`).
  - `read_defines(paths: list[Path], predefined: set[str]) -> dict[str, float | str]`.
  - `load_espdrone_defines(target: str | None = "CONFIG_TARGET_ESP32_S2_DRONE_V1_2") -> dict`.
  - `require(defs: dict, names: list[str]) -> dict[str, float]`: raises a `KeyError` that names
    **all** missing names.

- [ ] **Step 1: Set up the folder and the package.**
  - Copy the 23 files from
    `<scratchpad>\espdrone_ref\`
    to `sim/ref/esp-drone/`.
  - If the scratchpad has been cleared, download them again from
    `https://raw.githubusercontent.com/espressif/esp-drone/<SHA>/<path>`. The path of each file is in
    `tree.json` / `extra.txt`. The same repo paths are recorded in `SUMBER.md`.
  - Contents of `SUMBER.md`: the SHA, the repo path of each file, the download date, and a note that
    `position_controller_pid.c` is **not** translated (x/y/z modes disabled).
  - Run `D:\Anaconda\python.exe -m pip install control`, then record its version in `SUMBER.md`.
  - `conftest.py` adds `sim/` to `sys.path` and registers the `slow` marker.

- [ ] **Step 2: Write the failing tests (`test_defines.py`).**

```python
def test_defines_target_branch():
    d = load_espdrone_defines()
    assert d["PID_ROLL_RATE_KP"] == 190.0 and d["PID_ROLL_RATE_KI"] == 440.0 and d["PID_ROLL_RATE_KD"] == 2.6
    assert d["PID_ROLL_KP"] == 5.3 and d["PID_YAW_RATE_KP"] == 120.0 and d["PID_YAW_KD"] == 0.35
    assert load_espdrone_defines(target=None)["PID_ROLL_RATE_KP"] == 250.0

def test_defines_rates_and_filters():
    d = load_espdrone_defines()
    assert (d["RATE_MAIN_LOOP"], d["ATTITUDE_RATE"], d["POSITION_RATE"]) == (1000, 500, 100)
    assert d["GYRO_LPF_CUTOFF_FREQ"] == 80 and d["ACCEL_LPF_CUTOFF_FREQ"] == 30
    assert abs(d["TWO_KP_DEF"] - 0.8) < 1e-9 and abs(d["TWO_KI_DEF"] - 0.002) < 1e-9
    assert d["MIN_THRUST"] == 1000 and d["MAX_THRUST"] == 60000
    assert d["ATTITUDE_RATE_LPF_ENABLE"] == 0.0

def test_defines_commented_out_not_defined():
    d = load_espdrone_defines()
    assert "ENABLE_THRUST_BAT_COMPENSATED" not in d and "QUAD_FORMATION_X" in d

def test_require_reports_all_missing():
    with pytest.raises(KeyError, match="TIDAK_ADA_1.*TIDAK_ADA_2"):
        require(load_espdrone_defines(), ["PID_ROLL_RATE_KP", "TIDAK_ADA_1", "TIDAK_ADA_2"])
```

- [ ] **Step 3: Run.** `D:\Anaconda\python.exe -m pytest tests/test_defines.py -q` → FAIL
  (the module does not exist yet).

- [ ] **Step 4: Implement `defines.py`.**
  - A small preprocessor that reads the files in order and supports:
    - `#define NAME [value]` (no value → `""`)
    - `#ifdef`, `#ifndef`, `#if`/`#elif` with `defined(X)`, `!`, `&&`, `||`
    - `#else`, `#endif` (may be nested)
    - `//` and `/* */` comments
  - `#error` and `#include` are ignored.
  - Values are evaluated safely (only numbers, `+ - * / ( )`, and references to other macros). The
    `f` suffix is dropped. `true`/`false` → 1.0/0.0. Anything that cannot be evaluated stays a string.
  - File order in `load_espdrone_defines`: `config.h`, `stabilizer_types.h`, `pid.h`,
    `motors.h`, `attitude_pid_controller.c`, `sensors_mpu6050_hm5883L_ms5611.c`, `sensfusion6.c`,
    `estimator_complementary.c`, `power_distribution_stock.c`, `crtp_commander_rpyt.c`,
    `mpu6050.h`.
  - Set `predefined` = `{target, "CONFIG_IDF_TARGET_ESP32S3"}`, or `{"CONFIG_IDF_TARGET_ESP32S3"}`
    if the target is `None`.

- [ ] **Step 5: Run.** Same command → PASS.

---

### Task 2: Geometry export (reference frames, PCB, OpenSCAD)

**Files:**
- Create: `sim/geom_frames.py`, `sim/export_pcb.py` (KiCad Python), `sim/export_geom.py`
- Create: `sim/firmware/fw_types.py` (only `AxisRemap` in this task)
- Create: `sim/data/pcb_imu.json`, `sim/data/geom.json` (generated)
- Test: `sim/tests/test_geom.py`

**Interfaces:**
- Produces (`geom_frames.py`):
  - `kicad_to_model(x_mm, y_mm) -> tuple[float, float]` = `(x-100, 100-y)`.
  - `model_to_body(v) -> np.ndarray` = `(Y, -X, Z)`, valid for both points and vectors.
  - `chip_axes_model(pads: dict[str, tuple[float, float]]) -> np.ndarray` (3×3, columns = the chip's
    X/Y/Z axes in the model frame).
  - `chip_axes_body(axes_model) -> np.ndarray`.
  - `remap_from_axes(axes_body: np.ndarray) -> AxisRemap`.
- Produces (`fw_types.py`):
  - `@dataclass(frozen=True) class AxisRemap(perm: tuple[int,int,int], sign: tuple[int,int,int])`
    with `.apply(v) -> tuple` (`out[i] = sign[i] * v[perm[i]]`).
  - `AxisRemap.FIRMWARE_DEFAULT = AxisRemap((0,1,2), (-1,1,1))`.
  - `all_remaps() -> list[AxisRemap]` (48 of them).
- Produces (`export_geom.py`):
  - `GEOM_KEYS: list[str]` = `["fc_z","fc_top","plate_t","prop_z","prop_d","duct_h","motor_top","motor_len","motor_d","mo","batt","batt_top","batt_bot","batt_y","tray_t","cam_x","cam_y","cam_z","cam_tilt","cam_w","cam_h","cam_d","cam_lens_d","cam_lens_l"]`.
  - `parse_echo(text: str) -> dict`.
  - `export_geom(out=DATA/"geom.json") -> dict`.
  - `load_geom() -> dict`: regenerates `geom.json` if that file does not exist yet.
- Produces (`export_pcb.py`):
  - `sim/data/pcb_imu.json` with the contents
    `{"U3": {"pos_model_mm": [X, Y], "side": "B"|"F", "pads_model": {"1": [X, Y], ...}}, "U1": {...}, "J1".."J5": {"pad1": [X, Y], "pad2": [X, Y]}}`.
  - `load_pcb()` in `geom_frames.py` reads that file. If the file is missing, `SystemExit` with a
    message that contains `D:\KiCad\bin\python.exe sim\export_pcb.py`.
  - `load_pcb()` reads the path from the module variable `DATA = Path(__file__).parent / "data"`
    **at call time**, so tests can replace `DATA`.

- [ ] **Step 1: Write the failing tests.** The helper function in the test file
  `qfn24_pads(rot_deg=0, mirror_y=False)` builds the pads of a standard 4×4 QFN-24 with 0.5 pitch
  seen from above: pins 1–6 on the left side from top to bottom, 7–12 on the bottom from left to
  right, 13–18 on the right from bottom to top, 19–24 on the top from right to left.

```python
def test_kicad_to_model():
    assert kicad_to_model(100, 98.5) == (0.0, 1.5) and kicad_to_model(102.5, 91.0) == (2.5, 9.0)

def test_model_to_body():
    assert np.allclose(model_to_body([1, 0, 0]), [0, -1, 0]) and np.allclose(model_to_body([0, 1, 0]), [1, 0, 0])

def test_chip_axes_top_bottom_rotated():
    assert np.allclose(chip_axes_model(qfn24_pads()), np.eye(3))
    assert np.allclose(chip_axes_model(qfn24_pads(mirror_y=True)), np.diag([1, -1, -1]))
    assert np.allclose(chip_axes_model(qfn24_pads(rot_deg=90)), [[0, -1, 0], [1, 0, 0], [0, 0, 1]])

def test_remap_from_axes_bottom_side():
    axes = chip_axes_body(np.diag([1, -1, -1]))
    assert remap_from_axes(axes) == AxisRemap((1, 0, 2), (-1, -1, -1))

def test_all_remaps_count():
    assert len(set(all_remaps())) == 48 and AxisRemap.FIRMWARE_DEFAULT in all_remaps()

def test_parse_echo_missing():
    with pytest.raises(ValueError, match="SIMGEOM"):
        parse_echo("ECHO: \"prop_z=7\"")

def test_real_board_u3_axes():            # uses data/pcb_imu.json from Step 4
    pcb = load_pcb()
    assert np.allclose(pcb["U3"]["pos_model_mm"], [0.0, 1.5], atol=1e-3) and pcb["U3"]["side"] == "B"
    assert np.allclose(chip_axes_model(pcb["U3"]["pads_model"]), np.diag([1, -1, -1]), atol=1e-6)

@pytest.mark.slow
def test_export_geom_values():
    g = export_geom()
    assert abs(g["mo"] - 22.981) < 1e-3 and g["prop_d"] == 31 and abs(g["fc_top"] - 3.8) < 1e-9
    assert g["batt"] == [12, 45, 7] and abs(g["batt_top"] + 1.4) < 1e-9 and abs(g["batt_bot"] + 8.4) < 1e-9
    assert g["cam_tilt"] == 20
```

- [ ] **Step 2: Run.** `D:\Anaconda\python.exe -m pytest tests/test_geom.py -q` → FAIL.

- [ ] **Step 3: Implement `geom_frames.py` and `fw_types.AxisRemap`.**
  - `chip_axes_model`:
    - Xc = unit(mean of pads 13–18 − mean of pads 1–6).
    - Yc = unit(mean of pads 19–24 − mean of pads 7–12).
    - Zc = Xc × Yc (3D).
  - **Confirm the axis directions from the MPU-6050 datasheet** (PS-MPU-6000A, figure "Orientation
    of Axes of Sensitivity"): pin 1 dot at top left, +X to the right, +Y up. Write the page number in
    the docstring. If the figure differs, change the Xc/Yc definitions **and** the test expectations,
    then report it.

- [ ] **Step 4: Implement `export_pcb.py`, then run it.**
  - Run it from `D:\drone\sim` with `D:\KiCad\bin\python.exe export_pcb.py`.
  - The positions of all 24 U3 pads are taken with `pad.GetPosition()` and converted with the
    `kicad_to_model` formula. The formula is copied, because KiCad Python does not import numpy from Anaconda.
  - Skip pads with an empty number (`""`, paste pads).

- [ ] **Step 5: Implement `export_geom.py`.**
  - Copy `drone.scad`, `fc_pcb.scad`, and `pcb_data.scad` to a temporary folder.
  - Add one line at the end of the copy: `echo(SIMGEOM=[<GEOM_KEYS in order>]);`.
  - Run `openscad.com -o out.echo -D part="none" drone.scad` through `subprocess` (arguments
    as a list).
  - Parse the line `ECHO: SIMGEOM = [...]`.

- [ ] **Step 6: Run all tests, including the slow ones.**
  `D:\Anaconda\python.exe -m pytest tests -q -m "slow or not slow"` → PASS.

---

### Task 3: Parameters and mass properties

**Files:**
- Create: `sim/params.py`, `sim/mass_props.py`
- Test: `sim/tests/test_mass.py`

**Interfaces:**
- Consumes: `load_geom()`, `load_pcb()`, `model_to_body()` (Task 2).
- Produces (`params.py`):
  - `@dataclass(frozen=True) class Param(value, lo, hi, satuan, sumber, status)` (`satuan` = unit,
    `sumber` = source), with `status ∈ {"ukur","datasheet","model","placeholder"}` (`"ukur"` = measured).
  - `PARAMS: dict[str, Param]`.
  - `get(name, overrides: dict | None = None) -> float`.
  - `placeholders() -> list[tuple[str, Param]]`.
- Produces (`mass_props.py`):
  - `@dataclass class MassProps(mass_kg: float, com_m: np.ndarray, inertia_kgm2: np.ndarray)`,
    in the body frame, with the model's board centre (0, 0, 0) as the reference point.
  - `load_stl(path) -> np.ndarray` (n, 3, 3) mm, ASCII or binary.
  - `mesh_props(tris, mass_g) -> (com_mm, I_gmm2)`.
  - `box_props(size, center, mass_g, rot=None)`.
  - `cylinder_props(d, h, center, mass_g)`.
  - `point_props(center, mass_g)`.
  - `combine(parts) -> (mass_g, com_mm, I_gmm2)`.
  - `assembled_meshes(geom) -> dict[str, np.ndarray]`: keys `"frame"`, `"tray"`, and
    `"cam_mount"`, already in the assembled position, in model mm.
  - `drone_mass_props(geom, pcb, prm=params.get, with_camera=True) -> MassProps`.
  - `Z_MIN_MODEL_MM = -9.2` (bottom of the tray).
  - `m_screws` is a total; it is split evenly over the 4 holes.

Initial `PARAMS` values, in the format name: value (lo–hi) unit, status, source:

| Name | Value (lo–hi) | Unit | Status | Source |
|---|---|---|---|---|
| `m_frame` | 5.7 (5.5–5.9) | g | model | CLAUDE.md |
| `m_tray` | 1.2 (1.1–1.3) | g | model | |
| `m_cam_mount` | 0.87 (0.8–0.95) | g | model | |
| `m_camera` | 3.6 (3.3–4.0) | g | datasheet | BETAFPV H01 listing |
| `m_battery` | 7.5 (6.5–8.5) | g | placeholder | |
| `m_motor` | 2.1 (1.8–2.8) | g | placeholder | typical 0716; 0720 ≈ 2.6 |
| `m_prop` | 0.25 (0.2–0.35) | g | placeholder | |
| `m_fc` | 2.6 (2.0–3.5) | g | placeholder | |
| `m_wires` | 0.6 (0.3–1.0) | g | placeholder | |
| `m_screws` | 0.4 (0.2–0.6) | g | placeholder | |
| `kv` | 19000 (15000–23000) | rpm/V | placeholder | coreless 0716 listing |
| `r_motor` | 1.0 (0.6–1.6) | Ω | placeholder | |
| `i0` | 0.08 (0.04–0.15) | A | placeholder | |
| `j_rotor` | 2.2e-8 (1.1e-8–4.4e-8) | kg·m² | placeholder | |
| `r_fet` | 0.04 (0.03–0.06) | Ω | datasheet | AO3400A |
| `r_wire_motor` | 0.03 (0.02–0.06) | Ω | placeholder | |
| `ct` | 0.12 (0.084–0.156) | – | placeholder | |
| `cq` | 0.012 (0.008–0.016) | – | placeholder | |
| `duct_factor` | 1.0 (0.9–1.2) | – | placeholder | |
| `capacity_mah` | 300 (300–300) | mAh | model | README |
| `r_int` | 0.15 (0.08–0.30) | Ω | placeholder | |
| `r_path` | 0.07 (0.05–0.10) | Ω | placeholder | Q5 + J1 wire |
| `i_elec` | 0.15 (0.10–0.25) | A | placeholder | |
| `usable_fraction` | 0.8 (0.7–0.9) | – | model | |
| `k_rotor_drag` | 0.1 (0.05–0.2) | s/m | placeholder | |
| `cda_xy` | 1.5e-3 (1e-3–3e-3) | m² | placeholder | |
| `cda_z` | 5e-3 (3e-3–8e-3) | m² | placeholder | |
| `rho` | 1.2 (1.15–1.225) | kg/m³ | model | |
| `gyro_noise` | 0.005 | °/s/√Hz | datasheet | |
| `acc_noise` | 400e-6 | g/√Hz | datasheet | |
| `gyro_bias` | 3.0 (0–20) | °/s | placeholder | |
| `mpu_thick_mm` | 0.9 | mm | datasheet | |

Placement of the parts in the model frame:

| Part | Placement |
|---|---|
| Frame | `frame.stl` as is |
| Tray | `tray.stl` mirrored in z (the STL is in print position) |
| Camera mount | `cam_mount.stl` + (0, 0, `fc_top`) (the STL is exported with `translate([0,0,-fc_top])`) |
| Camera | Box `cam_w × cam_d × cam_h` in the local frame `cam_frame()` (translate `[cam_x, cam_y, cam_z]`, rotate `[cam_tilt,0,0]`). Local dimensions follow the `fpv_camera()` module in `drone.scad`; read that module |
| Battery | Box `batt` at (0, `batt_y`, (`batt_top`+`batt_bot`)/2) |
| Motor | Cylinder `motor_d × motor_len` at (±`mo`, ±`mo`, `motor_top` − `motor_len`/2) |
| Prop | Flat cylinder d `prop_d`, h 1, at `prop_z` |
| FC | 29×29×1 plate at z = `fc_z` + 0.5 |
| Screws | Point mass at the 4 holes (±12.75, ±12.75), z = `fc_top` |
| Wires | Point mass at (0, 0, `fc_z`) |

- [ ] **Step 1: Write the failing tests.** The helper function `cube_tris(a)` (12 triangles of the
  cube 0..a) and the constant `STL = Path("../3d/stl")` are defined in the test file.

```python
def test_assembled_stl_positions():
    m = assembled_meshes(load_geom())
    assert np.allclose([m["tray"][..., 2].min(), m["tray"][..., 2].max()], [-9.2, 0.0], atol=0.01)
    assert abs(m["cam_mount"][..., 2].min() - 3.8) < 0.01 and abs(m["frame"][..., 2].min()) < 0.01

def test_mesh_props_unit_cube():           # cube 0..10 mm, 2 g
    com, I = mesh_props(cube_tris(10), 2.0)
    assert np.allclose(com, [5, 5, 5]) and np.allclose(I, np.eye(3) * 2 * 200 / 12)

def test_mesh_props_winding_independent():
    t = cube_tris(10); assert np.allclose(mesh_props(t[:, ::-1], 1.0)[1], mesh_props(t, 1.0)[1])

def test_combine_parallel_axis():
    m, com, I = combine([point_props([10, 0, 0], 1.0), point_props([-10, 0, 0], 1.0)])
    assert m == 2.0 and np.allclose(com, 0) and np.allclose(np.diag(I), [0, 200, 200])

def test_frame_stl_bbox():
    v = load_stl(STL / "frame.stl").reshape(-1, 3)
    assert np.allclose(v.min(0), [-41.08, -41.08, 0], atol=0.01) and np.allclose(v.max(0), [41.08, 41.08, 11.09], atol=0.01)

def test_drone_total_mass():
    names = ["m_frame","m_tray","m_fc","m_battery","m_wires","m_screws"]
    expect = sum(get(n) for n in names) + 4 * (get("m_motor") + get("m_prop"))
    mp0 = drone_mass_props(load_geom(), load_pcb(), with_camera=False)
    mp1 = drone_mass_props(load_geom(), load_pcb(), with_camera=True)
    assert abs(mp0.mass_kg * 1000 - expect) < 1e-6
    assert abs(mp1.mass_kg * 1000 - expect - get("m_camera") - get("m_cam_mount")) < 1e-6

def test_camera_moves_com_forward_and_up():
    g, p = load_geom(), load_pcb()
    a, b = drone_mass_props(g, p, with_camera=False), drone_mass_props(g, p, with_camera=True)
    assert b.com_m[0] > a.com_m[0] and b.com_m[2] > a.com_m[2]

def test_inertia_physical():
    J = drone_mass_props(load_geom(), load_pcb()).inertia_kgm2
    assert np.allclose(J, J.T) and np.all(np.linalg.eigvalsh(J) > 0) and J[2, 2] > max(J[0, 0], J[1, 1])
```

- [ ] **Step 2: Run.** `-m pytest tests/test_mass.py -q` → FAIL.
- [ ] **Step 3: Implement `params.py` and `mass_props.py`.**
  - `mesh_props` uses signed tetrahedron integrals relative to the origin, then takes the absolute
    value of the volume and moments (if the volume is negative, multiply everything by −1), and scales to `mass_g`.
  - Conversion to `MassProps`: positions go through `model_to_body` and into metres. The inertia is
    rotated with the same matrix (R·I·Rᵀ) and converted from g·mm² to kg·m² (factor 1e-9).
- [ ] **Step 4: Run.** All tests → PASS.

---

### Task 4: Motor, battery, aerodynamics, wind

**Files:**
- Create: `sim/motor.py`, `sim/battery.py`, `sim/aero.py`
- Test: `sim/tests/test_components.py`

**Interfaces:**
- Consumes: `params.get`.
- Produces (`motor.py`):
  - `@dataclass(frozen=True) class MotorParams(ke, r_total, i0, j, kt, kq)` (SI).
  - `motor_params_from(prm=params.get, prop_d_m=0.031, thrust_scale=1.0, j_scale=1.0) -> MotorParams`:
    - `ke = 60/(2π·kv)`
    - `r_total = r_motor + r_fet + r_wire_motor`
    - `kt = ct·rho·D⁴/(4π²)·duct_factor·thrust_scale`
    - `kq = cq·rho·D⁵/(4π²)`
    - `j = j_rotor·j_scale`
  - `current(omega, v, p) -> float`: `max(0, (v − ke·ω)/r_total)`. No regeneration, because there is
    a flyback diode.
  - `domega_dt(omega, v, p) -> float`: `(ke·i − kq·ω² − ke·i0·[ω>0]) / j`, with ω ≥ 0.
  - `thrust(omega, p) -> float`.
  - `steady_state(v, p) -> (omega, thrust_N, current_A)`.
  - `voltage_for_omega(omega, p) -> float`.
- Produces (`battery.py`):
  - `OCV_TABLE` (SoC, V) = `[(0,3.00),(0.05,3.45),(0.1,3.68),(0.2,3.74),(0.3,3.77),(0.4,3.79),(0.5,3.82),(0.6,3.87),(0.7,3.92),(0.8,3.98),(0.9,4.06),(1.0,4.20)]`.
  - `@dataclass class Battery(capacity_mah, r_int, r_path, fixed_ocv: float | None = None)` with
    the methods `.ocv(soc)`, `.terminal_voltage(soc, i_total)` (≥ 0), and `.dsoc_dt(i_total)` (0 when
    `fixed_ocv` is set).
  - `battery_from(prm=params.get, fixed_ocv=None) -> Battery`.
  - `soc_for_ocv(v) -> float`.
- Produces (`aero.py`):
  - `ground_effect_factor(h_m, r_m) -> float`: `1/(1 − (r/(4h))²)`, with h limited to ≥ r/2.
  - `rotor_drag(v_air_body, thrust_total, k) -> np.ndarray`.
  - `body_drag(v_air_body, rho, cda_xy, cda_z) -> np.ndarray`.
  - `@dataclass class Gust(t0, duration, amplitude: tuple)`.
  - `@dataclass class Wind(constant=(0,0,0), gusts=(), turb_sigma=0.0, turb_tau=0.5, seed=0)` with
    `.velocity(t) -> np.ndarray` (world, m/s).

- [ ] **Step 1: Write the failing tests.**

```python
def test_no_load_speed():
    p = replace(motor_params_from(), kq=0.0, i0=0.0)
    assert abs(steady_state(3.7, p)[0] - 3.7 / p.ke) / (3.7 / p.ke) < 1e-6

def test_steady_state_balance_and_sanity():
    p = motor_params_from(); w, T, i = steady_state(3.7, p)
    assert abs(p.ke * i - p.kq * w**2 - p.ke * p.i0) < 1e-9
    assert 3.0 < T / 9.81 * 1000 < 30.0 and 0.2 < i < 3.0           # grams, A: plausibility only

def test_voltage_for_omega_inverts():
    p = motor_params_from(); w = steady_state(3.0, p)[0]; assert abs(voltage_for_omega(w, p) - 3.0) < 1e-6

def test_motor_time_constant_range():         # 0→3.7 V, 63% of final speed
    p = motor_params_from(); t63 = simulate_step_t63(p, 3.7)   # helper in the test file, Euler 0.1 ms
    assert 0.010 < t63 < 0.150

def test_current_never_negative():
    p = motor_params_from(); assert current(5000.0, 0.0, p) == 0.0

def test_battery():
    b = Battery(300, 0.15, 0.07)
    assert b.ocv(1.0) == 4.2 and abs(b.ocv(0.5) - 3.82) < 1e-9
    assert abs(b.terminal_voltage(0.5, 2.0) - (3.82 - 2.0 * 0.22)) < 1e-9 and b.terminal_voltage(0.0, 100) == 0.0
    assert abs(b.dsoc_dt(0.3) * 3600 + 1.0) < 1e-9 and Battery(300, .15, .07, fixed_ocv=3.7).dsoc_dt(2) == 0
    assert abs(soc_for_ocv(3.82) - 0.5) < 1e-9

def test_ground_effect():
    assert abs(ground_effect_factor(1e3, 0.0155) - 1) < 1e-6 and abs(ground_effect_factor(0.0155, 0.0155) - 1 / (1 - 1 / 16)) < 1e-9

def test_gust_shape_and_turbulence():
    w = Wind(gusts=(Gust(1.0, 0.5, (3, 0, 0)),))
    assert np.allclose(w.velocity(1.25), [3, 0, 0]) and np.allclose(w.velocity(0.9), 0) and np.allclose(w.velocity(1.6), 0)
    a, b = Wind(turb_sigma=1, seed=3), Wind(turb_sigma=1, seed=3)
    assert np.allclose(a.velocity(2.0), b.velocity(2.0)) and np.allclose(Wind().velocity(2.0), 0)
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement the three modules.** Turbulence uses first-order filtered noise with
  τ = `turb_tau`, generated on a 1 ms grid from `numpy.random.default_rng(seed)` over 120 s at
  construction time, then interpolated.
- [ ] **Step 4: Run.** → PASS. Print the maximum thrust per motor (grams) at 3.7 V and 4.2 V with
  the placeholders, then record it in `SUMBER.md` as a placeholder note.

---

### Task 5: Rigid-body plant

**Files:**
- Create: `sim/physics.py`
- Test: `sim/tests/test_physics.py`

**Interfaces:**
- Consumes: `MassProps`, `MotorParams`, `Battery`, `Wind`, the aero functions, `ground_effect_factor`,
  `model_to_body`, `load_geom`.
- Produces:
  - `@dataclass class MotorLayout(pos_body_m: np.ndarray (4,3), spin: tuple[int,int,int,int])`.
  - `layout_from(geom, spin=(+1,-1,+1,-1)) -> MotorLayout`: thrust points of M1..M4 at `prop_z`.
  - `@dataclass class PlantConfig(mp: MassProps, motors: list[MotorParams], layout: MotorLayout, battery: Battery, aero: dict, wind: Wind, z_min_m: float, prop_r_m: float)`.
    `aero` holds `k_rotor_drag`, `cda_xy`, `cda_z`, and `rho`.
  - State indices: `POS=0:3` (centre of mass, world), `VEL=3:6`, `QUAT=6:10` (w, x, y, z;
    body→world), `OMEGA=10:13` (body, rad/s), `MOT=13:17` (rad/s), `SOC=17`, with `NX=18`.
  - `@dataclass class StepInfo(thrust: np.ndarray, current: np.ndarray, v_bus: float, acc_world: np.ndarray, omega_dot: np.ndarray, on_ground: bool)`.
  - `class Plant`:
    - `__init__(cfg)`, stored as `.cfg`
    - `rest_height() -> float`: height of the centre of mass when resting on the ground.
    - `initial_state(pos=(0,0,0), soc=1.0, motor_omega=None) -> np.ndarray`
    - `step(t, x, duty: np.ndarray, dt=1e-3) -> tuple[np.ndarray, StepInfo]`
    - `apply_impulse(x, d_omega_body_dps) -> np.ndarray`

- [ ] **Step 1: Write the failing tests.** Fixtures in the test file:
  - `plant` = `Plant(PlantConfig(...))` with:
    - `MassProps(0.030, np.zeros(3), np.diag([1.5e-5, 1.5e-5, 2.8e-5]))`
    - `[motor_params_from()]*4`
    - `layout_from(load_geom())`
    - `Battery(300, 0.0, 0.0, fixed_ocv=3.7)`
    - `aero` all zero except `rho = 1.2`
    - `Wind()`, `z_min_m = -0.0092`, `prop_r_m = 0.0155`
  - `x_hover` = `plant.initial_state(pos=(0, 0, 1.0), motor_omega=[w_h]*4)`, with
    `w_h = sqrt(m·g/4/kt)`.
  - `duty_hover` = `np.full(4, voltage_for_omega(w_h, p)/3.7)`.

```python
def test_hover_equilibrium():          # duty from voltage_for_omega(sqrt(m g/4/kt))
    x, info = plant.step(0.0, x_hover, duty_hover)
    assert np.linalg.norm(info.acc_world) < 1e-3 and np.linalg.norm(info.omega_dot) < 1e-3

def test_freefall():
    x0 = plant.initial_state(pos=(0, 0, 1.0)); _, info = plant.step(0.0, x0, np.zeros(4))
    assert abs(info.acc_world[2] + 9.81) < 1e-6

def test_sign_conventions():
    d = duty_hover.copy(); d[[2, 3]] += 0.05            # M3+M4 (left side) stronger
    assert plant.step(0, x_hover, d)[1].omega_dot[0] > 0
    d = duty_hover.copy(); d[[0, 3]] += 0.05            # M1+M4 (front) stronger -> nose up
    assert plant.step(0, x_hover, d)[1].omega_dot[1] < 0
    d = duty_hover.copy(); d[[1, 3]] += 0.05            # M2+M4 (CW) faster -> yaw CCW
    assert plant.step(0, x_hover, d)[1].omega_dot[2] > 0

def test_quaternion_norm():
    x = plant.apply_impulse(x_hover, (200, 100, 300))
    for k in range(1000): x, _ = plant.step(k * 1e-3, x, duty_hover)
    assert abs(np.linalg.norm(x[QUAT]) - 1) < 1e-9

def test_ground_rest():
    x = plant.initial_state(pos=(0, 0, plant.rest_height()))
    for k in range(1000): x, info = plant.step(k * 1e-3, x, np.zeros(4))
    assert info.on_ground and abs(x[POS][2] - plant.rest_height()) < 1e-6 and np.allclose(x[VEL], 0)
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement `physics.py`.**
  - **Integration:** RK4 with dt 1 ms. `v_bus` is computed from `battery.terminal_voltage(soc, I_total)`
    using the current from the previous step. The voltage of each motor = `duty_i · v_bus`.
  - **Forces:**
    - Thrust = kt·ω²·`ground_effect_factor(h_prop)` along body +z.
    - Rotor drag and body drag are computed from the airspeed (velocity − wind) and act at the
      centre of mass.
  - **Torques:**
    - Σ (r_i − com) × T_i ẑ.
    - Motor reaction −spin_i·ke·i_i ẑ.
    - Gyroscopic −ω × (Σ spin_i·j·ω_i ẑ).
  - **Ground:** if z ≤ `rest_height()` and the vertical acceleration ≤ 0, hold z, zero the velocity
    and ω, and keep the attitude.
  - The quaternion is normalised every step.
- [ ] **Step 4: Run.** → PASS.

---

### Task 6: Hover trim

**Files:**
- Create: `sim/trim.py`
- Test: `sim/tests/test_trim.py`

**Interfaces:**
- Consumes: `PlantConfig`, `steady_state`, `voltage_for_omega`.
- Produces:
  - `@dataclass class Trim(thrust_n, omega, duty, current: np.ndarray(4), i_total: float, v_bus: float, feasible: bool)`.
  - `hover_trim(cfg: PlantConfig, v_ocv: float) -> Trim`.
  - `max_thrust(cfg, v_ocv) -> tuple[float, float]` (total N, v_bus).
  - `flight_time_min(cfg, trim, prm=params.get) -> float`.

- [ ] **Step 1: Write the failing tests.** Fixtures in the test file:
  - `cfg_sym` = the `PlantConfig` fixture from Task 5, with `Battery(300, 0.15, 0.07)`.
  - `cfg_fwd` = the same, but with `com_m = (0.002, 0, 0)`.
  - `cfg_heavy_200g` = the same, but with a mass of 0.2 kg.
  - `tr_any` = `hover_trim(cfg_sym, 3.7)`.

```python
def test_trim_symmetric():
    tr = hover_trim(cfg_sym, 3.7); assert np.allclose(tr.thrust_n, cfg_sym.mp.mass_kg * 9.81 / 4) and tr.feasible

def test_trim_com_forward():                 # centre of mass moved 2 mm along body +x
    tr = hover_trim(cfg_fwd, 3.7)
    assert tr.thrust_n[[0, 3]].min() > tr.thrust_n[[1, 2]].max()
    assert abs(tr.thrust_n.sum() - cfg_fwd.mp.mass_kg * 9.81) < 1e-9

def test_trim_infeasible_when_heavy():
    assert not hover_trim(cfg_heavy_200g, 3.7).feasible

def test_flight_time_formula():
    assert abs(flight_time_min(cfg_sym, replace(tr_any, i_total=2.85), {"capacity_mah": 300, "usable_fraction": 0.8, "i_elec": 0.15}.get) - 4.8) < 1e-9
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement.**
  - A 4×4 linear system in T_i:
    - ΣT = m·g.
    - Σ(r_i − com)_y·T_i = 0 and Σ(r_i − com)_x·T_i = 0.
    - Σ spin_i·(kq/kt)·T_i = 0. The i0 friction terms cancel out because the spins are split 2:2.
  - ω = √(T/kt) and v = `voltage_for_omega`.
  - Iterate `v_bus = ocv − I_tot·(r_int + r_path)` 20 times.
  - `duty = v/v_bus` and `feasible = all(duty ≤ 1)`.
  - `max_thrust`: all duties = 1, with the same `v_bus` iteration.
- [ ] **Step 4: Run.** → PASS.

---

### Task 7: Firmware I (lpf2p, PID, attitude controller)

**Files:**
- Create: `sim/firmware/filter_lpf2p.py`, `sim/firmware/pid.py`, `sim/firmware/attitude_pid_controller.py`
- Test: `sim/tests/test_fw_pid.py`

**Interfaces:**
- Consumes: `load_espdrone_defines`, `require`.
- Produces:
  - `class Lpf2p(sample_freq, cutoff_freq)` with the attributes `b0, b1, b2, a1, a2`, `.apply(x) -> float`,
    and `.reset(v=0.0)`.
  - `class PidObject`: the C struct fields in snake_case, namely `error`, `prev_error`, `integ`,
    `deriv`, `desired`, `kp`, `ki`, `kd`, `i_limit`, `output_limit`, `dt`, `enable_d_filter`,
    `d_filter`, `out_p`, `out_i`, `out_d`.
  - `pid_init(pid, desired, kp, ki, kd, dt, sampling_rate, cutoff_freq, enable_d_filter)`.
  - `pid_update(pid, measured, update_error) -> float`.
  - `pid_set_desired`, `pid_set_error`, `pid_set_integral_limit`, `pid_reset`.
  - `saturate_signed_int16(x) -> int`.
  - `class AttitudeController(defs, update_dt)` with the attributes `pid_roll_rate`,
    `pid_pitch_rate`, `pid_yaw_rate`, `pid_roll`, `pid_pitch`, and `pid_yaw` (`PidObject`), and the
    methods:
    - `.correct_rate_pid(rr, pr, yr, rr_d, pr_d, yr_d)`
    - `.correct_attitude_pid(r, p, y, r_d, p_d, y_d) -> tuple[float, float, float]`
    - `.get_actuator_output() -> tuple[int, int, int]`
    - `.reset_roll_attitude()`, `.reset_pitch_attitude()`, `.reset_all()`

Every function gets a docstring that refers to the C file and its line numbers.

- [ ] **Step 1: Write the failing tests.**

```python
def test_lpf2p_coefficients_and_dc():
    f = Lpf2p(1000, 80)
    assert (round(f.b0, 6), round(f.a1, 6), round(f.a2, 6)) == (0.046132, -1.307285, 0.491812)
    assert abs(f.apply(1.0) - f.b0) < 1e-12
    for _ in range(300): y = f.apply(1.0)
    assert abs(y - 1) < 1e-6

def test_pid_update_exact():
    p = PidObject(); pid_init(p, 1.0, 2.0, 1.0, 0.5, 0.002, 500, 30, False)
    assert abs(pid_update(p, 0.0, True) - 252.002) < 1e-9 and abs(pid_update(p, 0.0, True) - 2.004) < 1e-9
    pid_set_integral_limit(p, 0.003); pid_update(p, 0.0, True); assert abs(p.integ - 0.003) < 1e-12

def test_saturate_and_yaw_wrap():
    assert saturate_signed_int16(40000) == 32767 and saturate_signed_int16(-40000) == -32767 and saturate_signed_int16(1490.88) == 1490
    ac = AttitudeController(load_espdrone_defines(), 1 / 500)
    ac.correct_attitude_pid(0, 0, -170, 0, 0, 170); assert ac.pid_yaw.error == -20.0

def test_rate_pid_first_step_uses_espdrone_gains():
    ac = AttitudeController(load_espdrone_defines(), 1 / 500)
    ac.correct_rate_pid(0, 0, 0, 1.0, 0, 0); assert ac.get_actuator_output()[0] == 1490   # 190 + 2.6/0.002 + 440*0.002
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Translate line by line** from `filter.c`, `pid.c`, and
  `attitude_pid_controller.c`. Gains come from `require(defs, [...])`. The integral limit follows
  `PID_*_INTEGRATION_LIMIT`, and the D filter follows `*_LPF_ENABLE`. The C int16 conversion
  (`(int16_t)in`) truncates toward zero.
- [ ] **Step 4: Run.** → PASS.

---

### Task 8: Firmware II (data types, commander, controller_pid, mixer, motors)

**Files:**
- Modify: `sim/firmware/fw_types.py`
- Create: `sim/firmware/commander_rpyt.py`, `sim/firmware/controller_pid.py`, `sim/firmware/power_distribution.py`, `sim/firmware/motors.py`
- Test: `sim/tests/test_fw_control.py`

**Interfaces:**
- Produces (`fw_types.py`):
  - `Axis3(x, y, z)`.
  - `Attitude(roll, pitch, yaw)`.
  - `Mode(x, y, z, roll, pitch, yaw)`, with the values `"disable"|"abs"|"velocity"`.
  - `Setpoint(attitude, attitude_rate, thrust: float, mode: Mode)`.
  - `SensorData(gyro: Axis3 (°/s), acc: Axis3 (g))`.
  - `State(attitude: Attitude)`.
  - `Control(roll: int, pitch: int, yaw: int, thrust: float)`.
- Produces (modules):
  - `class CommanderRpyt(defs, rate_mode_rp: bool=False)` with
    `.decode(roll_deg, pitch_deg, yaw_rate_dps, thrust_raw: int) -> Setpoint`. Translate
    `crtpCommanderRpytDecodeSetpoint` together with its thrust lock. If `rate_mode_rp`, roll/pitch
    use velocity mode (equivalent to `stabilizationModeRoll/Pitch = RATE`).
  - `class ControllerPid(defs)` with the attribute `.att: AttitudeController` and
    `.step(control: Control, setpoint, sensors, state, tick: int) -> None`.
    Modifies `control` as the C code does, including `control.yaw = -yaw`, `-gyro.y` for the pitch
    rate, reset at thrust 0, and no tilt compensation (`tiltCompensationEnabled=false`).
  - `power_distribution(control, idle_thrust=0) -> tuple[int, int, int, int]`.
  - `ratio_to_duty(ithrust: int, v_bat: float, bat_comp: bool) -> float`: 8-bit LEDC duty,
    `(ratio >> 8)/256`.

- [ ] **Step 1: Write the failing tests.** Helpers in the test file:
  - `sp_rate(yaw, thrust)`: roll/pitch `abs` at 0°, yaw `velocity` with
    `attitude_rate.yaw = yaw`, x/y/z `disable`.
  - `sp_rate_rp(thrust)`: roll/pitch/yaw all `velocity` with rate 0.

```python
def test_commander_lock_and_limits():
    c = CommanderRpyt(defs)
    assert c.decode(0, 0, 0, 30000).thrust == 0            # locked until a thrust-0 packet arrives
    c.decode(0, 0, 0, 0)
    assert c.decode(0, 0, 0, 30000).thrust == 30000 and c.decode(0, 0, 0, 500).thrust == 0 and c.decode(0, 0, 0, 65535).thrust == 60000
    sp = c.decode(5, -3, 10, 30000)
    assert (sp.mode.roll, sp.mode.pitch, sp.mode.yaw, sp.mode.z) == ("abs", "abs", "velocity", "disable")

def test_controller_yaw_negated_and_pitch_sign():
    ctl, c = ControllerPid(defs), Control()
    ctl.step(c, sp_rate(yaw=10, thrust=30000), SensorData(), State(), tick=2); assert c.yaw < 0
    ctl, c = ControllerPid(defs), Control()
    ctl.step(c, sp_rate_rp(thrust=30000), SensorData(gyro=Axis3(0, 10, 0)), State(), tick=2); assert c.pitch > 0

def test_controller_runs_on_even_ticks_and_resets_on_zero_thrust():
    ctl, c = ControllerPid(defs), Control()
    ctl.step(c, sp_rate(yaw=10, thrust=30000), SensorData(), State(), tick=1); assert c.yaw == 0
    ctl.step(c, sp_rate(yaw=10, thrust=0), SensorData(), State(), tick=2)
    assert (c.roll, c.pitch, c.yaw, c.thrust) == (0, 0, 0, 0) and ctl.att.pid_yaw_rate.integ == 0

def test_mixer_quad_x():
    assert power_distribution(Control(1000, 0, 0, 30000)) == (29500, 29500, 30500, 30500)
    assert power_distribution(Control(0, 1000, 0, 30000)) == (30500, 29500, 29500, 30500)
    assert power_distribution(Control(0, 0, 100, 30000)) == (30100, 29900, 30100, 29900)
    assert power_distribution(Control(0, 0, 1000, 65000))[0] == 65535 and power_distribution(Control(0, 0, -1000, 500))[0] == 0
    assert power_distribution(Control(-1, 0, 0, 30000)) == (30000,) * 4

def test_ratio_to_duty():
    assert ratio_to_duty(65535, 4.0, False) == 255 / 256 and ratio_to_duty(32768, 4.0, False) == 0.5
    assert ratio_to_duty(32768, 4.0, True) == 96 / 256 and ratio_to_duty(32768, 0.05, True) == 0.0
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Translate** from `crtp_commander_rpyt.c`, `controller_pid.c`,
  `power_distribution_stock.c` (`QUAD_FORMATION_X`), and `motors.c` (the
  `ENABLE_THRUST_BAT_COMPENSATED` part and `motorsConv16ToBits`).
  - `positionController` is not translated. In disable mode, `actuatorThrust = setpoint.thrust`.
  - Record this assumption in the docstring.
- [ ] **Step 4: Run.** → PASS.

---

### Task 9: Firmware III (sensor processing, sensfusion6, estimator)

**Files:**
- Create: `sim/firmware/sensors_proc.py`, `sim/firmware/sensfusion6.py`, `sim/firmware/estimator_complementary.py`
- Test: `sim/tests/test_fw_sensors.py`

**Interfaces:**
- Produces:
  - `class SensorsProcessor(defs, remap: AxisRemap = AxisRemap.FIRMWARE_DEFAULT)` with
    `.feed(gyro_raw: tuple[int,int,int], acc_raw: tuple[int,int,int]) -> SensorData | None`.
    It returns `None` until the bias is found (1024-sample buffer + variance check as in C), then
    applies `accScale`, the remap, scaling, and lpf2p.
    - The remap replaces the fixed x negation in C and is applied to `(raw − bias)` (gyro) or `raw`
      (acc).
    - `FIRMWARE_DEFAULT` reproduces the C code.
  - `class Sensfusion6(defs)` with the methods:
    - `.update_q(gx, gy, gz, ax, ay, az, dt)` (°/s, g)
    - `.get_euler_rpy() -> tuple`: roll = atan2(gy, gz), pitch = asin(gx), and yaw as in C, in
      degrees.
    - `.get_inv_thrust_compensation_for_tilt()`
    - `.get_acc_z_without_gravity(ax, ay, az)`
  - `euler_from_quat(q_body_to_world) -> tuple[float, float, float]`: the **same** formula as
    `get_euler_rpy`, also used for the true attitude in the simulator.
  - `class EstimatorComplementary(defs)` with `.step(state: State, sensors: SensorData, tick: int) -> None`.
    The update runs whenever `tick % (RATE_MAIN_LOOP/250) == 0`, and it counts `update_count`.

- [ ] **Step 1: Write the failing tests.**

```python
def test_bias_then_data():
    sp = SensorsProcessor(defs); outs = [sp.feed((0, 0, 0), (0, 0, 2048)) for _ in range(1023)]
    assert all(o is None for o in outs)
    outs = [sp.feed((0, 0, 0), (0, 0, 2048)) for _ in range(600)]; assert outs[-1] is not None

def test_default_remap_negates_x_and_custom_remap():
    sp = calibrated(SensorsProcessor(defs))                       # helper: 1500 still samples
    for _ in range(300): d = sp.feed((164, 0, 0), (0, 0, 2048))
    assert abs(d.gyro.x + 164 * 4000 / 65536) < 0.05 and abs(d.acc.z - 1.0) < 0.01
    sp = calibrated(SensorsProcessor(defs, AxisRemap((1, 0, 2), (-1, -1, -1))), acc=(0, 0, -2048))
    for _ in range(300): d = sp.feed((0, 164, 0), (0, 0, -2048))
    assert abs(d.gyro.x + 164 * 4000 / 65536) < 0.05 and abs(d.acc.z - 1.0) < 0.01

def test_sensfusion_converges_roll_pitch_and_integrates_yaw():
    for acc, idx, want in [((0, 0.5, 0.8660254), 0, 30.0), ((0.5, 0, 0.8660254), 1, 30.0)]:
        f = Sensfusion6(defs)
        for _ in range(5000): f.update_q(0, 0, 0, *acc, 1 / 250)   # Mahony tau ~2.5 s, so 20 s
        assert abs(f.get_euler_rpy()[idx] - want) < 0.5
    f = Sensfusion6(defs)
    for _ in range(250): f.update_q(0, 0, 90, 0, 0, 1, 1 / 250)
    assert abs(f.get_euler_rpy()[2] - 90) < 1.0

def test_estimator_rate():
    e, s = EstimatorComplementary(defs), State()
    for k in range(1, 101): e.step(s, SensorData(acc=Axis3(0, 0, 1)), k)
    assert e.update_count == 25
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Translate** from `sensors_mpu6050_hm5883L_ms5611.c` (steps 2.1–2.5: bias search,
  `processAccScale`, conversion, lpf2p), `sensfusion6.c` (the Mahony branch), and
  `estimator_complementary.c`. Constants come from `defs`, including
  `MPU6050_DEG_PER_LSB_2000` and `MPU6050_G_PER_LSB_16` from `mpu6050.h`.
- [ ] **Step 4: Run.** → PASS.

---

### Task 10: Firmware IV (stabilizer loop)

**Files:**
- Create: `sim/firmware/stabilizer.py`
- Test: `sim/tests/test_fw_stabilizer.py`

**Interfaces:**
- Consumes: all firmware modules from Tasks 7–9.
- Produces:
  - `@dataclass class FirmwareConfig(target="CONFIG_TARGET_ESP32_S2_DRONE_V1_2", remap=AxisRemap.FIRMWARE_DEFAULT, bat_comp=False, rate_mode_rp=False, gain_scale: dict[str, float] = {})`.
    `gain_scale` maps prefixes to factors. For example, `{"PID_ROLL_RATE": 2.0}` multiplies
    `PID_ROLL_RATE_KP/_KI/_KD`.
  - `@dataclass class TickOut(duty: np.ndarray, ratio: tuple[int,int,int,int], control: Control, control_applied: tuple[float,float,float], state: State, sensors: SensorData | None)`.
  - `class Firmware(cfg: FirmwareConfig)` with the members:
    - `.defs`
    - `.tick(gyro_raw, acc_raw, v_bat: float, cmd: tuple[float, float, float, int], inject=(0.0, 0.0, 0.0)) -> TickOut`

  `tick` starts at 1 like `stabilizer.c`, then runs sensors → estimator → controller →
  (control + inject) → mixer → motors. Before the sensors are calibrated, duty = 0.

- [ ] **Step 1: Write the failing tests.**

```python
def test_zero_duty_before_calibration():
    fw = Firmware(FirmwareConfig())
    assert all(np.all(fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 30000)).duty == 0) for _ in range(1000))

def test_level_hover_equal_duty():
    fw = Firmware(FirmwareConfig())
    for k in range(3000): out = fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 0 if k < 1500 else 30000))
    assert np.ptp(out.duty) <= 1 / 256 and abs(out.duty[0] - (30000 >> 8) / 256) <= 1 / 256

def test_gain_scale():
    assert Firmware(FirmwareConfig(gain_scale={"PID_ROLL_RATE": 2.0})).defs["PID_ROLL_RATE_KP"] == 380.0

def test_inject_reaches_mixer():
    fw = calibrated_unlocked(Firmware(FirmwareConfig()))            # helper
    out = fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 30000), inject=(2000, 0, 0))
    assert out.duty[2] > out.duty[0]                                 # +roll: M3/M4 go up
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement.** The order follows `stabilizerTask` in `stabilizer.c`.
- [ ] **Step 4: Run.** → PASS.

---

### Task 11: IMU model and closed-loop simulator

**Files:**
- Create: `sim/sensors.py`, `sim/simulate.py`
- Test: `sim/tests/test_simulate.py`

**Interfaces:**
- Consumes: `Plant`, `PlantConfig`, `hover_trim`, `Firmware`, `FirmwareConfig`,
  `euler_from_quat`, `load_geom`, `load_pcb`, `chip_axes_model`, `chip_axes_body`,
  `remap_from_axes`, `drone_mass_props`, `motor_params_from`, `battery_from`, `params.get`.
- Produces (`sensors.py`):
  - `class Mpu6050Model(axes_body: np.ndarray, pos_body_m: np.ndarray, prm=params.get, noise=True, seed=0, vibration_g=0.0)`
    with `.sample(x, info: StepInfo, com_m) -> tuple[tuple[int,int,int], tuple[int,int,int]]`.
  - This model computes:
    - The specific force at U3: `Rᵀ(a_dunia + g ẑ) + ω̇ × r + ω × (ω × r)` (`a_dunia` = world
      acceleration), with r = U3 position − com.
    - Rotation into the chip frame.
    - LSB: 16.4 LSB/(°/s) and 2048 LSB/g.
    - DLPF 42 Hz (2nd-order Butterworth at 1 kHz).
    - Noise `density·√(1.57·42)`, a fixed gyro bias `gyro_bias` in a random direction (seed).
    - Vibration (a sine at the mean motor rotation frequency).
    - Quantisation and int16 clamping.
- Produces (`simulate.py`):
  - `@dataclass class Scenario(name, duration_s, cmd: Callable[[float, dict], tuple[float, float, float, int | None]], alt_ref_m=0.5, wind=Wind(), impulses: tuple = (), inject: Callable[[float], tuple] | None = None, start_in_air=True)`.
    `cmd` returns `thrust None` to use the altitude helper. `impulses` holds
    `(t, (dp, dq, dr) °/s)`.
  - `@dataclass class SimConfig(with_camera=True, v_ocv: float | None = 3.8, start_soc=1.0, motor_scale=(1, 1, 1, 1), param_overrides: dict = {}, fw: FirmwareConfig | None = None, spin=(+1, -1, +1, -1), extra_delay_ms=0.0, noise=True, seed=0, vibration_g=0.0, thrust_scale=1.0, inertia_scale=1.0, j_scale=1.0)`.
    `fw=None` means the analytic remap from the PCB is used. `v_ocv=None` means the battery is used,
    with a falling SoC.
  - `@dataclass class SimResult(t, pos, vel, euler_true, euler_est, omega_dps, duty, thrust, current, v_bus, control, control_applied, diverged: bool, reason: str, trim: Trim)`.
    All series are `np.ndarray`, and angles are in degrees with the firmware convention.
  - `class AltHelper(hover_thrust_raw: int, kp=20000.0, kd=8000.0)` with
    `.thrust(z_ref, z, vz) -> int` (clamped to 0–60000). This class is a **test tool, not firmware**,
    and must be labelled as such.
  - `analytic_remap() -> AxisRemap`.
  - `build(cfg: SimConfig) -> tuple[Plant, Firmware, Mpu6050Model, Trim]`.
  - `run(scenario: Scenario, cfg: SimConfig) -> SimResult`.

Order of `run`:
1. Pre-roll of 1.5 s: the firmware is fed still samples from the initial pose (the drone is "held"),
   with a thrust command of 0 to unlock it.
2. Release at `alt_ref_m` with motor ω = trim.
3. 1 kHz loop.
4. Extra delay = a queue of `round(extra_delay_ms)` ticks between the firmware and the plant.
5. Stop with `diverged=True` if any value is non-finite, |roll| or |pitch| > 120°,
   |ω| > 3000 °/s, or |pos| > 50 m.

- [ ] **Step 1: Write the failing tests.**

The helper `still_info(plant)` in the test file = a `StepInfo` with zero `acc_world` and `omega_dot`,
and `on_ground=False`.

```python
def hover(dur): return Scenario("hover", dur, lambda t, o: (0.0, 0.0, 0.0, None))

def test_imu_static_bottom_side():
    plant, fw, imu, tr = build(SimConfig(noise=False))
    g, a = imu.sample(plant.initial_state(pos=(0, 0, 1)), still_info(plant), plant.cfg.mp.com_m)
    assert abs(a[2] + 2048) <= 2 and abs(a[0]) <= 2 and abs(a[1]) <= 2

def test_analytic_remap_value():
    assert analytic_remap() == AxisRemap((1, 0, 2), (-1, -1, -1))

def test_hover_stable_analytic_remap():
    r = run(hover(3.0), SimConfig())
    assert not r.diverged and abs(r.pos[-1, 2] - 0.5) < 0.1 and np.abs(r.euler_true[:, :2]).max() < 3.0

def test_wrong_gain_diverges_cleanly():
    r = run(hover(3.0), SimConfig(fw=FirmwareConfig(remap=analytic_remap(), gain_scale={"PID_ROLL_RATE": 20.0})))
    assert r.diverged and r.reason

def test_runtime_budget():
    t0 = time.perf_counter(); run(hover(5.0), SimConfig()); assert time.perf_counter() - t0 < 15.0
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement `sensors.py` and `simulate.py`.**
  - U3 position in the model = (`pos_model_mm`, `fc_z` − `mpu_thick_mm`/2) for side B, then converted
    through `model_to_body`.
  - If `test_runtime_budget` fails, profile first, then replace the small numpy vector operations in
    `Plant.step` with scalar `math`.
- [ ] **Step 4: Run.** → PASS. If `test_hover_stable_analytic_remap` fails, look for the bug in the
  translation or the plant **before** moving on. The sign analysis in DESAIN.md section 8 shows that
  this combination should be stable.

---

### Task 12: Check framework, report, and static checks

**Files:**
- Create: `sim/config_cek.py`, `sim/checks.py`, `sim/report.py`, `sim/run_checks.py`, `sim/metrics.py`
- Test: `sim/tests/test_checks_static.py`, `sim/tests/test_metrics.py`

**Interfaces:**
- Consumes: all earlier modules.
- Produces:
  - `config_cek.py` (check configuration): the constants below, exactly.
  - `@dataclass class CheckResult(nama: str, status: str ("OK"|"GAGAL"|"INFO"), ringkasan: str, angka: dict[str, float], grafik: list[Path], catatan: list[str])`.
    Fields: `nama` = name, `ringkasan` = summary, `angka` = numbers, `grafik` = plots, `catatan` = notes; `"GAGAL"` = FAIL.
  - `class Ctx(out_dir: Path, fast: bool = False)`, with cached `.geom`, `.pcb`, `.defs`, and
    `.base_cfg`, plus `.run(scenario, cfg) -> SimResult` (memoised by name + cfg).
  - `CHECKS: dict[str, Callable[[Ctx], CheckResult]]`: registration order = report order.
  - `run_one(name, ctx) -> CheckResult`: turns an exception into FAIL, with the traceback in
    `catatan`.
  - `write_report(results, ctx) -> Path` (`sim/hasil/laporan.md`, the results report).
  - CLI `run_checks.py [nama ...] [--cepat]` (`nama` = check name, `--cepat` = fast).
  - `metrics.py`:
    - `overshoot(t, y, t0, target) -> float` (fraction)
    - `settling_time(t, y, t0, target, band) -> float` (∞ if it never settles)
    - `recovery_time(t, roll, pitch, t0, tol_deg) -> float`
    - `saturation_time(t, duty, t0) -> float` (duty == 0 or ≥ 255/256)
    - `decay_ratio(t, y, t0, dt) -> float`

Contents of `config_cek.py` (name glosses: `MAKS` = max, `LANGKAH` = step, `SUDUT` = angle,
`MENETAP` = settling, `PITA` = band, `HEMBUSAN` = gust, `MIRING` = tilt, `PULIH` = recovery,
`BENTURAN` = knock, `LEMAH` = weak, `GALAT_TUNAK` = steady-state error, `BATERAI` = battery,
`KEPEKAAN` = sensitivity):

```python
HOVER_DUTY_MAKS = 0.60; TW_MIN_3V7 = 2.0; TW_MIN_3V5 = 1.6; BEBAN_MOTOR_MAKS = 0.10
PM_MIN_DEG = 45.0; GM_MIN_DB = 6.0
LANGKAH_SUDUT_DEG = 20.0; LANGKAH_YAW_DPS = 180.0; OVERSHOOT_MAKS = 0.20; MENETAP_MAKS_S = 0.5; PITA_MENETAP = 0.02; SATURASI_MAKS_S = 0.050
HEMBUSAN_MPS = 3.0; HEMBUSAN_DURASI_S = 0.5; MIRING_MAKS_DEG = 30.0; PULIH_HEMBUSAN_S = 1.0
BENTURAN_DPS = 500.0; PULIH_BENTURAN_S = 0.5; PULIH_TOL_DEG = 2.0
MOTOR_LEMAH = 0.90; GALAT_TUNAK_MAKS_DEG = 2.0
BATERAI_V = [4.2, 4.0, 3.8, 3.7, 3.6, 3.5]
KEPEKAAN = {"thrust_scale": [0.7, 1.3], "inertia_scale": [0.7, 1.3], "j_scale": [0.5, 2.0], "extra_delay_ms": [2.5, 5.0]}
SKALA_GAIN = [0.5, 0.75, 1.0, 1.25, 1.5, 2.0]
```

Checks in this task:
- **`check_massa`** (mass) (INFO): mass, centre of mass relative to the motor centre (mm, body), and
  the inertia diagonal, with and without the camera.
- **`check_hover`**: `duty_hover_3v7`, `tw_3v7`, `tw_3v5`, `arus_hover_A` (hover current), and
  `waktu_terbang_min` (flight time), with and without the camera. Status FAIL if the configuration with
  the camera crosses a threshold.
- **`check_beban_motor`** (motor load): `(T_maks − T_rata)/T_rata` ≤ `BEBAN_MOTOR_MAKS`, from `hover_trim`
  at 3.7 V. Extra numbers: `duty_motor_terberat` (duty of the most loaded motor) and
  `sisa_kendali = 1 − duty_motor_terberat` (control headroom).

The report contains:
- A summary table.
- A section per check.
- The **"Parameter belum pasti"** (uncertain parameters) table from `placeholders()`, along with
  whether `motor_fit.json` is used. Row format: ``| `nama` | nilai | lo–hi | satuan | sumber |``.
- A line with the firmware target, the commit, and the PID gains in use. Each gain is printed in the
  format `NAMA = {nilai:g}`, for example `PID_ROLL_RATE_KP = 190`.

- [ ] **Step 1: Write the failing tests.**

```python
def test_metrics_exact():
    t = np.arange(0, 2, 0.001); y = np.where(t < 1, 0, 20 * (1 - np.exp(-(t - 1) / 0.05)))
    assert overshoot(t, y, 1.0, 20) == 0.0 and abs(settling_time(t, y, 1.0, 20, 0.02) - 0.05 * np.log(50)) < 0.002
    d = np.full((len(t), 4), 0.5); d[1000:1030, 2] = 255 / 256
    assert abs(saturation_time(t, d, 0.0) - 0.030) < 0.0015

def test_report_lists_placeholders(tmp_path):
    p = write_report([run_one("check_massa", Ctx(tmp_path, fast=True))], Ctx(tmp_path, fast=True))
    s = p.read_text(encoding="utf-8"); assert "Parameter belum pasti" in s and "| `ct` |" in s and "check_massa" in s

def test_report_prints_gains(tmp_path):
    s = write_report([], Ctx(tmp_path, fast=True)).read_text(encoding="utf-8")
    assert "PID_ROLL_RATE_KP = 190" in s and "9d5a4f8" in s

def test_hover_check_keys_and_gagal_when_heavy(tmp_path):
    r = run_one("check_hover", Ctx(tmp_path, fast=True))
    assert {"duty_hover_3v7", "tw_3v7", "tw_3v5", "arus_hover_A", "waktu_terbang_min"} <= r.angka.keys()
    ctx = Ctx(tmp_path, fast=True); ctx.base_cfg = replace(ctx.base_cfg, param_overrides={"m_battery": 30.0})
    assert run_one("check_hover", ctx).status == "GAGAL"

def test_check_exception_becomes_gagal(tmp_path, monkeypatch):
    monkeypatch.setitem(CHECKS, "check_rusak", lambda ctx: 1 / 0)
    r = run_one("check_rusak", Ctx(tmp_path)); assert r.status == "GAGAL" and "ZeroDivisionError" in "\n".join(r.catatan)

def test_missing_pcb_json_message(tmp_path, monkeypatch):
    monkeypatch.setattr(geom_frames, "DATA", tmp_path)
    with pytest.raises(SystemExit, match="export_pcb.py"): geom_frames.load_pcb()
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement.**
  - Plots are made with the matplotlib `Agg` backend, as PNG files in `ctx.out_dir`.
  - `--cepat` (`ctx.fast`) halves the scenario durations. This mode is only for tests; the official
    report is made without `--cepat`.
  - Console summary: one line per check, in the format `[OK   ] check_hover  duty 0.43, T/W 2.3 ...`.
- [ ] **Step 4: Run.** → PASS, then run
  `D:\Anaconda\python.exe run_checks.py massa hover beban_motor` and open `hasil/laporan.md`.

---

### Task 13: Direction and IMU orientation checks

**Files:**
- Modify: `sim/checks.py`
- Test: `sim/tests/test_checks_arah.py`

**Interfaces:**
- Consumes: `run`, `Scenario`, `SimConfig`, `FirmwareConfig`, `analytic_remap`, `all_remaps`,
  `decay_ratio`.
- Produces:
  - `remap_to_c(remap: AxisRemap) -> list[str]`: 6 replacement C lines for step 2.4 in
    `sensors_mpu6050_hm5883L_ms5611.c`.
  - The checks `check_arah` (directions) and `check_imu_orientasi` (IMU orientation).

Check contents:
- **`check_arah`:**
  - For roll, pitch, and yaw: an impulse of +100 °/s, after which `decay_ratio` after 0.3 s must be < 0.2.
  - A yaw rate step of +90 °/s for 1 s with the README `spin` must be stable.
  - If that fails but the reversed `spin` `(-1, +1, -1, +1)` is stable, the status is FAIL with the
    note "arah prop README terbalik" (README prop direction reversed), followed by the correct direction per motor.
  - If both fail, FAIL "rantai yaw tidak stabil" (yaw chain unstable).
- **`check_imu_orientasi`:**
  - Run a 2 s hover with the analytic remap and with `FIRMWARE_DEFAULT`.
  - Status OK if the analytic remap is stable.
  - The notes contain the result of the default remap (expected to diverge) and the output of `remap_to_c(analitik)`.
  - If the analytic remap fails, try all 48 remaps and list the stable ones (FAIL).

- [ ] **Step 1: Write the failing tests.**

```python
def test_remap_to_c():
    lines = remap_to_c(AxisRemap((1, 0, 2), (-1, -1, -1)))
    assert lines[0] == "sensorData.gyro.x = -(gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;"
    assert lines[3] == "accScaled.x = -(accelRaw.y) * SENSORS_G_PER_LSB_CFG / accScale;" and len(lines) == 6

def test_remap_to_c_default_matches_firmware():
    assert remap_to_c(AxisRemap.FIRMWARE_DEFAULT)[0] == "sensorData.gyro.x = -(gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;"

@pytest.mark.slow
def test_check_arah_and_imu(tmp_path):
    ctx = Ctx(tmp_path, fast=True)
    assert run_one("check_arah", ctx).status in ("OK", "GAGAL") and run_one("check_imu_orientasi", ctx).status in ("OK", "GAGAL")
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement both checks and `remap_to_c`.**
- [ ] **Step 4: Run** with `-m "slow or not slow"` → PASS. Also run
  `run_checks.py arah imu_orientasi` and record the results. **These results matter for the firmware
  (TODO 10)**, so report them to the user.

---

### Task 14: Frequency response and margins

**Files:**
- Create: `sim/linear.py`
- Modify: `sim/checks.py` (`check_margin`)
- Test: `sim/tests/test_linear.py`

**Interfaces:**
- Consumes: `run`, `Scenario`, `SimConfig`, and `control` (python-control).
- **Linearisation method (DESAIN 8.5):** the open-loop frequency response is measured on the full
  model with a small multisine injection at the mixer input. This technique uses the same nonlinear
  simulation, with no need for a firmware state vector. It is verified in two ways:
  - A test on a known linear system (below).
  - Comparing the GM with the diverging gain scale in `check_sapuan_gain` (gain sweep, Task 16).
- Produces:
  - `multisine(freqs_hz, amp, seed=0) -> Callable[[float], float]` (Schroeder phases).
  - `estimate_loop(u_plant: np.ndarray, c: np.ndarray, fs: float, freqs_hz) -> np.ndarray`
    (complex): L = −C/U through a single-bin DFT per frequency.
  - `loop_frd(cfg: SimConfig, axis: str, mode: str, duration_s=8.0, settle_s=1.0) -> control.FrequencyResponseData`.
    `axis` ∈ roll/pitch/yaw, and `mode` ∈ `"sudut"`/`"rate"` (`"sudut"` = angle). Rate mode uses
    `FirmwareConfig.rate_mode_rp=True`.
  - `margins(frd) -> dict` with the keys `gm_db`, `pm_deg`, `wc_hz`, `w180_hz`, from
    `control.stability_margins`.

Rules:
- Default frequencies: 24 log-spaced points over 0.5–150 Hz, rounded to multiples of 1/(duration − settle).
- Injection amplitude: 400 (int16 control units) per axis.
- Injection through `Scenario.inject`. U = `control_applied`, C = `control` before the injection.
- `check_margin`: roll/pitch in angle and rate mode, yaw in rate mode. FAIL if any
  `pm_deg < PM_MIN_DEG` or `gm_db < GM_MIN_DB`. A Bode plot per axis.

- [ ] **Step 1: Write the failing tests.**

```python
def test_estimate_loop_known_filter():
    fs, f = 1000.0, [2.0, 10.0, 40.0]; u = multisine(f, 1.0)(np.arange(0, 8, 1 / fs))
    b, a = [0.2, 0.1], [1.0, -0.6]; c = -scipy.signal.lfilter(b, a, u)
    L = estimate_loop(u[1000:], c[1000:], fs, f)
    H = scipy.signal.freqz(b, a, worN=np.array(f), fs=fs)[1]
    assert np.allclose(np.abs(L), np.abs(H), rtol=0.02) and np.allclose(np.angle(L, deg=True), np.angle(H, deg=True), atol=2.0)

def test_margins_match_python_control():
    sys = control.tf([10], [1, 6, 5, 0]); w = np.logspace(-1, 2, 400)
    m = margins(control.frd(sys, w)); gm, pm, _, _ = control.margin(sys)
    assert abs(m["gm_db"] - 20 * np.log10(gm)) < 0.5 and abs(m["pm_deg"] - pm) < 1.0

@pytest.mark.slow
def test_loop_frd_roll_runs():
    m = margins(loop_frd(SimConfig(), "roll", "sudut", duration_s=4.0)); assert np.isfinite(m["pm_deg"])
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement `linear.py` and `check_margin`.**
- [ ] **Step 4: Run.** → PASS.

---

### Task 15: Time-domain checks (step, gust, knock, weak motor, battery)

**Files:**
- Modify: `sim/checks.py`
- Test: `sim/tests/test_checks_time.py`

**Interfaces:**
- Consumes: `run`, `Scenario`, `SimConfig`, `Wind`, `Gust`, `metrics.*`, `loop_frd`, `margins`,
  `hover_trim`, `config_cek.*`.
- Produces: the checks `check_langkah` (step), `check_hembusan` (gust), `check_benturan` (knock),
  `check_motor_lemah` (weak motor), and `check_baterai` (battery), registered in that order after `check_margin`.

Check contents, with all thresholds from `config_cek`:
- **`check_langkah`:**
  - A 20° angle step at t = 1 s for roll and pitch (separately), and a 180 °/s yaw rate step.
  - Passes if `overshoot ≤ OVERSHOOT_MAKS`, `settling_time(band = PITA_MENETAP·langkah) ≤ MENETAP_MAKS_S`,
    and `saturation_time ≤ SATURASI_MAKS_S`.
- **`check_hembusan`:** `Gust(1.0, 0.5, (3, 0, 0))` and `(0, 3, 0)` in the world frame. Passes if the
  maximum tilt ≤ 30° and `recovery_time ≤ PULIH_HEMBUSAN_S`.
- **`check_benturan`:** impulses of `(500, 0, 0)` and `(0, 500, 0)` °/s at t = 1 s. Passes if it does
  not diverge, the tilt stays < 90°, and `recovery_time ≤ PULIH_BENTURAN_S`.
- **`check_motor_lemah`:** `motor_scale` of 0.9 on M1..M4 in turn, 4 s hover.
  - Steady-state error = mean |roll|, |pitch| over the last 1 s, must be ≤ 2°.
  - Mean |yaw rate| over the last 1 s must be ≤ 5 °/s.
- **`check_baterai`:** for each `BATERAI_V`, with `bat_comp` False and True:
  - Duty trim, angle-mode roll margin, and a 20° roll step.
  - FAIL if any combination diverges or `pm_deg < PM_MIN_DEG`.
  - A table of hover duty vs voltage.

- [ ] **Step 1: Write the failing tests.**

```python
CEK_WAKTU = ["check_langkah", "check_hembusan", "check_benturan", "check_motor_lemah", "check_baterai"]

def test_time_checks_registered_in_order():
    k = list(CHECKS); assert [k.index(n) for n in CEK_WAKTU] == sorted(k.index(n) for n in CEK_WAKTU)

@pytest.mark.slow
@pytest.mark.parametrize("nama", CEK_WAKTU)
def test_time_check_smoke(tmp_path, nama):
    r = run_one(nama, Ctx(tmp_path, fast=True))
    assert r.status in ("OK", "GAGAL") and r.angka and r.grafik and all(p.exists() for p in r.grafik)
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement all five checks.**
- [ ] **Step 4: Run** with `-m "slow or not slow"` → PASS.

---

### Task 16: Sensitivity, gain sweep, vibration, take-off, motor calibration

**Files:**
- Modify: `sim/checks.py`, `sim/params.py`
- Create: `sim/fit_motor.py`, `sim/data/contoh_ukur_motor.csv` (example motor measurement)
- Test: `sim/tests/test_checks_extra.py`, `sim/tests/test_fit_motor.py`

**Interfaces:**
- Consumes: `loop_frd`, `margins`, `run`, `hover_trim`, `max_thrust`, `motor_params_from`,
  `steady_state`, and `scipy.optimize.least_squares`.
- Produces:
  - `check_kepekaan` (sensitivity) (INFO): for each key and value in `KEPEKAAN`, record the
    angle-mode roll `pm_deg`/`gm_db` and the T/W at 3.7 V. Rows below a threshold are marked "GAGAL" (FAIL) in the table.
  - `check_sapuan_gain` (gain sweep) (INFO): for each `SKALA_GAIN`, all of the prefixes `PID_ROLL`, `PID_PITCH`,
    `PID_ROLL_RATE`, and `PID_PITCH_RATE` are scaled. Record the margins and the result of a 3 s hover
    with a 100 °/s impulse (stable/divergent). Compare the first diverging scale with
    `10^(gm_db/20)` from scale 1.0.
  - `check_getaran` (vibration) (INFO): `vibration_g` ∈ {0, 0.5, 1.0}, then the standard deviation of
    the motor duty during hover.
  - `check_lepas_landas` (take-off) (INFO): `start_in_air=False`, climb to 0.5 m. Record the duty at 2 cm vs
    0.5 m (ground effect).
  - `fit_motor.py`:
    - `fit(csv_path) -> dict`, of the form `{"params": {...}, "rms_gram": float, "n": int}`.
    - Without an `arus` (current) column, `kv`, `r_motor`, and `ct` are fitted, while `cq` stays at
      the placeholder. Thrust data alone cannot separate the kv/ct/cq scales, so the report adds the
      note "cq not measured yet".
    - With an `arus` column, `cq` is fitted too.
    - `main()` writes `data/motor_fit.json` with `{"params": {...}, "rms_gram": float, "n": int, "sumber": csv}`.
    - Required CSV columns `tegangan,duty,gram` (voltage, duty, grams), while `arus` is optional.
  - `params.load_motor_fit(path=DATA/"motor_fit.json") -> bool` is called on the first `params.get`.
    If the file exists, the values are replaced and the status becomes `"ukur"` (measured).

- [ ] **Step 1: Write the failing tests.**

```python
def test_fit_recovers_synthetic(tmp_path):       # helpers synth_rows/write_csv in the test file
    p = motor_params_from(); rows = synth_rows(p, volts=[3.6, 3.9, 4.2], duties=np.linspace(0.2, 1, 9), with_current=True)
    f = fit(write_csv(tmp_path, rows))["params"]
    assert abs(f["kv"] / get("kv") - 1) < 0.05 and abs(f["ct"] / get("ct") - 1) < 0.05 and abs(f["cq"] / get("cq") - 1) < 0.05

def test_fit_without_current_runs(tmp_path):
    rows = synth_rows(motor_params_from(), volts=[3.7, 4.2], duties=np.linspace(0.3, 1, 6), with_current=False)
    r = fit(write_csv(tmp_path, rows)); assert "cq" not in r["params"] and r["rms_gram"] < 0.5 and r["n"] == 12

def test_fit_missing_column(tmp_path):
    (tmp_path / "x.csv").write_text("tegangan,duty\n3.7,0.5\n", encoding="utf-8")
    with pytest.raises(ValueError, match="gram"): fit(tmp_path / "x.csv")

def test_motor_fit_marks_status(tmp_path):
    write_fit_json(tmp_path / "motor_fit.json", {"kv": 17000.0})       # helper: output format of main()
    try:
        assert params.load_motor_fit(tmp_path / "motor_fit.json") and params.PARAMS["kv"].status == "ukur" and params.get("kv") == 17000.0
    finally:
        params.load_motor_fit(tmp_path / "tidak_ada.json"); assert params.PARAMS["kv"].status == "placeholder"

@pytest.mark.slow
@pytest.mark.parametrize("nama", ["check_kepekaan", "check_sapuan_gain", "check_getaran", "check_lepas_landas"])
def test_extra_check_smoke(tmp_path, nama):
    r = run_one(nama, Ctx(tmp_path, fast=True)); assert r.status in ("INFO", "GAGAL") and r.angka
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement.**
  - `load_motor_fit` must restore the original `PARAMS` when called with a file that does not exist,
    so tests do not leak into each other. Keep a copy of the initial values.
  - `contoh_ukur_motor.csv` holds the header and 3 example rows marked "contoh, ganti dengan hasil
    ukur" (example, replace with measured results).
  - The report adds short steps on how to measure: the motor and prop are mounted upside down on a
    scale, then the duty is raised step by step for each voltage.
- [ ] **Step 4: Run** with `-m "slow or not slow"` → PASS.

---

### Task 17: Full run and documentation

**Files:**
- Modify: `D:\drone\README.md` (new section "Stability simulation")
- Modify: `D:\drone\CLAUDE.md` (the `sim/` row in the "Folder contents" table, plus new pitfalls if any)
- Create: `sim/hasil/laporan.md` (generated)

- [ ] **Step 1: Run the whole suite.** `D:\Anaconda\python.exe -m pytest tests -q -m "slow or not slow"`
  → all PASS.
- [ ] **Step 2: Do the official run and record its time.**
  `Measure-Command { D:\Anaconda\python.exe run_checks.py }` → < 5 minutes, and `hasil/laporan.md`
  contains all 15 checks.
- [ ] **Step 3: Read the report critically.**
  - Is there a FAIL caused by a simulator bug rather than by a property of the drone? For example, a
    step response that does not match the margins, or a gain sweep that disagrees with the GM. If so,
    fix it, then repeat Steps 1–2.
- [ ] **Step 4: Write the documentation.**
  - **README:** how to run the simulation, how to read the report, how to use `fit_motor.py`, and a
    warning that the results rest on placeholders until the motors are measured.
  - **CLAUDE.md:** the `sim/` row in the "Folder contents" table, a summary of the main findings (IMU
    orientation, prop direction, margins), and how to regenerate `data/*.json` after the PCB/3D changes.
