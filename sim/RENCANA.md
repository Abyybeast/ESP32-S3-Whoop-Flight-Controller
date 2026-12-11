# Simulasi Kestabilan Terbang — Rencana Implementasi

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Membuat folder `sim/` berisi simulator Python untuk whoop 65 mm ini. Satu perintah
menjalankan semua cek kestabilan dengan logika ESP-Drone asli, lalu menulis laporan OK/GAGAL.

**Architecture:**
- Plant fisika 6 derajat kebebasan: motor brushed berbasis tegangan dan baterai 1S. Massa dan
  geometrinya diambil dari OpenSCAD dan PCB.
- Model MPU-6050 yang memberi pembacaan mentah dalam kerangka chip U3.
- Terjemahan Python dari modul ESP-Drone, dengan gain dibaca dari header aslinya, berjalan per tik
  1 kHz seperti `stabilizer.c`.
- Cek waktu dan cek frekuensi (injeksi multisine di masukan mixer) dibangun di atas loop tertutup
  itu.

**Tech Stack:** Anaconda Python 3.11 (`D:\Anaconda\python.exe`) dengan numpy, scipy, matplotlib,
pytest, dan python-control. KiCad Python hanya untuk `export_pcb.py`. OpenSCAD 2021.01 untuk
`export_geom.py`.

**Spec:** `sim/DESAIN.md` (disetujui 2026-11-29). Baca bersama rencana ini.

## Global Constraints

- **Interpreter:**
  - Semua kode dan tes memakai `D:\Anaconda\python.exe`.
  - Tes dijalankan dari `D:\drone\sim` dengan `D:\Anaconda\python.exe -m pytest tests -q`.
  - Hanya `sim/export_pcb.py` yang memakai `D:\KiCad\bin\python.exe`.
- **Paket tambahan hanya `control`** (python-control), dipasang lewat pip ke Anaconda. Versinya
  dicatat di `sim/ref/esp-drone/SUMBER.md`.
- **File di luar `sim/` tidak diubah**, kecuali README.md dan CLAUDE.md di Task 17. Board, `3d/`,
  dan STL hanya dibaca.
- **Acuan firmware:** ESP-Drone commit `9d5a4f85199ea056f40472b2248e10dcb6988b5c`, target
  `CONFIG_TARGET_ESP32_S2_DRONE_V1_2`, dengan `CONFIG_IDF_TARGET_ESP32S3` ikut didefinisikan.
- **Satuan:**
  - Internal plant memakai SI: m, kg, s, rad, N.
  - Batas firmware memakai satuan firmware: derajat, °/s, g, perintah uint16 0–65535, dan
    kontrol int16.
- **Kerangka acuan** (wajib lewat fungsi di `geom_frames.py`, jangan konversi inline):
  - KiCad: x kanan, y ke bawah gambar (= belakang drone), pusat (100, 100) mm.
  - Model 3D: X kanan, Y depan, Z atas, mm, pusat board (0, 0).
  - Badan (firmware/Crazyflie): x depan, y kiri, z atas.
  - Dunia: z atas.
- **Urutan motor:**
  - M1 depan-kanan (J2), M2 belakang-kanan (J3), M3 belakang-kiri (J4), M4 depan-kiri (J5).
  - Arah putar README: `spin = (+1, -1, +1, -1)`, dengan +1 = CCW dilihat dari atas.
- **Bahasa:** komentar, pesan, dan laporan dalam bahasa Indonesia.
- **Nama modul tidak boleh menabrak modul standar Python** (misalnya `types`, `platform`,
  `inspect`, `signal`). Karena itu dipakai `fw_types.py` dan `filter_lpf2p.py`.
- **Performa:** seluruh `run_checks.py` < 5 menit di PC ini.
- **D:\drone bukan repo git**, jadi tidak ada langkah commit. Setiap task diakhiri dengan
  menjalankan seluruh suite tes.
- **OpenSCAD:** pakai `D:\OpenSCAD\openscad.com`. Kode keluar 1 bisa berarti objek kosong, jadi
  selalu periksa isi file keluaran, bukan kode keluarnya.
- **KiCad:** `pcbnew.LoadBoard` boleh langsung ke `D:\drone\drone_fc.kicad_pcb` karena hanya
  dibaca. Jangan pernah memanggil `SaveBoard`.

## Review Focus

1. **Tanda atau kerangka tertukar** antara KiCad, model, dan badan. Ini bisa membuat kesimpulan
   orientasi IMU salah walaupun semua tes unit hijau. Dipatok oleh `test_real_board_u3_axes`
   (Task 2) dan `test_sign_conventions` (Task 5).
2. **Simulasi yang divergen harus berakhir GAGAL di laporan**, bukan NaN atau exception yang
   menghentikan seluruh run. Dipatok oleh `test_wrong_gain_diverges_cleanly` (Task 11) dan
   `test_check_exception_becomes_gagal` (Task 12).
3. **Angka placeholder tidak boleh tersembunyi.** Laporan selalu memuat tabel "Parameter belum
   pasti". Dipatok oleh `test_report_lists_placeholders` (Task 12).
4. **File data hilang atau OpenSCAD gagal** harus menghasilkan pesan yang menyebut perintah
   perbaikannya. Dipatok oleh `test_missing_pcb_json_message` (Task 12) dan `test_parse_echo_missing`
   (Task 2).
5. **Parser `#define` diam-diam memilih cabang `#ifdef` yang salah.** Laporan mencetak target dan
   gain yang dipakai. Dipatok oleh `test_defines_target_branch` (Task 1) dan
   `test_report_prints_gains` (Task 12).

---

### Task 1: Kerangka proyek, acuan firmware, parser `#define`

**Files:**
- Create: `sim/ref/esp-drone/` (23 file dari scratchpad `espdrone_ref/`) + `sim/ref/esp-drone/SUMBER.md`
- Create: `sim/firmware/__init__.py`, `sim/firmware/defines.py`
- Create: `sim/tests/conftest.py`, `sim/tests/test_defines.py`

**Interfaces:**
- Produces:
  - `REF_DIR: Path` (= `sim/ref/esp-drone`).
  - `read_defines(paths: list[Path], predefined: set[str]) -> dict[str, float | str]`.
  - `load_espdrone_defines(target: str | None = "CONFIG_TARGET_ESP32_S2_DRONE_V1_2") -> dict`.
  - `require(defs: dict, names: list[str]) -> dict[str, float]`: raise `KeyError` yang menyebut
    **semua** nama yang hilang.

- [ ] **Step 1: Siapkan folder dan paket.**
  - Salin 23 file dari
    `<scratchpad>\espdrone_ref\`
    ke `sim/ref/esp-drone/`.
  - Kalau scratchpad sudah terhapus, unduh ulang dari
    `https://raw.githubusercontent.com/espressif/esp-drone/<SHA>/<path>`. Path setiap file ada di
    `tree.json` / `extra.txt`. Path repo yang sama dicatat di `SUMBER.md`.
  - Isi `SUMBER.md`: SHA, path repo setiap file, tanggal unduh, dan catatan bahwa
    `position_controller_pid.c` **tidak** diterjemahkan (mode x/y/z disable).
  - Jalankan `D:\Anaconda\python.exe -m pip install control`, lalu catat versinya di `SUMBER.md`.
  - `conftest.py` menambahkan `sim/` ke `sys.path` dan mendaftarkan marker `slow`.

- [ ] **Step 2: Tulis tes yang gagal (`test_defines.py`).**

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

- [ ] **Step 3: Jalankan.** `D:\Anaconda\python.exe -m pytest tests/test_defines.py -q` → FAIL
  (modul belum ada).

- [ ] **Step 4: Implementasikan `defines.py`.**
  - Praprosesor kecil yang membaca file berurutan dan mendukung:
    - `#define NAMA [nilai]` (tanpa nilai → `""`)
    - `#ifdef`, `#ifndef`, `#if`/`#elif` dengan `defined(X)`, `!`, `&&`, `||`
    - `#else`, `#endif` (bisa bersarang)
    - komentar `//` dan `/* */`
  - `#error` dan `#include` diabaikan.
  - Nilai dievaluasi aman (hanya angka, `+ - * / ( )`, dan referensi macro lain). Sufiks `f`
    dibuang. `true`/`false` → 1.0/0.0. Yang tidak bisa dievaluasi tetap string.
  - Urutan file di `load_espdrone_defines`: `config.h`, `stabilizer_types.h`, `pid.h`,
    `motors.h`, `attitude_pid_controller.c`, `sensors_mpu6050_hm5883L_ms5611.c`, `sensfusion6.c`,
    `estimator_complementary.c`, `power_distribution_stock.c`, `crtp_commander_rpyt.c`,
    `mpu6050.h`.
  - Set `predefined` = `{target, "CONFIG_IDF_TARGET_ESP32S3"}`, atau `{"CONFIG_IDF_TARGET_ESP32S3"}`
    kalau target `None`.

- [ ] **Step 5: Jalankan.** Perintah sama → PASS.

---

### Task 2: Ekspor geometri (kerangka acuan, PCB, OpenSCAD)

**Files:**
- Create: `sim/geom_frames.py`, `sim/export_pcb.py` (KiCad Python), `sim/export_geom.py`
- Create: `sim/firmware/fw_types.py` (hanya `AxisRemap` di task ini)
- Create: `sim/data/pcb_imu.json`, `sim/data/geom.json` (dihasilkan)
- Test: `sim/tests/test_geom.py`

**Interfaces:**
- Produces (`geom_frames.py`):
  - `kicad_to_model(x_mm, y_mm) -> tuple[float, float]` = `(x-100, 100-y)`.
  - `model_to_body(v) -> np.ndarray` = `(Y, -X, Z)`, berlaku untuk titik maupun vektor.
  - `chip_axes_model(pads: dict[str, tuple[float, float]]) -> np.ndarray` (3×3, kolom = sumbu
    X/Y/Z chip di kerangka model).
  - `chip_axes_body(axes_model) -> np.ndarray`.
  - `remap_from_axes(axes_body: np.ndarray) -> AxisRemap`.
- Produces (`fw_types.py`):
  - `@dataclass(frozen=True) class AxisRemap(perm: tuple[int,int,int], sign: tuple[int,int,int])`
    dengan `.apply(v) -> tuple` (`out[i] = sign[i] * v[perm[i]]`).
  - `AxisRemap.FIRMWARE_DEFAULT = AxisRemap((0,1,2), (-1,1,1))`.
  - `all_remaps() -> list[AxisRemap]` (48 buah).
- Produces (`export_geom.py`):
  - `GEOM_KEYS: list[str]` = `["fc_z","fc_top","plate_t","prop_z","prop_d","duct_h","motor_top","motor_len","motor_d","mo","batt","batt_top","batt_bot","batt_y","tray_t","cam_x","cam_y","cam_z","cam_tilt","cam_w","cam_h","cam_d","cam_lens_d","cam_lens_l"]`.
  - `parse_echo(text: str) -> dict`.
  - `export_geom(out=DATA/"geom.json") -> dict`.
  - `load_geom() -> dict`: membuat ulang `geom.json` kalau file itu belum ada.
- Produces (`export_pcb.py`):
  - `sim/data/pcb_imu.json` dengan isi
    `{"U3": {"pos_model_mm": [X, Y], "side": "B"|"F", "pads_model": {"1": [X, Y], ...}}, "U1": {...}, "J1".."J5": {"pad1": [X, Y], "pad2": [X, Y]}}`.
  - `load_pcb()` di `geom_frames.py` membaca file itu. Kalau file tidak ada, `SystemExit` dengan
    pesan yang memuat `D:\KiCad\bin\python.exe sim\export_pcb.py`.
  - `load_pcb()` membaca path dari variabel modul `DATA = Path(__file__).parent / "data"` **saat
    dipanggil**, supaya tes bisa mengganti `DATA`.

- [ ] **Step 1: Tulis tes yang gagal.** Fungsi bantu di file tes
  `qfn24_pads(rot_deg=0, mirror_y=False)` membuat pad QFN-24 4×4 pitch 0.5 standar dilihat dari
  atas: pin 1–6 sisi kiri dari atas ke bawah, 7–12 bawah dari kiri ke kanan, 13–18 kanan dari
  bawah ke atas, 19–24 atas dari kanan ke kiri.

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

def test_real_board_u3_axes():            # memakai data/pcb_imu.json hasil Step 4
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

- [ ] **Step 2: Jalankan.** `D:\Anaconda\python.exe -m pytest tests/test_geom.py -q` → FAIL.

- [ ] **Step 3: Implementasikan `geom_frames.py` dan `fw_types.AxisRemap`.**
  - `chip_axes_model`:
    - Xc = unit(rata-rata pad 13–18 − rata-rata pad 1–6).
    - Yc = unit(rata-rata pad 19–24 − rata-rata pad 7–12).
    - Zc = Xc × Yc (3D).
  - **Konfirmasi arah sumbu dari datasheet MPU-6050** (PS-MPU-6000A, gambar "Orientation of Axes
    of Sensitivity"): titik pin 1 di kiri-atas, +X ke kanan, +Y ke atas. Tulis nomor halaman di
    docstring. Kalau gambarnya berbeda, ubah definisi Xc/Yc **dan** ekspektasi tes, lalu laporkan.

- [ ] **Step 4: Implementasikan `export_pcb.py`, lalu jalankan.**
  - Jalankan dari `D:\drone\sim` dengan `D:\KiCad\bin\python.exe export_pcb.py`.
  - Posisi semua 24 pad U3 diambil dengan `pad.GetPosition()`, dikonversi dengan rumus
    `kicad_to_model`. Rumus itu disalin, karena Python KiCad tidak mengimpor numpy dari Anaconda.
  - Lewati pad bernomor kosong (`""`, pad paste).

- [ ] **Step 5: Implementasikan `export_geom.py`.**
  - Salin `drone.scad`, `fc_pcb.scad`, dan `pcb_data.scad` ke folder sementara.
  - Tambahkan satu baris di akhir salinan: `echo(SIMGEOM=[<GEOM_KEYS berurutan>]);`.
  - Jalankan `openscad.com -o out.echo -D part="none" drone.scad` lewat `subprocess` (argumen
    dalam bentuk list).
  - Parse baris `ECHO: SIMGEOM = [...]`.

- [ ] **Step 6: Jalankan semua tes, termasuk yang lambat.**
  `D:\Anaconda\python.exe -m pytest tests -q -m "slow or not slow"` → PASS.

---

### Task 3: Parameter dan sifat massa

**Files:**
- Create: `sim/params.py`, `sim/mass_props.py`
- Test: `sim/tests/test_mass.py`

**Interfaces:**
- Consumes: `load_geom()`, `load_pcb()`, `model_to_body()` (Task 2).
- Produces (`params.py`):
  - `@dataclass(frozen=True) class Param(value, lo, hi, satuan, sumber, status)`, dengan
    `status ∈ {"ukur","datasheet","model","placeholder"}`.
  - `PARAMS: dict[str, Param]`.
  - `get(name, overrides: dict | None = None) -> float`.
  - `placeholders() -> list[tuple[str, Param]]`.
- Produces (`mass_props.py`):
  - `@dataclass class MassProps(mass_kg: float, com_m: np.ndarray, inertia_kgm2: np.ndarray)`,
    dalam kerangka badan, dengan titik acuan pusat board (0, 0, 0) model.
  - `load_stl(path) -> np.ndarray` (n, 3, 3) mm, ASCII atau biner.
  - `mesh_props(tris, mass_g) -> (com_mm, I_gmm2)`.
  - `box_props(size, center, mass_g, rot=None)`.
  - `cylinder_props(d, h, center, mass_g)`.
  - `point_props(center, mass_g)`.
  - `combine(parts) -> (mass_g, com_mm, I_gmm2)`.
  - `assembled_meshes(geom) -> dict[str, np.ndarray]`: kunci `"frame"`, `"tray"`, dan
    `"cam_mount"`, sudah di posisi rakit dalam mm model.
  - `drone_mass_props(geom, pcb, prm=params.get, with_camera=True) -> MassProps`.
  - `Z_MIN_MODEL_MM = -9.2` (dasar tray).
  - `m_screws` adalah total; dibagi rata ke 4 lubang.

Nilai awal `PARAMS`, dalam format nama: nilai (lo–hi) satuan, status, sumber:

| Nama | Nilai (lo–hi) | Satuan | Status | Sumber |
|---|---|---|---|---|
| `m_frame` | 5.7 (5.5–5.9) | g | model | CLAUDE.md |
| `m_tray` | 1.2 (1.1–1.3) | g | model | |
| `m_cam_mount` | 0.87 (0.8–0.95) | g | model | |
| `m_camera` | 3.6 (3.3–4.0) | g | datasheet | listing BETAFPV H01 |
| `m_battery` | 7.5 (6.5–8.5) | g | placeholder | |
| `m_motor` | 2.1 (1.8–2.8) | g | placeholder | 0716 umum; 0720 ≈ 2.6 |
| `m_prop` | 0.25 (0.2–0.35) | g | placeholder | |
| `m_fc` | 2.6 (2.0–3.5) | g | placeholder | |
| `m_wires` | 0.6 (0.3–1.0) | g | placeholder | |
| `m_screws` | 0.4 (0.2–0.6) | g | placeholder | |
| `kv` | 19000 (15000–23000) | rpm/V | placeholder | listing coreless 0716 |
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
| `r_path` | 0.07 (0.05–0.10) | Ω | placeholder | Q5 + kabel J1 |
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

Penempatan bagian di kerangka model:

| Bagian | Penempatan |
|---|---|
| Frame | `frame.stl` apa adanya |
| Tray | `tray.stl` dicerminkan di z (STL-nya posisi cetak) |
| Dudukan kamera | `cam_mount.stl` + (0, 0, `fc_top`) (STL diekspor dengan `translate([0,0,-fc_top])`) |
| Kamera | Kotak `cam_w × cam_d × cam_h` dalam kerangka lokal `cam_frame()` (translate `[cam_x, cam_y, cam_z]`, rotate `[cam_tilt,0,0]`). Ukuran lokal sesuai modul `fpv_camera()` di `drone.scad`; baca modul itu |
| Baterai | Kotak `batt` di (0, `batt_y`, (`batt_top`+`batt_bot`)/2) |
| Motor | Silinder `motor_d × motor_len` di (±`mo`, ±`mo`, `motor_top` − `motor_len`/2) |
| Prop | Silinder pipih d `prop_d`, h 1, di `prop_z` |
| FC | Pelat 29×29×1 di z = `fc_z` + 0.5 |
| Sekrup | Massa titik di 4 lubang (±12.75, ±12.75), z = `fc_top` |
| Kabel | Massa titik di (0, 0, `fc_z`) |

- [ ] **Step 1: Tulis tes yang gagal.** Fungsi bantu `cube_tris(a)` (12 segitiga kubus 0..a)
  dan konstanta `STL = Path("../3d/stl")` didefinisikan di file tes.

```python
def test_assembled_stl_positions():
    m = assembled_meshes(load_geom())
    assert np.allclose([m["tray"][..., 2].min(), m["tray"][..., 2].max()], [-9.2, 0.0], atol=0.01)
    assert abs(m["cam_mount"][..., 2].min() - 3.8) < 0.01 and abs(m["frame"][..., 2].min()) < 0.01

def test_mesh_props_unit_cube():           # kubus 0..10 mm, 2 g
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

- [ ] **Step 2: Jalankan.** `-m pytest tests/test_mass.py -q` → FAIL.
- [ ] **Step 3: Implementasikan `params.py` dan `mass_props.py`.**
  - `mesh_props` memakai integral tetrahedron bertanda terhadap titik asal, lalu volume dan momen
    dimutlakkan (kalau volume negatif, kalikan semua dengan −1), dan diskalakan ke `mass_g`.
  - Konversi ke `MassProps`: posisi lewat `model_to_body` ke meter. Inersia dirotasi dengan
    matriks yang sama (R·I·Rᵀ) dari g·mm² ke kg·m² (faktor 1e-9).
- [ ] **Step 4: Jalankan.** Semua tes → PASS.

---

### Task 4: Motor, baterai, aerodinamika, angin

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
  - `current(omega, v, p) -> float`: `max(0, (v − ke·ω)/r_total)`. Tidak ada regen, karena ada
    dioda flyback.
  - `domega_dt(omega, v, p) -> float`: `(ke·i − kq·ω² − ke·i0·[ω>0]) / j`, dengan ω ≥ 0.
  - `thrust(omega, p) -> float`.
  - `steady_state(v, p) -> (omega, thrust_N, current_A)`.
  - `voltage_for_omega(omega, p) -> float`.
- Produces (`battery.py`):
  - `OCV_TABLE` (SoC, V) = `[(0,3.00),(0.05,3.45),(0.1,3.68),(0.2,3.74),(0.3,3.77),(0.4,3.79),(0.5,3.82),(0.6,3.87),(0.7,3.92),(0.8,3.98),(0.9,4.06),(1.0,4.20)]`.
  - `@dataclass class Battery(capacity_mah, r_int, r_path, fixed_ocv: float | None = None)` dengan
    metode `.ocv(soc)`, `.terminal_voltage(soc, i_total)` (≥ 0), dan `.dsoc_dt(i_total)` (0 kalau
    `fixed_ocv`).
  - `battery_from(prm=params.get, fixed_ocv=None) -> Battery`.
  - `soc_for_ocv(v) -> float`.
- Produces (`aero.py`):
  - `ground_effect_factor(h_m, r_m) -> float`: `1/(1 − (r/(4h))²)`, dengan h dibatasi ≥ r/2.
  - `rotor_drag(v_air_body, thrust_total, k) -> np.ndarray`.
  - `body_drag(v_air_body, rho, cda_xy, cda_z) -> np.ndarray`.
  - `@dataclass class Gust(t0, duration, amplitude: tuple)`.
  - `@dataclass class Wind(constant=(0,0,0), gusts=(), turb_sigma=0.0, turb_tau=0.5, seed=0)` dengan
    `.velocity(t) -> np.ndarray` (dunia, m/s).

- [ ] **Step 1: Tulis tes yang gagal.**

```python
def test_no_load_speed():
    p = replace(motor_params_from(), kq=0.0, i0=0.0)
    assert abs(steady_state(3.7, p)[0] - 3.7 / p.ke) / (3.7 / p.ke) < 1e-6

def test_steady_state_balance_and_sanity():
    p = motor_params_from(); w, T, i = steady_state(3.7, p)
    assert abs(p.ke * i - p.kq * w**2 - p.ke * p.i0) < 1e-9
    assert 3.0 < T / 9.81 * 1000 < 30.0 and 0.2 < i < 3.0           # gram, A: sekadar masuk akal

def test_voltage_for_omega_inverts():
    p = motor_params_from(); w = steady_state(3.0, p)[0]; assert abs(voltage_for_omega(w, p) - 3.0) < 1e-6

def test_motor_time_constant_range():         # 0→3.7 V, 63% kecepatan akhir
    p = motor_params_from(); t63 = simulate_step_t63(p, 3.7)   # bantu di file tes, Euler 0.1 ms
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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan ketiga modul.** Turbulensi memakai noise orde-1 terfilter dengan
  τ = `turb_tau`, dibangkitkan pada grid 1 ms dari `numpy.random.default_rng(seed)` sepanjang 120 s
  saat konstruksi, lalu diinterpolasi.
- [ ] **Step 4: Jalankan.** → PASS. Cetak dorong maksimum per motor (gram) pada 3.7 V dan 4.2 V
  dengan placeholder, lalu catat di `SUMBER.md` sebagai catatan placeholder.

---

### Task 5: Plant benda kaku

**Files:**
- Create: `sim/physics.py`
- Test: `sim/tests/test_physics.py`

**Interfaces:**
- Consumes: `MassProps`, `MotorParams`, `Battery`, `Wind`, fungsi aero, `ground_effect_factor`,
  `model_to_body`, `load_geom`.
- Produces:
  - `@dataclass class MotorLayout(pos_body_m: np.ndarray (4,3), spin: tuple[int,int,int,int])`.
  - `layout_from(geom, spin=(+1,-1,+1,-1)) -> MotorLayout`: titik dorong M1..M4 di `prop_z`.
  - `@dataclass class PlantConfig(mp: MassProps, motors: list[MotorParams], layout: MotorLayout, battery: Battery, aero: dict, wind: Wind, z_min_m: float, prop_r_m: float)`.
    `aero` berisi `k_rotor_drag`, `cda_xy`, `cda_z`, dan `rho`.
  - Indeks state: `POS=0:3` (titik berat, dunia), `VEL=3:6`, `QUAT=6:10` (w, x, y, z;
    badan→dunia), `OMEGA=10:13` (badan, rad/s), `MOT=13:17` (rad/s), `SOC=17`, dengan `NX=18`.
  - `@dataclass class StepInfo(thrust: np.ndarray, current: np.ndarray, v_bus: float, acc_world: np.ndarray, omega_dot: np.ndarray, on_ground: bool)`.
  - `class Plant`:
    - `__init__(cfg)`, disimpan sebagai `.cfg`
    - `rest_height() -> float`: tinggi titik berat saat diam di tanah.
    - `initial_state(pos=(0,0,0), soc=1.0, motor_omega=None) -> np.ndarray`
    - `step(t, x, duty: np.ndarray, dt=1e-3) -> tuple[np.ndarray, StepInfo]`
    - `apply_impulse(x, d_omega_body_dps) -> np.ndarray`

- [ ] **Step 1: Tulis tes yang gagal.** Fixture di file tes:
  - `plant` = `Plant(PlantConfig(...))` dengan:
    - `MassProps(0.030, np.zeros(3), np.diag([1.5e-5, 1.5e-5, 2.8e-5]))`
    - `[motor_params_from()]*4`
    - `layout_from(load_geom())`
    - `Battery(300, 0.0, 0.0, fixed_ocv=3.7)`
    - `aero` semua nol kecuali `rho = 1.2`
    - `Wind()`, `z_min_m = -0.0092`, `prop_r_m = 0.0155`
  - `x_hover` = `plant.initial_state(pos=(0, 0, 1.0), motor_omega=[w_h]*4)`, dengan
    `w_h = sqrt(m·g/4/kt)`.
  - `duty_hover` = `np.full(4, voltage_for_omega(w_h, p)/3.7)`.

```python
def test_hover_equilibrium():          # duty dari voltage_for_omega(sqrt(m g/4/kt))
    x, info = plant.step(0.0, x_hover, duty_hover)
    assert np.linalg.norm(info.acc_world) < 1e-3 and np.linalg.norm(info.omega_dot) < 1e-3

def test_freefall():
    x0 = plant.initial_state(pos=(0, 0, 1.0)); _, info = plant.step(0.0, x0, np.zeros(4))
    assert abs(info.acc_world[2] + 9.81) < 1e-6

def test_sign_conventions():
    d = duty_hover.copy(); d[[2, 3]] += 0.05            # M3+M4 kiri lebih kuat
    assert plant.step(0, x_hover, d)[1].omega_dot[0] > 0
    d = duty_hover.copy(); d[[0, 3]] += 0.05            # M1+M4 depan lebih kuat -> hidung naik
    assert plant.step(0, x_hover, d)[1].omega_dot[1] < 0
    d = duty_hover.copy(); d[[1, 3]] += 0.05            # M2+M4 (CW) lebih cepat -> yaw CCW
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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan `physics.py`.**
  - **Integrasi:** RK4 dengan dt 1 ms. `v_bus` dihitung dari `battery.terminal_voltage(soc, I_total)`
    memakai arus langkah sebelumnya. Tegangan tiap motor = `duty_i · v_bus`.
  - **Gaya:**
    - Dorong = kt·ω²·`ground_effect_factor(h_prop)` sepanjang +z badan.
    - Drag rotor dan drag badan dihitung dari kecepatan udara (kecepatan − angin), bekerja di titik
      berat.
  - **Torsi:**
    - Σ (r_i − com) × T_i ẑ.
    - Reaksi motor −spin_i·ke·i_i ẑ.
    - Giroskopik −ω × (Σ spin_i·j·ω_i ẑ).
  - **Tanah:** kalau z ≤ `rest_height()` dan percepatan vertikal ≤ 0, tahan z, nolkan kecepatan
    dan ω, dan pertahankan sikap.
  - Kuaternion dinormalisasi setiap langkah.
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 6: Trim hover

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

- [ ] **Step 1: Tulis tes yang gagal.** Fixture di file tes:
  - `cfg_sym` = `PlantConfig` fixture Task 5, dengan `Battery(300, 0.15, 0.07)`.
  - `cfg_fwd` = sama, tetapi `com_m = (0.002, 0, 0)`.
  - `cfg_heavy_200g` = sama, tetapi massa 0.2 kg.
  - `tr_any` = `hover_trim(cfg_sym, 3.7)`.

```python
def test_trim_symmetric():
    tr = hover_trim(cfg_sym, 3.7); assert np.allclose(tr.thrust_n, cfg_sym.mp.mass_kg * 9.81 / 4) and tr.feasible

def test_trim_com_forward():                 # titik berat digeser +x badan 2 mm
    tr = hover_trim(cfg_fwd, 3.7)
    assert tr.thrust_n[[0, 3]].min() > tr.thrust_n[[1, 2]].max()
    assert abs(tr.thrust_n.sum() - cfg_fwd.mp.mass_kg * 9.81) < 1e-9

def test_trim_infeasible_when_heavy():
    assert not hover_trim(cfg_heavy_200g, 3.7).feasible

def test_flight_time_formula():
    assert abs(flight_time_min(cfg_sym, replace(tr_any, i_total=2.85), {"capacity_mah": 300, "usable_fraction": 0.8, "i_elec": 0.15}.get) - 4.8) < 1e-9
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan.**
  - Sistem linear 4×4 dalam T_i:
    - ΣT = m·g.
    - Σ(r_i − com)_y·T_i = 0 dan Σ(r_i − com)_x·T_i = 0.
    - Σ spin_i·(kq/kt)·T_i = 0. Suku gesek i0 saling meniadakan karena spin 2:2.
  - ω = √(T/kt) dan v = `voltage_for_omega`.
  - Iterasi `v_bus = ocv − I_tot·(r_int + r_path)` sebanyak 20 kali.
  - `duty = v/v_bus` dan `feasible = all(duty ≤ 1)`.
  - `max_thrust`: semua duty = 1, iterasi `v_bus` yang sama.
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 7: Firmware I — lpf2p, PID, pengendali sikap

**Files:**
- Create: `sim/firmware/filter_lpf2p.py`, `sim/firmware/pid.py`, `sim/firmware/attitude_pid_controller.py`
- Test: `sim/tests/test_fw_pid.py`

**Interfaces:**
- Consumes: `load_espdrone_defines`, `require`.
- Produces:
  - `class Lpf2p(sample_freq, cutoff_freq)` dengan atribut `b0, b1, b2, a1, a2`, `.apply(x) -> float`,
    dan `.reset(v=0.0)`.
  - `class PidObject`: field struct C dalam snake_case, yaitu `error`, `prev_error`, `integ`,
    `deriv`, `desired`, `kp`, `ki`, `kd`, `i_limit`, `output_limit`, `dt`, `enable_d_filter`,
    `d_filter`, `out_p`, `out_i`, `out_d`.
  - `pid_init(pid, desired, kp, ki, kd, dt, sampling_rate, cutoff_freq, enable_d_filter)`.
  - `pid_update(pid, measured, update_error) -> float`.
  - `pid_set_desired`, `pid_set_error`, `pid_set_integral_limit`, `pid_reset`.
  - `saturate_signed_int16(x) -> int`.
  - `class AttitudeController(defs, update_dt)` dengan atribut `pid_roll_rate`,
    `pid_pitch_rate`, `pid_yaw_rate`, `pid_roll`, `pid_pitch`, dan `pid_yaw` (`PidObject`), serta
    metode:
    - `.correct_rate_pid(rr, pr, yr, rr_d, pr_d, yr_d)`
    - `.correct_attitude_pid(r, p, y, r_d, p_d, y_d) -> tuple[float, float, float]`
    - `.get_actuator_output() -> tuple[int, int, int]`
    - `.reset_roll_attitude()`, `.reset_pitch_attitude()`, `.reset_all()`

Setiap fungsi diberi docstring yang merujuk file C dan nomor barisnya.

- [ ] **Step 1: Tulis tes yang gagal.**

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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Terjemahkan baris per baris** dari `filter.c`, `pid.c`, dan
  `attitude_pid_controller.c`. Gain diambil dari `require(defs, [...])`. Integral limit sesuai
  `PID_*_INTEGRATION_LIMIT`, dan filter D mengikuti `*_LPF_ENABLE`. Konversi int16 C (`(int16_t)in`)
  memotong ke arah nol.
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 8: Firmware II — tipe data, commander, controller_pid, mixer, motor

**Files:**
- Modify: `sim/firmware/fw_types.py`
- Create: `sim/firmware/commander_rpyt.py`, `sim/firmware/controller_pid.py`, `sim/firmware/power_distribution.py`, `sim/firmware/motors.py`
- Test: `sim/tests/test_fw_control.py`

**Interfaces:**
- Produces (`fw_types.py`):
  - `Axis3(x, y, z)`.
  - `Attitude(roll, pitch, yaw)`.
  - `Mode(x, y, z, roll, pitch, yaw)`, dengan nilai `"disable"|"abs"|"velocity"`.
  - `Setpoint(attitude, attitude_rate, thrust: float, mode: Mode)`.
  - `SensorData(gyro: Axis3 (°/s), acc: Axis3 (g))`.
  - `State(attitude: Attitude)`.
  - `Control(roll: int, pitch: int, yaw: int, thrust: float)`.
- Produces (modul):
  - `class CommanderRpyt(defs, rate_mode_rp: bool=False)` dengan
    `.decode(roll_deg, pitch_deg, yaw_rate_dps, thrust_raw: int) -> Setpoint`. Terjemahkan
    `crtpCommanderRpytDecodeSetpoint` beserta kunci thrust-nya. Kalau `rate_mode_rp`, roll/pitch
    memakai mode velocity (setara `stabilizationModeRoll/Pitch = RATE`).
  - `class ControllerPid(defs)` dengan atribut `.att: AttitudeController` dan
    `.step(control: Control, setpoint, sensors, state, tick: int) -> None`.
    Mengubah `control` seperti C, termasuk `control.yaw = -yaw`, `-gyro.y` untuk pitch rate, reset
    saat thrust 0, dan tanpa tilt compensation (`tiltCompensationEnabled=false`).
  - `power_distribution(control, idle_thrust=0) -> tuple[int, int, int, int]`.
  - `ratio_to_duty(ithrust: int, v_bat: float, bat_comp: bool) -> float`: duty LEDC 8 bit,
    `(ratio >> 8)/256`.

- [ ] **Step 1: Tulis tes yang gagal.** Bantu di file tes:
  - `sp_rate(yaw, thrust)`: roll/pitch `abs` di 0°, yaw `velocity` dengan
    `attitude_rate.yaw = yaw`, x/y/z `disable`.
  - `sp_rate_rp(thrust)`: roll/pitch/yaw semua `velocity` dengan laju 0.

```python
def test_commander_lock_and_limits():
    c = CommanderRpyt(defs)
    assert c.decode(0, 0, 0, 30000).thrust == 0            # terkunci sampai ada paket thrust 0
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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Terjemahkan** dari `crtp_commander_rpyt.c`, `controller_pid.c`,
  `power_distribution_stock.c` (`QUAD_FORMATION_X`), dan `motors.c` (bagian
  `ENABLE_THRUST_BAT_COMPENSATED` dan `motorsConv16ToBits`).
  - `positionController` tidak diterjemahkan. Di mode disable, `actuatorThrust = setpoint.thrust`.
  - Catat asumsi ini di docstring.
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 9: Firmware III — pemrosesan sensor, sensfusion6, estimator

**Files:**
- Create: `sim/firmware/sensors_proc.py`, `sim/firmware/sensfusion6.py`, `sim/firmware/estimator_complementary.py`
- Test: `sim/tests/test_fw_sensors.py`

**Interfaces:**
- Produces:
  - `class SensorsProcessor(defs, remap: AxisRemap = AxisRemap.FIRMWARE_DEFAULT)` dengan
    `.feed(gyro_raw: tuple[int,int,int], acc_raw: tuple[int,int,int]) -> SensorData | None`.
    Hasilnya `None` sampai bias ditemukan (buffer 1024 + cek varians seperti C), lalu `accScale`,
    remap, skala, dan lpf2p.
    - Remap menggantikan negasi tetap x di C dan diterapkan pada `(raw − bias)` (gyro) atau `raw`
      (acc).
    - `FIRMWARE_DEFAULT` mereproduksi C.
  - `class Sensfusion6(defs)` dengan metode:
    - `.update_q(gx, gy, gz, ax, ay, az, dt)` (°/s, g)
    - `.get_euler_rpy() -> tuple`: roll = atan2(gy, gz), pitch = asin(gx), dan yaw seperti C, dalam
      derajat.
    - `.get_inv_thrust_compensation_for_tilt()`
    - `.get_acc_z_without_gravity(ax, ay, az)`
  - `euler_from_quat(q_body_to_world) -> tuple[float, float, float]`: rumus yang **sama** dengan
    `get_euler_rpy`, dipakai juga untuk sikap sebenarnya di simulator.
  - `class EstimatorComplementary(defs)` dengan `.step(state: State, sensors: SensorData, tick: int) -> None`.
    Update berjalan setiap `tick % (RATE_MAIN_LOOP/250) == 0`, dan menghitung `update_count`.

- [ ] **Step 1: Tulis tes yang gagal.**

```python
def test_bias_then_data():
    sp = SensorsProcessor(defs); outs = [sp.feed((0, 0, 0), (0, 0, 2048)) for _ in range(1023)]
    assert all(o is None for o in outs)
    outs = [sp.feed((0, 0, 0), (0, 0, 2048)) for _ in range(600)]; assert outs[-1] is not None

def test_default_remap_negates_x_and_custom_remap():
    sp = calibrated(SensorsProcessor(defs))                       # bantu: 1500 sampel diam
    for _ in range(300): d = sp.feed((164, 0, 0), (0, 0, 2048))
    assert abs(d.gyro.x + 164 * 4000 / 65536) < 0.05 and abs(d.acc.z - 1.0) < 0.01
    sp = calibrated(SensorsProcessor(defs, AxisRemap((1, 0, 2), (-1, -1, -1))), acc=(0, 0, -2048))
    for _ in range(300): d = sp.feed((0, 164, 0), (0, 0, -2048))
    assert abs(d.gyro.x + 164 * 4000 / 65536) < 0.05 and abs(d.acc.z - 1.0) < 0.01

def test_sensfusion_converges_roll_pitch_and_integrates_yaw():
    for acc, idx, want in [((0, 0.5, 0.8660254), 0, 30.0), ((0.5, 0, 0.8660254), 1, 30.0)]:
        f = Sensfusion6(defs)
        for _ in range(5000): f.update_q(0, 0, 0, *acc, 1 / 250)   # tau Mahony ~2.5 s, jadi 20 s
        assert abs(f.get_euler_rpy()[idx] - want) < 0.5
    f = Sensfusion6(defs)
    for _ in range(250): f.update_q(0, 0, 90, 0, 0, 1, 1 / 250)
    assert abs(f.get_euler_rpy()[2] - 90) < 1.0

def test_estimator_rate():
    e, s = EstimatorComplementary(defs), State()
    for k in range(1, 101): e.step(s, SensorData(acc=Axis3(0, 0, 1)), k)
    assert e.update_count == 25
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Terjemahkan** dari `sensors_mpu6050_hm5883L_ms5611.c` (langkah 2.1–2.5:
  pencarian bias, `processAccScale`, konversi, lpf2p), `sensfusion6.c` (cabang Mahony), dan
  `estimator_complementary.c`. Konstanta diambil dari `defs`, termasuk
  `MPU6050_DEG_PER_LSB_2000` dan `MPU6050_G_PER_LSB_16` dari `mpu6050.h`.
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 10: Firmware IV — loop stabilizer

**Files:**
- Create: `sim/firmware/stabilizer.py`
- Test: `sim/tests/test_fw_stabilizer.py`

**Interfaces:**
- Consumes: semua modul firmware dari Task 7–9.
- Produces:
  - `@dataclass class FirmwareConfig(target="CONFIG_TARGET_ESP32_S2_DRONE_V1_2", remap=AxisRemap.FIRMWARE_DEFAULT, bat_comp=False, rate_mode_rp=False, gain_scale: dict[str, float] = {})`.
    `gain_scale` memetakan prefiks ke faktor. Contohnya `{"PID_ROLL_RATE": 2.0}` mengalikan
    `PID_ROLL_RATE_KP/_KI/_KD`.
  - `@dataclass class TickOut(duty: np.ndarray, ratio: tuple[int,int,int,int], control: Control, control_applied: tuple[float,float,float], state: State, sensors: SensorData | None)`.
  - `class Firmware(cfg: FirmwareConfig)` dengan metode:
    - `.defs`
    - `.tick(gyro_raw, acc_raw, v_bat: float, cmd: tuple[float, float, float, int], inject=(0.0, 0.0, 0.0)) -> TickOut`

  `tick` dimulai dari 1 seperti `stabilizer.c`, lalu menjalankan sensor → estimator → controller →
  (control + inject) → mixer → motor. Sebelum sensor terkalibrasi, duty = 0.

- [ ] **Step 1: Tulis tes yang gagal.**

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
    fw = calibrated_unlocked(Firmware(FirmwareConfig()))            # bantu
    out = fw.tick((0, 0, 0), (0, 0, 2048), 3.7, (0, 0, 0, 30000), inject=(2000, 0, 0))
    assert out.duty[2] > out.duty[0]                                 # +roll: M3/M4 naik
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan.** Urutannya mengikuti `stabilizerTask` di `stabilizer.c`.
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 11: Model IMU dan simulator loop tertutup

**Files:**
- Create: `sim/sensors.py`, `sim/simulate.py`
- Test: `sim/tests/test_simulate.py`

**Interfaces:**
- Consumes: `Plant`, `PlantConfig`, `hover_trim`, `Firmware`, `FirmwareConfig`,
  `euler_from_quat`, `load_geom`, `load_pcb`, `chip_axes_model`, `chip_axes_body`,
  `remap_from_axes`, `drone_mass_props`, `motor_params_from`, `battery_from`, `params.get`.
- Produces (`sensors.py`):
  - `class Mpu6050Model(axes_body: np.ndarray, pos_body_m: np.ndarray, prm=params.get, noise=True, seed=0, vibration_g=0.0)`
    dengan `.sample(x, info: StepInfo, com_m) -> tuple[tuple[int,int,int], tuple[int,int,int]]`.
  - Model ini menghitung:
    - Gaya spesifik di U3: `Rᵀ(a_dunia + g ẑ) + ω̇ × r + ω × (ω × r)`, dengan r = posisi U3 − com.
    - Rotasi ke kerangka chip.
    - LSB: 16.4 LSB/(°/s) dan 2048 LSB/g.
    - DLPF 42 Hz (Butterworth orde 2 pada 1 kHz).
    - Noise `density·√(1.57·42)`, bias gyro tetap `gyro_bias` dengan arah acak (seed).
    - Getaran (sinus di frekuensi putaran rata-rata motor).
    - Kuantisasi dan clamp int16.
- Produces (`simulate.py`):
  - `@dataclass class Scenario(name, duration_s, cmd: Callable[[float, dict], tuple[float, float, float, int | None]], alt_ref_m=0.5, wind=Wind(), impulses: tuple = (), inject: Callable[[float], tuple] | None = None, start_in_air=True)`.
    `cmd` mengembalikan `thrust None` untuk memakai pembantu ketinggian. `impulses` berisi
    `(t, (dp, dq, dr) °/s)`.
  - `@dataclass class SimConfig(with_camera=True, v_ocv: float | None = 3.8, start_soc=1.0, motor_scale=(1, 1, 1, 1), param_overrides: dict = {}, fw: FirmwareConfig | None = None, spin=(+1, -1, +1, -1), extra_delay_ms=0.0, noise=True, seed=0, vibration_g=0.0, thrust_scale=1.0, inertia_scale=1.0, j_scale=1.0)`.
    `fw=None` berarti memakai remap analitik dari PCB. `v_ocv=None` berarti memakai baterai dengan
    SoC yang berkurang.
  - `@dataclass class SimResult(t, pos, vel, euler_true, euler_est, omega_dps, duty, thrust, current, v_bus, control, control_applied, diverged: bool, reason: str, trim: Trim)`.
    Semua deret berupa `np.ndarray`, dan sudut dalam derajat dengan konvensi firmware.
  - `class AltHelper(hover_thrust_raw: int, kp=20000.0, kd=8000.0)` dengan
    `.thrust(z_ref, z, vz) -> int` (clamp 0–60000). Kelas ini **alat uji, bukan firmware**, dan
    harus diberi label begitu.
  - `analytic_remap() -> AxisRemap`.
  - `build(cfg: SimConfig) -> tuple[Plant, Firmware, Mpu6050Model, Trim]`.
  - `run(scenario: Scenario, cfg: SimConfig) -> SimResult`.

Urutan `run`:
1. Prarol 1.5 s: firmware disuapi sampel diam dari pose awal (drone "dipegang"), dengan
   perintah thrust 0 untuk membuka kunci.
2. Lepas di `alt_ref_m` dengan ω motor = trim.
3. Loop 1 kHz.
4. Delay tambahan = antrean `round(extra_delay_ms)` tik antara firmware dan plant.
5. Berhenti dengan `diverged=True` kalau ada nilai non-finite, |roll| atau |pitch| > 120°,
   |ω| > 3000 °/s, atau |pos| > 50 m.

- [ ] **Step 1: Tulis tes yang gagal.**

Bantu `still_info(plant)` di file tes = `StepInfo` dengan `acc_world` dan `omega_dot` nol, dan
`on_ground=False`.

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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan `sensors.py` dan `simulate.py`.**
  - Posisi U3 di model = (`pos_model_mm`, `fc_z` − `mpu_thick_mm`/2) untuk sisi B, lalu dikonversi
    lewat `model_to_body`.
  - Kalau `test_runtime_budget` gagal, profil dulu, lalu ganti operasi numpy vektor kecil di
    `Plant.step` dengan `math` skalar.
- [ ] **Step 4: Jalankan.** → PASS. Kalau `test_hover_stable_analytic_remap` gagal, cari bug di
  terjemahan atau plant **sebelum** lanjut. Analisis tanda di DESAIN.md bagian 8 menunjukkan
  kombinasi ini seharusnya stabil.

---

### Task 12: Kerangka cek, laporan, dan cek statis

**Files:**
- Create: `sim/config_cek.py`, `sim/checks.py`, `sim/report.py`, `sim/run_checks.py`, `sim/metrics.py`
- Test: `sim/tests/test_checks_static.py`, `sim/tests/test_metrics.py`

**Interfaces:**
- Consumes: semua modul sebelumnya.
- Produces:
  - `config_cek.py`: konstanta di bawah ini, persis.
  - `@dataclass class CheckResult(nama: str, status: str ("OK"|"GAGAL"|"INFO"), ringkasan: str, angka: dict[str, float], grafik: list[Path], catatan: list[str])`.
  - `class Ctx(out_dir: Path, fast: bool = False)`, dengan cache `.geom`, `.pcb`, `.defs`, dan
    `.base_cfg`, plus `.run(scenario, cfg) -> SimResult` (memoized berdasarkan nama + cfg).
  - `CHECKS: dict[str, Callable[[Ctx], CheckResult]]`: urutan pendaftaran = urutan laporan.
  - `run_one(name, ctx) -> CheckResult`: menangkap exception menjadi GAGAL, dengan traceback di
    `catatan`.
  - `write_report(results, ctx) -> Path` (`sim/hasil/laporan.md`).
  - CLI `run_checks.py [nama ...] [--cepat]`.
  - `metrics.py`:
    - `overshoot(t, y, t0, target) -> float` (pecahan)
    - `settling_time(t, y, t0, target, band) -> float` (∞ kalau tidak menetap)
    - `recovery_time(t, roll, pitch, t0, tol_deg) -> float`
    - `saturation_time(t, duty, t0) -> float` (duty == 0 atau ≥ 255/256)
    - `decay_ratio(t, y, t0, dt) -> float`

Isi `config_cek.py`:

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

Cek di task ini:
- **`check_massa`** (INFO): massa, titik berat relatif ke pusat motor (mm, badan), dan diagonal
  inersia, dengan dan tanpa kamera.
- **`check_hover`**: `duty_hover_3v7`, `tw_3v7`, `tw_3v5`, `arus_hover_A`, dan
  `waktu_terbang_min`, dengan dan tanpa kamera. Status GAGAL kalau konfigurasi dengan kamera
  melewati ambang.
- **`check_beban_motor`**: `(T_maks − T_rata)/T_rata` ≤ `BEBAN_MOTOR_MAKS`, dari `hover_trim`
  di 3.7 V. Angka tambahan: `duty_motor_terberat` dan `sisa_kendali = 1 − duty_motor_terberat`.

Laporan memuat:
- Tabel ringkasan.
- Bagian per cek.
- Tabel **"Parameter belum pasti"** dari `placeholders()`, beserta apakah `motor_fit.json`
  dipakai. Format baris: ``| `nama` | nilai | lo–hi | satuan | sumber |``.
- Baris target firmware, commit, dan gain PID yang dipakai. Setiap gain dicetak dengan format
  `NAMA = {nilai:g}`, misalnya `PID_ROLL_RATE_KP = 190`.

- [ ] **Step 1: Tulis tes yang gagal.**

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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan.**
  - Grafik dibuat dengan matplotlib backend `Agg`, berupa PNG di `ctx.out_dir`.
  - `--cepat` (`ctx.fast`) memperpendek durasi skenario menjadi setengahnya. Mode ini hanya untuk
    tes; laporan resmi tanpa `--cepat`.
  - Ringkasan konsol: satu baris per cek dengan format `[OK   ] check_hover  duty 0.43, T/W 2.3 ...`.
- [ ] **Step 4: Jalankan.** → PASS, lalu jalankan
  `D:\Anaconda\python.exe run_checks.py massa hover beban_motor` dan buka `hasil/laporan.md`.

---

### Task 13: Cek arah dan orientasi IMU

**Files:**
- Modify: `sim/checks.py`
- Test: `sim/tests/test_checks_arah.py`

**Interfaces:**
- Consumes: `run`, `Scenario`, `SimConfig`, `FirmwareConfig`, `analytic_remap`, `all_remaps`,
  `decay_ratio`.
- Produces:
  - `remap_to_c(remap: AxisRemap) -> list[str]`: 6 baris C pengganti untuk langkah 2.4 di
    `sensors_mpu6050_hm5883L_ms5611.c`.
  - Cek `check_arah` dan `check_imu_orientasi`.

Isi cek:
- **`check_arah`:**
  - Untuk roll, pitch, dan yaw: impuls +100 °/s, lalu `decay_ratio` setelah 0.3 s harus < 0.2.
  - Langkah yaw rate +90 °/s selama 1 s dengan `spin` README harus stabil.
  - Kalau gagal tetapi `spin` dibalik `(-1, +1, -1, +1)` stabil, status GAGAL dengan catatan
    "arah prop README terbalik", diikuti arah yang benar per motor.
  - Kalau keduanya gagal, GAGAL "rantai yaw tidak stabil".
- **`check_imu_orientasi`:**
  - Jalankan hover 2 s dengan remap analitik dan dengan `FIRMWARE_DEFAULT`.
  - Status OK kalau remap analitik stabil.
  - Catatan berisi hasil remap bawaan (diharapkan divergen) dan keluaran `remap_to_c(analitik)`.
  - Kalau remap analitik gagal, coba ke-48 remap dan daftar yang stabil (GAGAL).

- [ ] **Step 1: Tulis tes yang gagal.**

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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan kedua cek dan `remap_to_c`.**
- [ ] **Step 4: Jalankan** dengan `-m "slow or not slow"` → PASS. Jalankan juga
  `run_checks.py arah imu_orientasi` dan catat hasilnya. **Hasil ini penting untuk firmware
  (TODO 10)**, jadi laporkan ke pengguna.

---

### Task 14: Respons frekuensi dan margin

**Files:**
- Create: `sim/linear.py`
- Modify: `sim/checks.py` (`check_margin`)
- Test: `sim/tests/test_linear.py`

**Interfaces:**
- Consumes: `run`, `Scenario`, `SimConfig`, dan `control` (python-control).
- **Cara linearisasi (DESAIN 8.5):** respons frekuensi loop terbuka diukur dari model lengkap
  dengan injeksi multisine kecil di masukan mixer. Teknik ini memakai simulasi tak-linear yang
  sama, tanpa perlu vektor state firmware. Verifikasinya ada dua:
  - Uji pada sistem linear yang diketahui (di bawah).
  - Perbandingan GM dengan skala gain divergen di `check_sapuan_gain` (Task 16).
- Produces:
  - `multisine(freqs_hz, amp, seed=0) -> Callable[[float], float]` (fase Schroeder).
  - `estimate_loop(u_plant: np.ndarray, c: np.ndarray, fs: float, freqs_hz) -> np.ndarray`
    (kompleks): L = −C/U lewat DFT satu-bin per frekuensi.
  - `loop_frd(cfg: SimConfig, axis: str, mode: str, duration_s=8.0, settle_s=1.0) -> control.FrequencyResponseData`.
    `axis` ∈ roll/pitch/yaw, dan `mode` ∈ `"sudut"`/`"rate"`. Mode rate memakai
    `FirmwareConfig.rate_mode_rp=True`.
  - `margins(frd) -> dict` dengan kunci `gm_db`, `pm_deg`, `wc_hz`, `w180_hz`, dari
    `control.stability_margins`.

Ketentuan:
- Frekuensi default: 24 titik log 0.5–150 Hz, dibulatkan ke kelipatan 1/(duration − settle).
- Amplitudo injeksi: 400 (satuan kontrol int16) per sumbu.
- Injeksi lewat `Scenario.inject`. U = `control_applied`, C = `control` sebelum injeksi.
- `check_margin`: roll/pitch untuk mode sudut dan rate, yaw untuk mode rate. GAGAL kalau ada
  `pm_deg < PM_MIN_DEG` atau `gm_db < GM_MIN_DB`. Grafik Bode per sumbu.

- [ ] **Step 1: Tulis tes yang gagal.**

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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan `linear.py` dan `check_margin`.**
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 15: Cek waktu (langkah, hembusan, benturan, motor lemah, baterai)

**Files:**
- Modify: `sim/checks.py`
- Test: `sim/tests/test_checks_time.py`

**Interfaces:**
- Consumes: `run`, `Scenario`, `SimConfig`, `Wind`, `Gust`, `metrics.*`, `loop_frd`, `margins`,
  `hover_trim`, `config_cek.*`.
- Produces: cek `check_langkah`, `check_hembusan`, `check_benturan`, `check_motor_lemah`, dan
  `check_baterai`, didaftarkan berurutan setelah `check_margin`.

Isi cek, dengan semua ambang dari `config_cek`:
- **`check_langkah`:**
  - Langkah sudut 20° pada t = 1 s untuk roll dan pitch (terpisah), dan langkah yaw rate 180 °/s.
  - Lulus kalau `overshoot ≤ OVERSHOOT_MAKS`, `settling_time(band = PITA_MENETAP·langkah) ≤ MENETAP_MAKS_S`,
    dan `saturation_time ≤ SATURASI_MAKS_S`.
- **`check_hembusan`:** `Gust(1.0, 0.5, (3, 0, 0))` dan `(0, 3, 0)` di kerangka dunia. Lulus kalau
  kemiringan maks ≤ 30° dan `recovery_time ≤ PULIH_HEMBUSAN_S`.
- **`check_benturan`:** impuls `(500, 0, 0)` dan `(0, 500, 0)` °/s pada t = 1 s. Lulus kalau tidak
  divergen, kemiringan < 90°, dan `recovery_time ≤ PULIH_BENTURAN_S`.
- **`check_motor_lemah`:** `motor_scale` bergiliran 0.9 di M1..M4, hover 4 s.
  - Galat tunak = rata-rata |roll|, |pitch| selama 1 s terakhir, harus ≤ 2°.
  - |yaw rate| rata-rata 1 s terakhir harus ≤ 5 °/s.
- **`check_baterai`:** untuk setiap `BATERAI_V`, dengan `bat_comp` False dan True:
  - Trim duty, margin roll mode sudut, dan langkah roll 20°.
  - GAGAL kalau ada kombinasi yang divergen atau `pm_deg < PM_MIN_DEG`.
  - Tabel duty hover vs tegangan.

- [ ] **Step 1: Tulis tes yang gagal.**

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

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan kelima cek.**
- [ ] **Step 4: Jalankan** dengan `-m "slow or not slow"` → PASS.

---

### Task 16: Kepekaan, sapuan gain, getaran, lepas landas, kalibrasi motor

**Files:**
- Modify: `sim/checks.py`, `sim/params.py`
- Create: `sim/fit_motor.py`, `sim/data/contoh_ukur_motor.csv`
- Test: `sim/tests/test_checks_extra.py`, `sim/tests/test_fit_motor.py`

**Interfaces:**
- Consumes: `loop_frd`, `margins`, `run`, `hover_trim`, `max_thrust`, `motor_params_from`,
  `steady_state`, dan `scipy.optimize.least_squares`.
- Produces:
  - `check_kepekaan` (INFO): untuk setiap kunci dan nilai di `KEPEKAAN`, catat `pm_deg`/`gm_db`
    roll mode sudut dan T/W 3.7 V. Baris yang di bawah ambang ditandai "GAGAL" di tabel.
  - `check_sapuan_gain` (INFO): untuk setiap `SKALA_GAIN`, semua prefiks `PID_ROLL`, `PID_PITCH`,
    `PID_ROLL_RATE`, dan `PID_PITCH_RATE` diskalakan. Catat margin dan hasil hover 3 s dengan
    impuls 100 °/s (stabil/divergen). Bandingkan skala divergen pertama dengan
    `10^(gm_db/20)` dari skala 1.0.
  - `check_getaran` (INFO): `vibration_g` ∈ {0, 0.5, 1.0}, lalu deviasi standar duty motor selama
    hover.
  - `check_lepas_landas` (INFO): `start_in_air=False`, naik ke 0.5 m. Catat duty saat 2 cm vs
    0.5 m (efek tanah).
  - `fit_motor.py`:
    - `fit(csv_path) -> dict`, dengan bentuk `{"params": {...}, "rms_gram": float, "n": int}`.
    - Tanpa kolom `arus`, yang dicocokkan `kv`, `r_motor`, dan `ct`, sedangkan `cq` tetap di
      placeholder. Data dorong saja tidak bisa memisahkan skala kv/ct/cq, jadi laporan memberi
      catatan "cq belum terukur".
    - Dengan kolom `arus`, `cq` ikut dicocokkan.
    - `main()` menulis `data/motor_fit.json` dengan `{"params": {...}, "rms_gram": float, "n": int, "sumber": csv}`.
    - Kolom CSV wajib `tegangan,duty,gram`, sedangkan `arus` opsional.
  - `params.load_motor_fit(path=DATA/"motor_fit.json") -> bool` dipanggil di `params.get`
    pertama. Kalau ada, nilai diganti dan status menjadi `"ukur"`.

- [ ] **Step 1: Tulis tes yang gagal.**

```python
def test_fit_recovers_synthetic(tmp_path):       # bantu synth_rows/write_csv di file tes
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
    write_fit_json(tmp_path / "motor_fit.json", {"kv": 17000.0})       # bantu: format keluaran main()
    try:
        assert params.load_motor_fit(tmp_path / "motor_fit.json") and params.PARAMS["kv"].status == "ukur" and params.get("kv") == 17000.0
    finally:
        params.load_motor_fit(tmp_path / "tidak_ada.json"); assert params.PARAMS["kv"].status == "placeholder"

@pytest.mark.slow
@pytest.mark.parametrize("nama", ["check_kepekaan", "check_sapuan_gain", "check_getaran", "check_lepas_landas"])
def test_extra_check_smoke(tmp_path, nama):
    r = run_one(nama, Ctx(tmp_path, fast=True)); assert r.status in ("INFO", "GAGAL") and r.angka
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan.**
  - `load_motor_fit` harus memulihkan `PARAMS` asli kalau dipanggil dengan file yang tidak ada,
    supaya tes tidak saling bocor. Simpan salinan awal.
  - `contoh_ukur_motor.csv` berisi header dan 3 baris contoh bertanda "contoh, ganti dengan hasil
    ukur".
  - Laporan menambahkan langkah singkat cara mengukur: motor dan prop dipasang terbalik di atas
    timbangan, lalu duty dinaikkan bertahap per tegangan.
- [ ] **Step 4: Jalankan** dengan `-m "slow or not slow"` → PASS.

---

### Task 17: Run penuh dan dokumentasi

**Files:**
- Modify: `D:\drone\README.md` (bagian baru "Simulasi kestabilan")
- Modify: `D:\drone\CLAUDE.md` (baris `sim/` di tabel "Isi folder", plus jebakan baru kalau ada)
- Create: `sim/hasil/laporan.md` (dihasilkan)

- [ ] **Step 1: Jalankan seluruh suite.** `D:\Anaconda\python.exe -m pytest tests -q -m "slow or not slow"`
  → semua PASS.
- [ ] **Step 2: Jalankan run resmi dan catat waktunya.**
  `Measure-Command { D:\Anaconda\python.exe run_checks.py }` → < 5 menit, dan `hasil/laporan.md`
  memuat semua 15 cek.
- [ ] **Step 3: Baca laporan secara kritis.**
  - Apakah ada GAGAL yang disebabkan bug simulator, bukan sifat drone? Contohnya respons langkah
    tidak cocok dengan margin, atau sapuan gain tidak sesuai GM. Kalau ada, perbaiki lalu ulangi
    Step 1–2.
- [ ] **Step 4: Tulis dokumentasi.**
  - **README:** cara menjalankan simulasi, cara membaca laporan, cara memakai `fit_motor.py`, dan
    peringatan bahwa hasil bertumpu pada placeholder sampai motor diukur.
  - **CLAUDE.md:** baris `sim/` di tabel "Isi folder", ringkasan temuan utama (orientasi IMU,
    arah prop, margin), dan cara membuat ulang `data/*.json` setelah PCB/3D berubah.
