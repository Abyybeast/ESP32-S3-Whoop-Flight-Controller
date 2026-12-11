# Simulator Terbang Interaktif — Rencana Implementasi

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Drone ini bisa diterbangkan real-time di browser (keyboard, gamepad, atau HP), fisikanya
terlihat, dan penerbangannya bisa diekspor menjadi replay HTML mandiri. Mesinnya tetap `sim/` yang
sudah teruji.

**Architecture:**
- `SimSession` baru di `simulate.py` membuat mesin `sim/` (plant + MPU-6050 + firmware ESP-Drone)
  bisa dijalankan tik demi tik. `run()` lama dibangun ulang di atasnya dan hasilnya dikunci dengan
  data golden.
- `sim/live/` menambahkan:
  - Pemetaan stik ke perintah aplikasi.
  - Dunia (ruangan, gerbang, tabrakan).
  - Sesi real-time (watchdog, sumber masukan, jatuh, rekaman).
  - Server tornado (HTTP + WebSocket).
  - Front-end three.js yang hanya menggambar.
  - Ekspor replay dan demo.

**Tech Stack:**
- Anaconda Python 3.11 dengan tornado 6.3.3 (sudah terpasang), numpy, dan pytest.
- three.js r147 UMD (`three.min.js` dan `examples/js/controls/OrbitControls.js`), di-vendor lokal.
- Node 24, hanya untuk `node --test`.

**Spec:** `sim/DESAIN_TERBANG.md` (disetujui 2026-11-29). Mesin di bawahnya dijelaskan di
`sim/DESAIN.md`.

## Global Constraints

- **Interpreter:** `D:\Anaconda\python.exe`. Tes Python dijalankan dari `D:\drone\sim` dengan
  `D:\Anaconda\python.exe -m pytest -q`, atau ditambah `-m "slow or not slow"` untuk semua tes.
- **Tanpa paket pip baru.** Server memakai tornado 6.3.3 yang sudah ada.
- **three.js versi r147 (`three@0.147.0`), dipatok:**
  - Diunduh sekali dari `https://cdn.jsdelivr.net/npm/three@0.147.0/build/three.min.js`
    (607 784 byte) dan `.../examples/js/controls/OrbitControls.js` (26 660 byte) ke
    `sim/live/static/vendor/three/`.
  - Unduhan ini sudah disetujui pengguna lewat persetujuan desain.
  - Alasan memilih r147: versi terakhir yang masih punya build UMD dan `examples/js`, jadi replay bisa
    di-inline jadi satu file tanpa bundler.
- **Tidak ada fisika atau firmware di JavaScript.** Browser hanya menggambar, mengirim stik
  ternormalisasi, dan memutar frame yang sudah terekam.
- **Pemetaan stik → perintah firmware hanya ada di Python** (`live/kendali.py`), dan tandanya diuji
  dengan simulasi.
- **`sim/` lama tidak boleh berubah perilaku.** Ke-114 tes tetap hijau, dan `run()` identik bit demi
  bit dengan data golden yang direkam **sebelum** perubahan apa pun (Task 1 langkah 1).
- **Konvensi:**
  - Dunia: z atas, m.
  - Badan: x depan, y kiri, z atas. Kanan = −y badan.
  - three.js: y atas. `dunia_ke_three([x,y,z]) = [x, z, −y]`.
- **Port bawaan 8765**, host `0.0.0.0` (LAN). Izin Windows Firewall disetujui pengguna sendiri.
- **Bahasa:** UI, komentar, dan pesan dalam bahasa Indonesia.
- **Penamaan:** nama modul tidak boleh menabrak modul standar Python.
- **D:\drone bukan repo git**, jadi tidak ada langkah commit. Setiap task diakhiri suite tes yang
  hijau.
- **Banner kejujuran (DESAIN_TERBANG 7.6)** wajib ada di snapshot, HUD, dan replay:
  - "Motor: placeholder diskalakan ×{s:.2f} (T/W 2.0)" atau "Motor: placeholder asli, tidak bisa
    melayang".
  - "Bantuan ketinggian: ALAT LATIHAN, bukan firmware" (saat aktif).
  - "Sumbu IMU: asumsi datasheet".

## Review Focus

1. **HP putus atau tab browser disembunyikan saat terbang.** Watchdog firmware harus meratakan
   drone setelah 500 ms dan mematikan motor setelah 2000 ms. Thrust terkunci sampai throttle 0, dan
   HUD/pesan memberi tahu. Dipatok oleh `test_tanpa_masukan_diratakan_lalu_mati` dan
   `test_kunci_thrust_setelah_watchdog` (Task 5).
2. **Dua sumber masukan aktif bersamaan** (gamepad diam mengirim nol sementara HP dipakai).
   Masukan diam dari sumber lain tidak boleh merebut kendali. Dipatok oleh `test_sumber_aktif`
   (Task 5).
3. **PC lebih lambat dari real-time.** Tidak boleh ada antrean yang terus menumpuk; simulasi
   melambat dengan batas lag 50 ms dan HUD menampilkan "lambat". Dipatok oleh
   `test_pacer_batas_lag` (Task 5).
4. **Konfigurasi yang membuat simulasi divergen** (remap IMU bawaan, atau NaN) harus berakhir sebagai
   "jatuh" dengan pesan, bukan exception yang mematikan server. Dipatok oleh
   `test_remap_bawaan_jatuh_tanpa_exception` (Task 5) dan `test_ws_tetap_hidup_setelah_jatuh`
   (Task 7).
5. **Ekspor rekaman kosong atau sangat panjang.** Rekaman kosong menghasilkan pesan jelas, rekaman
   berhenti otomatis di 5 menit, dan file replay tidak memuat URL luar. Dipatok oleh
   `test_ekspor_kosong`, `test_rekam_berhenti_batas` (Task 5/9), dan `test_replay_mandiri` (Task 9).

---

### Task 1: Data golden + watchdog commander di firmware

**Files:**
- Create: `sim/tests/golden_cases.py`, `sim/tests/data/golden_run.npz` (dihasilkan), `sim/tests/test_golden.py`
- Create: `sim/ref/esp-drone/commander.h` (unduh dari commit `9d5a4f8`) + baris di `SUMBER.md`
- Create: `sim/firmware/commander.py`
- Modify: `sim/firmware/commander_rpyt.py`, `sim/firmware/stabilizer.py`
- Test: `sim/tests/test_fw_commander.py`

**Interfaces:**
- Produces (`golden_cases.py`):
  - `CASES: list[tuple[str, Scenario, SimConfig]]`, berisi tiga kasus:
    - `"hover"`: 1.0 s, `thrust_scale=1.6`.
    - `"gangguan"`: 1.0 s, `thrust_scale=1.6`, impuls (0.4, (100, 0, 0)), dan
      `Gust(0.2, 0.5, (2, 1, 0))`.
    - `"tanah"`: 1.0 s, `start_in_air=False`, `thrust_scale=1.6`, `extra_delay_ms=2`.
  - `KEYS = ("pos", "euler_true", "euler_est", "duty", "v_bus", "control")`.
  - `save_golden(path=DATA/"golden_run.npz") -> None`.
- Produces (`firmware/commander.py`):
  - `null_setpoint() -> Setpoint`: semua mode `"disable"`, semua nilai 0.
  - `class Commander(defs)` dengan atribut `stabilize_ms: int`, `shutdown_ms: int`,
    `priority_disabled: bool` (awal `True`), serta metode
    `.set_setpoint(sp: Setpoint, now_ms: int)` dan `.get_setpoint(now_ms: int) -> Setpoint`.
    - Diterjemahkan dari `commander.c` baris 73–135.
    - Batas memakai `>`.
    - Nilai `M2T(n)` diparse dengan regex `M2T\((\d+)\)`. Kalau makro tidak ada, pakai 500/2000.
- Produces (`commander_rpyt.py`):
  - `CommanderRpyt.decode(roll, pitch, yaw, thrust_raw, priority_disabled: bool = False)`.
  - Kalau `priority_disabled`, `thrust_locked = True` diset **sebelum** cek thrust 0, seperti
    C baris 166–171.
- Produces (`stabilizer.py`):
  - `Firmware.tick(gyro_raw, acc_raw, v_bat, cmd: tuple | None, inject=...)`. Nilai `cmd=None`
    berarti tidak ada paket baru.
  - Penghitung `self.ms` bertambah 1 setiap panggilan, termasuk sebelum kalibrasi.
  - Paket: `rpyt.decode(*cmd, priority_disabled=commander.priority_disabled)` lalu
    `commander.set_setpoint(sp, ms)`.
  - Loop stabilizer memakai `commander.get_setpoint(ms)`.
  - `TickOut` mendapat field `setpoint: Setpoint | None = None`.

- [ ] **Step 1: Rekam golden SEBELUM mengubah kode.**
  - Tulis `golden_cases.py` (pakai `run()` yang ada sekarang), lalu jalankan
    `D:\Anaconda\python.exe -c "from tests.golden_cases import save_golden; save_golden()"` dari
    `D:\drone\sim`.
  - Hasilnya file `tests/data/golden_run.npz` dengan array `f"{nama}__{kunci}"`.
- [ ] **Step 2: Tulis tes.**

```python
# test_golden.py
@pytest.mark.parametrize("nama,sc,cfg", CASES, ids=[c[0] for c in CASES])
def test_run_matches_golden(nama, sc, cfg):
    g, r = np.load(GOLDEN), run(sc, cfg)
    for k in KEYS: assert np.array_equal(getattr(r, k), g[f"{nama}__{k}"]), k

# test_fw_commander.py
def test_timeout_dari_commander_h(): c = Commander(load_espdrone_defines()); assert (c.stabilize_ms, c.shutdown_ms) == (500, 2000)

def test_watchdog_meratakan_setelah_500ms():
    c = Commander(defs); sp = rpyt_sp(roll=10, thrust=30000); c.set_setpoint(sp, 0)
    assert c.get_setpoint(500).attitude.roll == 10
    s = c.get_setpoint(501); assert s.attitude.roll == 0 and s.thrust == 30000 and c.priority_disabled

def test_watchdog_mati_setelah_2000ms():
    c = Commander(defs); c.set_setpoint(rpyt_sp(roll=10, thrust=30000), 0)
    s = c.get_setpoint(2001); assert s.thrust == 0 and s.mode.roll == "disable"

def test_kunci_thrust_lagi_setelah_watchdog():
    fw = calibrated_unlocked(Firmware(FirmwareConfig()))          # bantu: 1500 tik diam + thrust 0
    for _ in range(10): fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000))
    for _ in range(600): fw.tick(Z, ACC, 3.7, None)               # >500 ms tanpa paket
    assert fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000)).setpoint.thrust == 0     # terkunci
    fw.tick(Z, ACC, 3.7, (0, 0, 0, 0))
    assert fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000)).setpoint.thrust == 30000
```

- [ ] **Step 3: Jalankan.** `-m pytest tests/test_fw_commander.py tests/test_golden.py -q`. Hasil
  yang diharapkan: `test_golden` PASS (kode belum berubah), `test_fw_commander` FAIL.
- [ ] **Step 4: Unduh `commander.h`** dari
  `https://raw.githubusercontent.com/espressif/esp-drone/9d5a4f85199ea056f40472b2248e10dcb6988b5c/components/core/crazyflie/modules/interface/commander.h`,
  tambahkan ke `FILE_ORDER` di `defines.py`, dan catat di `SUMBER.md`.
- [ ] **Step 5: Implementasikan** `commander.py`, ubah `decode`, dan ubah `Firmware.tick`.
- [ ] **Step 6: Jalankan seluruh suite.** `-m pytest -q` → semua PASS, termasuk golden.

---

### Task 2: `SimSession` (simulasi tik demi tik), `run()` di atasnya

**Files:**
- Modify: `sim/simulate.py`
- Test: `sim/tests/test_session.py`

**Interfaces:**
- Consumes: `Firmware.tick(..., cmd | None)` (Task 1).
- Produces:
  - `@dataclass class TickState`:
    - waktu: `t: float`
    - kinematika: `pos`, `vel`, `quat` (w, x, y, z), `euler_true`, `euler_est`, `omega_dps`
    - motor: `motor_omega`, `thrust`, `current`, `duty`
    - listrik: `v_bus: float`, `v_bat_fw: float`, `i_batt: float`
    - firmware: `control`, `control_applied`, `setpoint_thrust: float`
    - angin: `wind`

    Semua vektor berupa `np.ndarray` salinan.
  - `class SimSession(cfg: SimConfig, start_in_air: bool = True, alt_ref_m: float = 0.5, wind: Wind | None = None)`:
    - Atribut: `.plant`, `.fw`, `.imu`, `.trim`, `.x`, `.k: int`, `.t: float`, `.com`.
    - `.step(cmd: tuple | None, inject=(0.0, 0.0, 0.0)) -> TickState`: satu tik 1 ms, termasuk
      antrean delay `extra_delay_ms`.
    - `.apply_impulse(d_omega_dps)`.
    - `.hover_thrust_raw() -> int`.
    - `.set_motor_scale(i: int, scale: float)`: ganti `kt` motor i, relatif terhadap nilai awal.
  - `run()` yang lama memakai `SimSession`. Logika `AltHelper`, `obs`, impuls per indeks tik, dan
    deteksi divergen tetap di `run()`.

- [ ] **Step 1: Tulis tes.**

```python
def test_step_maju_waktu():
    s = SimSession(SimConfig(thrust_scale=1.6)); [s.step((0, 0, 0, s.hover_thrust_raw())) for _ in range(10)]
    assert s.k == 10 and abs(s.t - 0.010) < 1e-12

def test_cmd_none_memakai_paket_terakhir():
    s = SimSession(SimConfig(thrust_scale=1.6)); h = s.hover_thrust_raw()
    s.step((0, 0, 0, h)); st = s.step(None)
    assert st.setpoint_thrust == h

def test_set_motor_scale():
    s = SimSession(SimConfig(thrust_scale=1.6)); kt0 = s.plant.motors[2].kt
    s.set_motor_scale(2, 0.9); assert abs(s.plant.motors[2].kt - 0.9 * kt0) < 1e-18
```

- [ ] **Step 2: Jalankan.** `-m pytest tests/test_session.py -q` → FAIL.
- [ ] **Step 3: Implementasikan** `SimSession` dengan memindahkan isi loop `run()` ke sana, lalu
  tulis ulang `run()`.
  - Prarol pindah ke `SimSession.__init__`.
  - `TickState.wind = plant.cfg.wind.velocity(t)`.
- [ ] **Step 4: Jalankan seluruh suite.** `-m pytest -q` → semua PASS, **termasuk
  `test_run_matches_golden`** (identik bit demi bit).

---

### Task 3: Pemetaan stik → perintah (tanda diuji dengan simulasi)

**Files:**
- Create: `sim/live/__init__.py`, `sim/live/kendali.py`
- Test: `sim/tests/test_live_kendali.py`

**Interfaces:**
- Produces:
  - `@dataclass class Batas(max_sudut_deg=30.0, max_yaw_dps=200.0, max_thrust=60000, expo=0.0)`.
  - `@dataclass class Stik(roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0)`. Rentang roll/pitch/yaw
    −1..1 (kanan +, maju +, yaw kanan +), throttle 0..1.
  - `stik_idle(s: Stik) -> bool`: True kalau |roll|, |pitch|, |yaw| < 0.05 dan throttle < 0.02.
  - `expo(v: float, e: float) -> float` = `(1 - e) * v + e * v**3`.
  - `stik_ke_cmd(s: Stik, b: Batas = Batas()) -> tuple[float, float, float, int]`:
    - `roll = +expo(s.roll)·max_sudut`
    - `pitch = −expo(s.pitch)·max_sudut` (firmware: pitch + = hidung naik)
    - `yaw = +expo(s.yaw)·max_yaw` (commander membalik tandanya)
    - `thrust = round(throttle·max_thrust)`

    Semua nilai di-clamp ke batasnya.

- [ ] **Step 1: Tulis tes.** Tes gerak memakai `SimSession(Ctx-like dyn cfg: SimConfig(thrust_scale=1.87))`
  dan `AltHelper(s.hover_thrust_raw())` untuk thrust. Durasi 1.5 s, stik 0.5 mulai t = 0.2 s.
  Bantu `terbang(stik_fn, durasi)` mengembalikan daftar `TickState`.

```python
def test_stik_ke_cmd_nilai():
    assert stik_ke_cmd(Stik(roll=0.5, pitch=0.5, yaw=-1, throttle=0.5)) == (15.0, -15.0, -200.0, 30000)
    assert stik_ke_cmd(Stik(roll=2.0, throttle=1.5))[0] == 30.0 and stik_ke_cmd(Stik(throttle=1.5))[3] == 60000
    assert abs(expo(0.5, 0.3) - (0.7 * 0.5 + 0.3 * 0.125)) < 1e-12

def test_stik_maju_bergerak_maju():
    st = terbang(lambda t: Stik(pitch=0.5 if t > 0.2 else 0.0)); assert st[-1].vel[0] > 0.3 and abs(st[-1].vel[1]) < 0.15

def test_stik_kanan_bergerak_kanan():
    st = terbang(lambda t: Stik(roll=0.5 if t > 0.2 else 0.0)); assert st[-1].vel[1] < -0.3 and abs(st[-1].vel[0]) < 0.15

def test_yaw_kanan_searah_jarum_jam():
    st = terbang(lambda t: Stik(yaw=0.5 if t > 0.2 else 0.0)); assert np.mean([x.omega_dps[2] for x in st[-300:]]) < -50
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan `kendali.py`.** Kalau tes tanda gagal karena konvensi, balik tanda
  di `stik_ke_cmd` (**bukan** di tes) dan perbarui docstring.
- [ ] **Step 4: Jalankan seluruh suite.** → PASS.

---

### Task 4: Dunia: ruangan, gerbang, tabrakan

**Files:**
- Create: `sim/live/dunia.py`
- Test: `sim/tests/test_live_dunia.py`

**Interfaces:**
- Produces:
  - `R_DRONE = 0.06`.
  - `@dataclass(frozen=True) class Gerbang(pusat: tuple, arah: str, lebar=0.6, tinggi=0.6, r_tiang=0.02)`.
    - `arah` ∈ {"x", "y"} adalah normal bidang gerbang.
    - Bingkainya terdiri dari dua tiang tegak dari lantai sampai sisi atas bukaan, palang atas, dan
      palang bawah.
  - `@dataclass(frozen=True) class Ruang(ukuran=(6.0, 6.0, 3.0), gerbang=GERBANG_BAWAAN)`, dengan
    x dan y di −3..3 dan z di 0..3.
  - `GERBANG_BAWAAN = (Gerbang((1.5, 0, 1.0), "x"), Gerbang((0, 1.5, 0.8), "y"), Gerbang((-1.5, -1.0, 1.2), "x"))`.
  - `tabrakan(ruang, pos) -> str | None`: mengembalikan `"dinding"`, `"plafon"`, `"gerbang"`, atau
    `None`. Lantai tidak dihitung, karena ditangani plant.
  - `lewat_gerbang(ruang, pos_lama, pos_baru) -> int | None`: indeks gerbang yang bidangnya
    dilintasi di dalam bukaan, dengan jarak ke bingkai ≥ R_DRONE.
  - `ruang_ke_dict(ruang) -> dict`: untuk dikirim ke klien.

- [ ] **Step 1: Tulis tes.**

```python
def test_dinding_plafon():
    r = Ruang(); assert tabrakan(r, (2.95, 0, 1)) == "dinding" and tabrakan(r, (0, 0, 2.95)) == "plafon"
    assert tabrakan(r, (0, 0, 1)) is None and tabrakan(r, (0, 0, 0.01)) is None

def test_tiang_dan_bukaan():
    r = Ruang(); assert tabrakan(r, (1.5, 0.0, 1.0)) is None and tabrakan(r, (1.5, 0.3, 1.0)) == "gerbang"

def test_lewat_gerbang():
    r = Ruang(); assert lewat_gerbang(r, (1.4, 0, 1.0), (1.6, 0, 1.0)) == 0
    assert lewat_gerbang(r, (1.4, 0.5, 1.0), (1.6, 0.5, 1.0)) is None and lewat_gerbang(r, (1.4, 0, 1.0), (1.45, 0, 1.0)) is None
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan** dengan jarak titik ke segmen untuk tiang dan palang.
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 5: Sesi real-time: masukan, watchdog, jatuh, setelan, rekaman

**Files:**
- Create: `sim/live/sesi.py`
- Test: `sim/tests/test_live_sesi.py`

**Interfaces:**
- Consumes: `SimSession`, `AltHelper`, `Stik`, `Batas`, `stik_ke_cmd`, `stik_idle`, `Ruang`,
  `tabrakan`, `lewat_gerbang`, `analytic_remap`, `AxisRemap.FIRMWARE_DEFAULT`, `Wind`, `Gust`.
- Produces:
  - `@dataclass class Setelan`, dengan field:
    - `skala_motor="T/W 2.0"` (atau `"placeholder"`)
    - `bantuan_ketinggian=False`, `kompensasi_baterai=False`
    - `baterai="tetap"` (atau `"menurun"`), `remap="pcb"` (atau `"bawaan"`)
    - `motor_lemah: int | None = None`
    - `angin=(0.0, 0.0)`, `turbulensi=0.0`
    - `kecepatan=1.0`, `jeda=False`
    - `batas: Batas = Batas()`
  - `SETELAN_RESET = {"skala_motor", "baterai", "remap"}`: setelan yang membuat sesi dibangun ulang.
  - `class LiveSession(setelan: Setelan | None = None, ruang: Ruang | None = None, max_rekam_s: float = 300.0)`:
    - `.masukan(stik: Stik, sumber: str, now_wall: float) -> None`. Aturan sumber aktif:
      - masukan dari sumber lain diterima kalau tidak idle, atau kalau sumber aktif sudah diam
        > 0.5 s (jam dinding);
      - masukan diam dari sumber lain diabaikan.
    - `.event(nama: str, **p) -> None`, dengan nama:
      - `"hembusan"` (`arah_deg`, `kuat` m/s; 1−cos 0.5 s mulai sekarang)
      - `"benturan"` (`sumbu`: "roll" atau "pitch", 500 °/s)
      - `"reset"`
    - `.ubah_setelan(**kw) -> list[str]`: menerapkan setelan dan mengembalikan pesan. Setelan di
      `SETELAN_RESET` memicu reset sesi; yang lain langsung berlaku.
    - `.maju(dt_sim: float) -> None`: menjalankan `round(dt_sim/0.001)` tik.
      - Tiap tik, kalau ada masukan baru sejak paket terakhir dan ≥ 20 ms waktu sim sudah lewat,
        satu paket `stik_ke_cmd(...)` dikirim; selain itu `None`.
      - Kalau bantuan ketinggian aktif, thrust paket = `AltHelper` dengan `z_ref = throttle·2.5`.
      - Saat `jatuh`, setiap tik mengirim paket thrust 0.
    - `.snapshot() -> dict` (siap JSON) dengan kunci:
      - waktu dan kinematika: `t`, `pos`, `quat`, `rpy`, `rpy_est`, `omega_motor`
      - motor dan listrik: `thrust`, `duty`, `v_bus`, `v_bat_fw`, `i_batt`
      - lingkungan: `wind`
      - status: `jatuh`, `alasan_jatuh`, `skor`, `sumber`, `banner`, `pesan`, `watchdog`
        ("normal"/"diratakan"/"mati"), `lambat`, `rekam`, `bantuan`, `kalibrasi`
    - `.mulai_rekam() -> None` dan `.berhenti_rekam() -> dict`. Rekaman berisi `meta` (banner,
      setelan, waktu), `frames` (60 Hz waktu sim; field sama dengan snapshot tanpa `pesan`), dan
      `events`. Rekaman berhenti otomatis di `max_rekam_s` dengan pesan.
    - Atribut `.jatuh: bool`, `.skor: int`, `.sesi: SimSession` (sesi aktif, diganti saat reset).
    - `snapshot()["kalibrasi"]` bernilai `True` hanya selama prarol berjalan. Prarol berjalan
      sinkron di dalam reset, jadi di luar reset nilainya `False`.
    - Jatuh terjadi kalau `tabrakan(...)` tidak `None`, |roll| atau |pitch| > 120°, atau state tidak
      hingga. Pada kasus terakhir sesi di-reset otomatis dengan pesan, tanpa exception.
  - `class Pacer(clock=time.perf_counter, max_lag_s=0.05)`:
    - `.dt_sim(kecepatan: float) -> float`: waktu dinding sejak panggilan terakhir × kecepatan,
      dibatasi `max_lag_s × kecepatan`.
    - Atribut `.lambat: float`: rasio sim/real saat dibatasi, 1.0 kalau tidak.

- [ ] **Step 1: Tulis tes.** Bantu di file tes:
  - `WALL`: jam dinding palsu (global modul) yang dinaikkan 0.02 oleh setiap `kirim`.
  - `kirim(s, stik, detik)`: berulang memanggil `s.masukan(stik, "uji", WALL)` lalu `s.maju(0.02)`.
  - `sesi_hover(**setelan)`: `LiveSession(Setelan(bantuan_ketinggian=True, **setelan))`, lalu
    `kirim` throttle 0 selama 0.1 s dan throttle 0.2 (z_ref 0.5 m) selama 2 s.
  - `terbang_maju(s, detik)`: `kirim(s, Stik(throttle=0), 0.1)` lalu
    `kirim(s, Stik(pitch=0.4, throttle=0.2), detik)`.
  - `FakeClock`: atribut `t`, dan `__call__` mengembalikan `t`.

```python
def test_tanpa_masukan_diratakan_lalu_mati():
    s = sesi_hover(); s.maju(0.6); assert s.snapshot()["watchdog"] == "diratakan"
    s.maju(1.6); sn = s.snapshot(); assert sn["watchdog"] == "mati" and max(sn["duty"]) == 0

def test_kunci_thrust_setelah_watchdog():
    s = sesi_hover(); s.maju(2.2); kirim(s, Stik(throttle=0.6), 0.2)
    assert max(s.snapshot()["duty"]) == 0 and any("throttle ke 0" in p for p in s.snapshot()["pesan"])
    kirim(s, Stik(throttle=0.0), 0.1); kirim(s, Stik(throttle=0.6), 0.2); assert max(s.snapshot()["duty"]) > 0

def test_sumber_aktif():
    s = sesi_hover(); s.masukan(Stik(), "gamepad", now_wall=WALL + 0.01)          # diam dari sumber lain
    assert s.snapshot()["sumber"] == "uji"
    s.masukan(Stik(roll=0.5, throttle=0.2), "gamepad", now_wall=WALL + 0.02); assert s.snapshot()["sumber"] == "gamepad"

def test_remap_bawaan_jatuh_tanpa_exception():
    s = sesi_hover(remap="bawaan"); assert s.jatuh and "terbalik" in s.snapshot()["alasan_jatuh"]

def test_tabrakan_dinding_jatuh():
    s = sesi_hover(); kirim(s, Stik(roll=1.0, throttle=0.2), 4.0); assert s.jatuh and s.snapshot()["alasan_jatuh"] == "dinding"

def test_skor_gerbang():
    s = LiveSession(Setelan(bantuan_ketinggian=True), Ruang(gerbang=(Gerbang((0.8, 0, 0.5), "x"),)))
    terbang_maju(s, 3.0); assert s.skor == 1                                       # bantu: pitch 0.4, throttle 0.2

def test_rekam_berhenti_batas():
    s = LiveSession(Setelan(bantuan_ketinggian=True), max_rekam_s=0.5); s.mulai_rekam(); s.maju(1.0)
    sn = s.snapshot(); assert not sn["rekam"] and any("batas" in p for p in sn["pesan"])

def test_pacer_batas_lag():
    c = FakeClock(); p = Pacer(clock=c); p.dt_sim(1.0); c.t += 0.016; assert abs(p.dt_sim(1.0) - 0.016) < 1e-12
    c.t += 0.016; assert abs(p.dt_sim(0.5) - 0.008) < 1e-12
    c.t += 1.0; assert p.dt_sim(1.0) == 0.05 and p.lambat < 1.0

def test_setelan_langsung_berlaku():
    s = sesi_hover(); kt = s.sesi.plant.motors[1].kt                  # .sesi = SimSession aktif
    s.ubah_setelan(motor_lemah=1, angin=(1.0, 0.0)); s.maju(0.1)
    assert abs(s.sesi.plant.motors[1].kt - 0.9 * kt) < 1e-18 and abs(s.snapshot()["wind"][0] - 1.0) < 1e-9
    assert s.ubah_setelan(remap="bawaan") and s.snapshot()["kalibrasi"] is False   # reset + prarol selesai

def test_snapshot_json_dan_banner():
    s = LiveSession(); sn = json.loads(json.dumps(s.snapshot()))
    assert any("T/W 2.0" in b for b in sn["banner"]) and any("asumsi datasheet" in b for b in sn["banner"])
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan `sesi.py`.**
  - Konfigurasi motor "T/W 2.0" memakai skala yang sama dengan `checks.Ctx.dyn_cfg`. Faktorkan
    perhitungannya ke fungsi `skala_tw(cfg: SimConfig, tw: float = 2.0) -> float` di `checks.py`,
    lalu pakai di kedua tempat. `test_dyn_cfg_scales_to_tw_min` harus tetap hijau.
  - Sesi dimulai di lantai (`start_in_air=False`) dengan prarol.
  - `watchdog` di snapshot diturunkan dari umur paket terakhir dalam tik.
- [ ] **Step 4: Jalankan seluruh suite.** → PASS.

---

### Task 6: Data mesh untuk tampilan

**Files:**
- Create: `sim/live/mesh.py`
- Test: `sim/tests/test_live_mesh.py`

**Interfaces:**
- Consumes: `assembled_meshes`, `model_to_body`, `load_geom`, `load_pcb`, `drone_mass_props`,
  `layout_from`, dan `build_parts` (posisi kamera/baterai/FC).
- Produces: `mesh_payload(with_camera: bool = True) -> dict` dengan isi:
  - `com_body_m: [3]`
  - `meshes: [{nama, warna, posisi_b64}]`: STL frame, tray, dan dudukan kamera. `posisi_b64` =
    float32 little-endian, triplet verteks per segitiga, kerangka badan dalam meter, relatif pusat
    board.
  - `kotak: [{nama, pusat, ukuran, quat, warna}]` untuk FC, baterai, dan kamera.
  - `motor: [{pos, spin, prop_d_m, motor_d_m, motor_len_m}] × 4`, urut M1..M4.
  - `kamera_fpv: {pos, tilt_deg, fov_deg: 120}`.

  Material dirender `DoubleSide`, karena tray yang dicerminkan membalik winding.

- [ ] **Step 1: Tulis tes.**

```python
def test_frame_bbox_kerangka_badan():
    p = mesh_payload(); v = decode(p, "frame").reshape(-1, 3)            # bantu: base64 -> float32
    assert np.allclose(v.min(0), [-0.04108, -0.04108, 0.0], atol=2e-5) and np.allclose(v.max(0)[2], 0.01109, atol=2e-5)

def test_motor_sesuai_layout():
    p = mesh_payload(); lay = layout_from(load_geom())
    assert np.allclose([m["pos"] for m in p["motor"]], lay.pos_body_m) and [m["spin"] for m in p["motor"]] == [1, -1, 1, -1]

def test_json_dan_ukuran():
    s = json.dumps(mesh_payload()); assert len(s) < 3_000_000
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan.**
- [ ] **Step 4: Jalankan.** → PASS.

---

### Task 7: Server tornado (HTTP + WebSocket + thread simulasi)

**Files:**
- Create: `sim/live/server.py`
- Test: `sim/tests/test_live_server.py`

**Interfaces:**
- Consumes: `LiveSession`, `Pacer`, `mesh_payload`, `ruang_ke_dict`, `Stik`, dan (Task 9)
  `ekspor_file`, `DEMO`.
- Produces:
  - `make_app(sesi: LiveSession, jalankan_thread: bool = True, static_dir=STATIC, rekaman_dir=REKAMAN) -> tornado.web.Application`.
  - Rute:
    - `GET /` → `viewer.html`
    - `GET /hp` → `hp.html`
    - `GET /static/(.*)`
    - `GET /mesh` → JSON `mesh_payload()` (di-cache)
    - `WS /ws`
    - `POST /ekspor` → HTML replay dari rekaman terakhir (`Content-Disposition: attachment`). Kalau
      belum ada rekaman, 400 dengan teks `"belum ada rekaman"`.
  - **Protokol WS:**
    - Klien → server:
      - `{"type":"input","stik":{roll,pitch,yaw,throttle},"sumber":...}`
      - `{"type":"event","nama":...,...}`
      - `{"type":"setelan",...}`
      - `{"type":"rekam","aksi":"mulai"|"berhenti"}`
      - `{"type":"demo","nama":...}`
    - Server → klien:
      - saat terhubung: `{"type":"init","mesh_url":"/mesh","ruang":...,"batas":...,"setelan":...}`
      - tiap 1/60 s: `{"type":"state",...snapshot}`
      - `{"type":"pesan","teks":...}`
      - untuk demo: `{"type":"replay","rekaman":...}`
  - `class SimThread(sesi, pacer)` (daemon, dengan `.start()` dan `.stop()`):
    - Loop: `dt = pacer.dt_sim(kecepatan)` lalu `sesi.maju(dt)` di bawah `threading.Lock`, kemudian
      `sleep(0.002)`.
    - Tidak maju kalau `jeda`.
    - Exception di dalam loop dicatat dan diubah menjadi reset sesi, sehingga thread tidak mati.
  - `main(argv=None)` dengan opsi `--port 8765` dan `--host 0.0.0.0`. Mencetak URL PC dan
    `http://<IP-LAN>:8765/hp`.

- [ ] **Step 1: Tulis tes** (`tornado.testing.AsyncHTTPTestCase`, dengan
  `make_app(LiveSession(), jalankan_thread=False)`; tes memanggil `sesi.maju` sendiri).

```python
class TesServer(AsyncHTTPTestCase):
    def get_app(self): self.sesi = LiveSession(); return make_app(self.sesi, jalankan_thread=False)
    def test_halaman_dan_mesh(self):
        assert b"<canvas" in self.fetch("/").body or b'id="tampilan"' in self.fetch("/").body
        assert len(json.loads(self.fetch("/mesh").body)["motor"]) == 4
    @gen_test
    async def test_ws_init_input_state(self):
        ws = await websocket_connect(self.get_url("/ws").replace("http", "ws"))
        assert json.loads(await ws.read_message())["type"] == "init"
        ws.write_message(json.dumps({"type": "input", "stik": {"throttle": 0.0}, "sumber": "uji"}))
        await asyncio.sleep(0.05); self.sesi.maju(0.05)
        msgs = [json.loads(await ws.read_message()) for _ in range(3)]
        assert any(m["type"] == "state" and m["sumber"] == "uji" for m in msgs)
    def test_ekspor_tanpa_rekaman(self):
        r = self.fetch("/ekspor", method="POST", body=""); assert r.code == 400 and "belum ada rekaman" in r.body.decode()
    @pytest.mark.slow
    def test_simthread_real_time(self):                                  # DESAIN_TERBANG 7.7: tertinggal <= 5%
        th = SimThread(self.sesi, Pacer()); t0 = self.sesi.snapshot()["t"]; th.start(); time.sleep(2.0); th.stop()
        assert self.sesi.snapshot()["t"] - t0 >= 1.9
    @gen_test
    async def test_ws_tetap_hidup_setelah_jatuh(self):
        ws = await websocket_connect(self.get_url("/ws").replace("http", "ws")); await ws.read_message()
        ws.write_message(json.dumps({"type": "setelan", "remap": "bawaan"})); await asyncio.sleep(0.05)
        self.sesi.maju(3.0); m = json.loads(await ws.read_message()); assert m["type"] in ("state", "pesan")
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan `server.py`.** `viewer.html` dan `hp.html` minimal sudah dibuat di
  Task 8; untuk tes ini cukup placeholder yang berisi `id="tampilan"`.
- [ ] **Step 4: Jalankan seluruh suite.** → PASS.

---

### Task 8: Front-end: viewer, HP, util JS (+ unduh three.js)

**Files:**
- Create: `sim/live/static/vendor/three/three.min.js`, `OrbitControls.js` (unduh dari URL di Global Constraints, lalu cek ukuran byte-nya)
- Create: `sim/live/static/viewer.html`, `hp.html`, `js/util.js`, `js/scene.js`, `js/hud.js`, `js/graf.js`, `js/input.js`, `js/app_live.js`
- Test: `sim/live/tests_js/util.test.js`

**Interfaces:**
- Consumes: protokol WS dan `/mesh` (Task 7). Bentuk `mesh_payload` (Task 6). Kunci snapshot
  (Task 5).
- Produces (`util.js`):
  - Pola UMD ringan: `module.exports` di Node dan `window.SimUtil` di browser.
  - Fungsi:
    - `duniaKeThree([x,y,z]) -> [x, z, -y]`
    - `quatKeThree([w,x,y,z]) -> {x, y: z, z: -y, w}`
    - `deadzone(v, dz)`
    - `keyboardKeStik(tombol: Set<string>, throttleLama, dt) -> {roll, pitch, yaw, throttle}`:
      - W/S → pitch ±1, D/A → roll ±1, →/← → yaw ±1
      - ↑/↓ → throttle ±0.5·dt, di-clamp 0..1
      - " " (spasi) → throttle 0
    - `gamepadKeStik(axes, dz = 0.08)` (mode 2):
      - `yaw = axes[0]`
      - `throttle = clamp((1 - axes[1]) / 2, 0, 1)`
      - `roll = axes[2]`
      - `pitch = -axes[3]`
    - `interpFrame(frames, t)`: interpolasi linear untuk vektor, nlerp untuk kuaternion, dan clamp di
      kedua ujung.
- Produces (`scene.js`):
  - `buatAdegan(kanvas, mesh, ruang) -> {render(state), setKamera(mode), fpv: true|false}`. Mode
    kamera: `"ikut"`, `"tetap"`, atau `"orbit"`.
  - Drone, drone hantu (`rpy_est`), panah dorong, panah angin, ruangan, gerbang, prop berputar, dan
    inset FPV.
  - Modul yang sama dipakai oleh replay (Task 9).
- Produces (`hud.js`, `graf.js`): HUD (banner, baterai ×2, arus, duty, T/W, sumber, watchdog,
  skor, lambat) dan grafik berjalan roll/pitch sebenarnya vs estimasi serta duty.
- Produces (`app_live.js`):
  - WS, kirim `input` 50 Hz selama ada sumber aktif.
  - Panel tombol: hembusan (arah), benturan, setelan (motor, bantuan, kompensasi, baterai, remap,
    motor lemah, angin, kecepatan, jeda), rekam, ekspor, demo.
- `hp.html`: dua joystick sentuh (kiri throttle/yaw tanpa pegas vertikal, kanan roll/pitch
  berpegas), mengirim `input` dengan `sumber: "hp"` pada 50 Hz.

- [ ] **Step 1: Tulis tes JS** (`node:test` + `node:assert`).

```js
test("duniaKeThree", () => assert.deepStrictEqual(U.duniaKeThree([1, 2, 3]), [1, 3, -2]));
test("quatKeThree", () => assert.deepStrictEqual(U.quatKeThree([1, 0.1, 0.2, 0.3]), { x: 0.1, y: 0.3, z: -0.2, w: 1 }));
test("deadzone", () => { assert.equal(U.deadzone(0.05, 0.08), 0); assert.ok(Math.abs(U.deadzone(1, 0.08) - 1) < 1e-12); });
test("keyboard", () => { const s = U.keyboardKeStik(new Set(["w", "d", "ArrowUp"]), 0.5, 0.1);
  assert.deepStrictEqual([s.pitch, s.roll, s.yaw], [1, 1, 0]); assert.ok(Math.abs(s.throttle - 0.55) < 1e-12);
  assert.equal(U.keyboardKeStik(new Set([" "]), 0.7, 0.1).throttle, 0); });
test("gamepad mode 2", () => { const d = (0.5 - 0.08) / (1 - 0.08);
  assert.deepStrictEqual(U.gamepadKeStik([0.5, -1, 0, -0.5]), { yaw: d, throttle: 1, roll: 0, pitch: d }); });
test("interpFrame", () => { const f = [{ t: 0, pos: [0, 0, 0], quat: [1, 0, 0, 0] }, { t: 1, pos: [2, 0, 0], quat: [1, 0, 0, 0] }];
  assert.deepStrictEqual(U.interpFrame(f, 0.5).pos, [1, 0, 0]); assert.deepStrictEqual(U.interpFrame(f, 9).pos, [2, 0, 0]); });
```

- [ ] **Step 2: Jalankan.** `node --test sim/live/tests_js/` → FAIL.
- [ ] **Step 3: Unduh three.js r147 dan implementasikan front-end.**
  - Viewer memuat `/static/vendor/three/three.min.js` dan `OrbitControls.js` sebagai script klasik.
  - Kode sendiri juga ditulis sebagai script klasik yang menempel di `window`, tanpa ES module,
    supaya bisa di-inline di replay.
- [ ] **Step 4: Jalankan.** `node --test sim/live/tests_js/` → PASS, dan suite Python → PASS.
- [ ] **Step 5: Cek visual di browser bawaan.**
  - Jalankan `D:\Anaconda\python.exe sim\live\server.py` di background, lalu buka
    `http://localhost:8765`.
  - Ambil screenshot. Yang harus terlihat: drone di lantai, ruangan dan gerbang, HUD dengan banner,
    dan status kalibrasi lalu siap.
  - Dengan keyboard: spasi, lalu ↑ beberapa saat. Drone harus terangkat dan panah dorong terlihat.
  - Cek `/hp` dalam viewport mobile.
  - Catat temuan dan perbaiki sebelum lanjut.

---

### Task 9: Rekaman, ekspor replay mandiri, demo

**Files:**
- Create: `sim/live/ekspor.py`, `sim/live/demo.py`, `sim/live/static/replay_template.html`, `sim/live/static/js/app_replay.js`
- Modify: `sim/live/server.py` (pesan `demo`, `/ekspor` memakai `ekspor_file`)
- Test: `sim/tests/test_live_ekspor.py`

**Interfaces:**
- Consumes: rekaman dari `LiveSession.berhenti_rekam()` (Task 5), `mesh_payload` (Task 6), dan file
  JS/vendor (Task 8).
- Produces (`ekspor.py`):
  - Data rekaman dan mesh ditaruh di `<script id="rekaman" type="application/json">/*__DATA__*/</script>`.
    Saat disisipkan, `</` diganti `<\/`.
  - `html_replay(rekaman: dict, mesh: dict) -> str`: mengganti penanda
    `/*__THREE__*/ /*__ORBIT__*/ /*__UTIL__*/ /*__SCENE__*/ /*__HUD__*/ /*__GRAF__*/ /*__APP__*/ /*__DATA__*/`
    di template dengan isi file atau JSON. Raise `ValueError("rekaman kosong")` kalau tidak ada
    frame.
  - `simpan_rekaman(rekaman, folder=REKAMAN) -> Path`.
  - `ekspor_file(rekaman, mesh, folder=REKAMAN) -> Path` (`.html`).
- Produces (`demo.py`):
  - `DEMO: dict[str, Callable[[], dict]]` dengan kunci `"lepas_landas"`, `"hover"`,
    `"langkah_roll"`, `"hembusan"`, `"imu_salah"`.
  - Setiap demo memakai `LiveSession` dengan masukan berskrip, dijalankan secepat mungkin, dan
    mengembalikan rekaman.
  - `buat_demo(nama) -> dict`.

- [ ] **Step 1: Tulis tes.**

```python
def test_ekspor_kosong():
    with pytest.raises(ValueError, match="rekaman kosong"): html_replay({"meta": {}, "frames": [], "events": []}, mesh_payload())

def test_replay_mandiri(tmp_path):
    r = buat_demo("hover"); h = html_replay(r, mesh_payload())
    assert 'src="http' not in h and "href=\"http" not in h and "cdn." not in h
    assert "/*__" not in h                                             # semua penanda terganti
    assert json.loads(ekstrak_data(h))["frames"][-1]["t"] == r["frames"][-1]["t"]   # bantu: isi <script id="rekaman">
    assert "</script" not in ekstrak_data(h)                           # JSON di-escape aman di dalam <script>

def test_ukuran_60_detik():
    r = rekaman_sintetis(60.0); assert len(html_replay(r, mesh_payload()).encode()) < 10_000_000

def test_demo_lengkap_dan_imu_salah_jatuh():
    for n in DEMO: assert len(buat_demo(n)["frames"]) > 30
    r = buat_demo("imu_salah"); assert r["frames"][-1]["jatuh"] and any("asumsi datasheet" in b for b in r["meta"]["banner"])
```

- [ ] **Step 2: Jalankan.** → FAIL.
- [ ] **Step 3: Implementasikan.**
  - Frame dibulatkan ke 4 desimal untuk menghemat ukuran.
  - `app_replay.js` memakai `scene.js`/`hud.js`/`graf.js` yang sama, dengan timeline, tombol
    play/jeda, kecepatan 0.25×/0.5×/1×, dan mode kamera.
- [ ] **Step 4: Jalankan seluruh suite + `node --test`.** → PASS.
- [ ] **Step 5: Cek visual.** Ekspor demo `hembusan`, buka file HTML-nya lewat `file:///` di
  browser bawaan, lalu ambil screenshot. Drone, panah angin, dan timeline harus berjalan.

---

### Task 10: Dokumentasi dan verifikasi akhir

**Files:**
- Modify: `D:\drone\README.md` (bagian baru "Simulator terbang"), `D:\drone\CLAUDE.md` (baris `sim/live/` di "Isi folder" dan catatan singkat di bagian Simulasi)

- [ ] **Step 1: Jalankan semua tes.** `-m pytest -q -m "slow or not slow"` → semua PASS, dan
  `node --test sim/live/tests_js/` → PASS. Pastikan `run_checks.py` masih memberi status yang sama
  dengan `hasil/laporan.md` sebelumnya.
- [ ] **Step 2: Uji ritme real-time.** Jalankan server, terbangkan dengan keyboard selama 30 s, dan
  pastikan HUD `lambat` tetap 1.0. Kalau tidak, profil `maju` dan catat hasilnya.
- [ ] **Step 3: Tulis README.**
  - Cara menjalankan, URL PC/HP, dan izin firewall.
  - Tombol keyboard dan gamepad.
  - Arti tiap overlay.
  - Arti banner.
  - Cara rekam, ekspor, dan demo.
  - Keterbatasan: motor placeholder, asumsi datasheet, dan bantuan ketinggian bukan firmware.
- [ ] **Step 4: Tulis CLAUDE.md.** Baris `sim/live/` dan jebakan baru kalau ada.
