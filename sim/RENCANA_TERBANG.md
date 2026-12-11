# Interactive Flight Simulator: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** This drone can be flown in real time in the browser (keyboard, gamepad, or phone), its physics
are visible, and a flight can be exported as a standalone HTML replay. The engine stays the already
tested `sim/`.

**Architecture:**
- A new `SimSession` in `simulate.py` lets the `sim/` engine (plant + MPU-6050 + ESP-Drone firmware)
  run tick by tick. The old `run()` is rebuilt on top of it, and its output is locked with
  golden data.
- `sim/live/` adds:
  - Mapping from sticks to app commands.
  - The world (room, gates, collisions).
  - The real-time session (watchdog, input sources, crash, recording).
  - A tornado server (HTTP + WebSocket).
  - A three.js front end that only draws.
  - Replay export and demos.

**Tech Stack:**
- Anaconda Python 3.11 with tornado 6.3.3 (already installed), numpy, and pytest.
- three.js r147 UMD (`three.min.js` and `examples/js/controls/OrbitControls.js`), vendored locally.
- Node 24, only for `node --test`.

**Spec:** `sim/DESAIN_TERBANG.md` (approved 2026-11-29). The engine underneath is described in
`sim/DESAIN.md`.

## Global Constraints

- **Interpreter:** `D:\Anaconda\python.exe`. Python tests run from `D:\drone\sim` with
  `D:\Anaconda\python.exe -m pytest -q`, or with `-m "slow or not slow"` added for all tests.
- **No new pip packages.** The server uses the existing tornado 6.3.3.
- **three.js version r147 (`three@0.147.0`), pinned:**
  - Downloaded once from `https://cdn.jsdelivr.net/npm/three@0.147.0/build/three.min.js`
    (607 784 bytes) and `.../examples/js/controls/OrbitControls.js` (26 660 bytes) to
    `sim/live/static/vendor/three/`.
  - The user approved this download as part of the design approval.
  - Why r147: it is the last version that still has a UMD build and `examples/js`, so the replay can
    be inlined into one file without a bundler.
- **No physics or firmware in JavaScript.** The browser only draws, sends normalized sticks, and
  plays back recorded frames.
- **The stick → firmware command mapping exists only in Python** (`live/kendali.py`, "control"), and
  its signs are tested with simulation.
- **The old `sim/` must not change behavior.** All 114 tests stay green, and `run()` is bit-for-bit
  identical to golden data recorded **before** any change (Task 1 step 1).
- **Conventions:**
  - World: z up, m.
  - Body: x forward, y left, z up. Right = −y body.
  - three.js: y up. `dunia_ke_three([x,y,z]) = [x, z, −y]` (world to three.js).
- **Default port 8765**, host `0.0.0.0` (LAN). The user approves the Windows Firewall permission.
- **Language:** UI, comments, and messages in Indonesian (at the time; the repository's documents are now in English).
- **Naming:** module names must not clash with Python standard modules.
- **D:\drone is not a git repo**, so there are no commit steps. Each task ends with a green test
  suite.
- **Honesty banner (DESAIN_TERBANG 7.6)** is required in the snapshot, HUD, and replay:
  - "Motor: placeholder diskalakan ×{s:.2f} (T/W 2.0)" (placeholder scaled) or "Motor: placeholder
    asli, tidak bisa melayang" (original placeholder, cannot hover).
  - "Bantuan ketinggian: ALAT LATIHAN, bukan firmware" (altitude assist: TRAINING AID, not firmware), when on.
  - "Sumbu IMU: asumsi datasheet" (IMU axes: datasheet assumption).

## Review Focus

1. **The phone disconnects or the browser tab is hidden during flight.** The firmware watchdog must
   level the drone after 500 ms and stop the motors after 2000 ms. Thrust stays locked until
   throttle 0, and the HUD/messages say so. Pinned by `test_tanpa_masukan_diratakan_lalu_mati` and
   `test_kunci_thrust_setelah_watchdog` (Task 5).
2. **Two input sources active at the same time** (an idle gamepad sends zeros while the phone is in
   use). Idle input from another source must not take over control. Pinned by `test_sumber_aktif`
   (Task 5).
3. **The PC is slower than real time.** No queue may keep growing; the simulation slows down with a
   50 ms lag limit and the HUD shows "lambat" (slow). Pinned by
   `test_pacer_batas_lag` (Task 5).
4. **A configuration that makes the simulation diverge** (default IMU remap, or NaN) must end as a
   "jatuh" (crash) with a message, not as an exception that kills the server. Pinned by
   `test_remap_bawaan_jatuh_tanpa_exception` (Task 5) and `test_ws_tetap_hidup_setelah_jatuh`
   (Task 7).
5. **Exporting an empty or very long recording.** An empty recording gives a clear message, recording
   stops automatically at 5 minutes, and the replay file contains no external URLs. Pinned by
   `test_ekspor_kosong`, `test_rekam_berhenti_batas` (Task 5/9), and `test_replay_mandiri` (Task 9).

---

### Task 1: Golden data + commander watchdog in the firmware

**Files:**
- Create: `sim/tests/golden_cases.py`, `sim/tests/data/golden_run.npz` (generated), `sim/tests/test_golden.py`
- Create: `sim/ref/esp-drone/commander.h` (download from commit `9d5a4f8`) + a line in `SUMBER.md`
- Create: `sim/firmware/commander.py`
- Modify: `sim/firmware/commander_rpyt.py`, `sim/firmware/stabilizer.py`
- Test: `sim/tests/test_fw_commander.py`

**Interfaces:**
- Produces (`golden_cases.py`):
  - `CASES: list[tuple[str, Scenario, SimConfig]]`, with three cases:
    - `"hover"`: 1.0 s, `thrust_scale=1.6`.
    - `"gangguan"` (disturbance): 1.0 s, `thrust_scale=1.6`, impulse (0.4, (100, 0, 0)), and
      `Gust(0.2, 0.5, (2, 1, 0))`.
    - `"tanah"` (ground): 1.0 s, `start_in_air=False`, `thrust_scale=1.6`, `extra_delay_ms=2`.
  - `KEYS = ("pos", "euler_true", "euler_est", "duty", "v_bus", "control")`.
  - `save_golden(path=DATA/"golden_run.npz") -> None`.
- Produces (`firmware/commander.py`):
  - `null_setpoint() -> Setpoint`: all modes `"disable"`, all values 0.
  - `class Commander(defs)` with attributes `stabilize_ms: int`, `shutdown_ms: int`,
    `priority_disabled: bool` (initially `True`), and methods
    `.set_setpoint(sp: Setpoint, now_ms: int)` and `.get_setpoint(now_ms: int) -> Setpoint`.
    - Translated from `commander.c` lines 73–135.
    - Limits use `>`.
    - `M2T(n)` values are parsed with the regex `M2T\((\d+)\)`. If the macro is missing, use 500/2000.
- Produces (`commander_rpyt.py`):
  - `CommanderRpyt.decode(roll, pitch, yaw, thrust_raw, priority_disabled: bool = False)`.
  - If `priority_disabled`, `thrust_locked = True` is set **before** the thrust 0 check, as in
    C lines 166–171.
- Produces (`stabilizer.py`):
  - `Firmware.tick(gyro_raw, acc_raw, v_bat, cmd: tuple | None, inject=...)`. A value of `cmd=None`
    means no new packet.
  - The `self.ms` counter goes up by 1 on every call, including before calibration.
  - Packet: `rpyt.decode(*cmd, priority_disabled=commander.priority_disabled)` then
    `commander.set_setpoint(sp, ms)`.
  - The stabilizer loop uses `commander.get_setpoint(ms)`.
  - `TickOut` gets a field `setpoint: Setpoint | None = None`.

- [ ] **Step 1: Record the golden data BEFORE changing any code.**
  - Write `golden_cases.py` (using the current `run()`), then run
    `D:\Anaconda\python.exe -c "from tests.golden_cases import save_golden; save_golden()"` from
    `D:\drone\sim`.
  - The result is the file `tests/data/golden_run.npz` with arrays `f"{nama}__{kunci}"` (name, key).
- [ ] **Step 2: Write the tests.**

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
    fw = calibrated_unlocked(Firmware(FirmwareConfig()))          # helper: 1500 idle ticks + thrust 0
    for _ in range(10): fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000))
    for _ in range(600): fw.tick(Z, ACC, 3.7, None)               # >500 ms without a packet
    assert fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000)).setpoint.thrust == 0     # locked
    fw.tick(Z, ACC, 3.7, (0, 0, 0, 0))
    assert fw.tick(Z, ACC, 3.7, (0, 0, 0, 30000)).setpoint.thrust == 30000
```

- [ ] **Step 3: Run.** `-m pytest tests/test_fw_commander.py tests/test_golden.py -q`. Expected
  result: `test_golden` PASS (the code has not changed yet), `test_fw_commander` FAIL.
- [ ] **Step 4: Download `commander.h`** from
  `https://raw.githubusercontent.com/espressif/esp-drone/9d5a4f85199ea056f40472b2248e10dcb6988b5c/components/core/crazyflie/modules/interface/commander.h`,
  add it to `FILE_ORDER` in `defines.py`, and record it in `SUMBER.md`.
- [ ] **Step 5: Implement** `commander.py`, change `decode`, and change `Firmware.tick`.
- [ ] **Step 6: Run the full suite.** `-m pytest -q` → all PASS, including golden.

---

### Task 2: `SimSession` (tick-by-tick simulation), `run()` on top of it

**Files:**
- Modify: `sim/simulate.py`
- Test: `sim/tests/test_session.py`

**Interfaces:**
- Consumes: `Firmware.tick(..., cmd | None)` (Task 1).
- Produces:
  - `@dataclass class TickState`:
    - time: `t: float`
    - kinematics: `pos`, `vel`, `quat` (w, x, y, z), `euler_true`, `euler_est`, `omega_dps`
    - motors: `motor_omega`, `thrust`, `current`, `duty`
    - electrical: `v_bus: float`, `v_bat_fw: float`, `i_batt: float`
    - firmware: `control`, `control_applied`, `setpoint_thrust: float`
    - wind: `wind`

    All vectors are `np.ndarray` copies.
  - `class SimSession(cfg: SimConfig, start_in_air: bool = True, alt_ref_m: float = 0.5, wind: Wind | None = None)`:
    - Attributes: `.plant`, `.fw`, `.imu`, `.trim`, `.x`, `.k: int`, `.t: float`, `.com`.
    - `.step(cmd: tuple | None, inject=(0.0, 0.0, 0.0)) -> TickState`: one 1 ms tick, including the
      `extra_delay_ms` delay queue.
    - `.apply_impulse(d_omega_dps)`.
    - `.hover_thrust_raw() -> int`.
    - `.set_motor_scale(i: int, scale: float)`: change the `kt` of motor i, relative to its initial value.
  - The old `run()` uses `SimSession`. The `AltHelper` logic, `obs`, impulses per tick index, and
    divergence detection stay in `run()`.

- [ ] **Step 1: Write the tests.**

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

- [ ] **Step 2: Run.** `-m pytest tests/test_session.py -q` → FAIL.
- [ ] **Step 3: Implement** `SimSession` by moving the body of the `run()` loop into it, then
  rewrite `run()`.
  - The pre-roll moves to `SimSession.__init__`.
  - `TickState.wind = plant.cfg.wind.velocity(t)`.
- [ ] **Step 4: Run the full suite.** `-m pytest -q` → all PASS, **including
  `test_run_matches_golden`** (bit-for-bit identical).

---

### Task 3: Stick → command mapping (signs tested with simulation)

**Files:**
- Create: `sim/live/__init__.py`, `sim/live/kendali.py`
- Test: `sim/tests/test_live_kendali.py`

**Interfaces:**
- Produces:
  - `@dataclass class Batas(max_sudut_deg=30.0, max_yaw_dps=200.0, max_thrust=60000, expo=0.0)` (limits; `max_sudut` = max angle).
  - `@dataclass class Stik(roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0)` (stick). Range of roll/pitch/yaw
    −1..1 (right +, forward +, yaw right +), throttle 0..1.
  - `stik_idle(s: Stik) -> bool`: True if |roll|, |pitch|, |yaw| < 0.05 and throttle < 0.02.
  - `expo(v: float, e: float) -> float` = `(1 - e) * v + e * v**3`.
  - `stik_ke_cmd(s: Stik, b: Batas = Batas()) -> tuple[float, float, float, int]` (stick to command):
    - `roll = +expo(s.roll)·max_sudut`
    - `pitch = −expo(s.pitch)·max_sudut` (firmware: pitch + = nose up)
    - `yaw = +expo(s.yaw)·max_yaw` (the commander flips its sign)
    - `thrust = round(throttle·max_thrust)`

    All values are clamped to their limits.

- [ ] **Step 1: Write the tests.** The motion tests use `SimSession(Ctx-like dyn cfg: SimConfig(thrust_scale=1.87))`
  and `AltHelper(s.hover_thrust_raw())` for thrust. Duration 1.5 s, stick 0.5 from t = 0.2 s.
  The helper `terbang(stik_fn, durasi)` (fly) returns a list of `TickState`.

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

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement `kendali.py`.** If a sign test fails because of a convention, flip the sign
  in `stik_ke_cmd` (**not** in the test) and update the docstring.
- [ ] **Step 4: Run the full suite.** → PASS.

---

### Task 4: World: room, gates, collisions

**Files:**
- Create: `sim/live/dunia.py`
- Test: `sim/tests/test_live_dunia.py`

**Interfaces:**
- Produces:
  - `R_DRONE = 0.06`.
  - `@dataclass(frozen=True) class Gerbang(pusat: tuple, arah: str, lebar=0.6, tinggi=0.6, r_tiang=0.02)` (gate; `pusat` = center, `arah` = direction, `lebar`/`tinggi` = width/height, `r_tiang` = post radius).
    - `arah` ∈ {"x", "y"} is the normal of the gate plane.
    - Its frame is two upright posts from the floor up to the top of the opening, a top bar, and a
      bottom bar.
  - `@dataclass(frozen=True) class Ruang(ukuran=(6.0, 6.0, 3.0), gerbang=GERBANG_BAWAAN)` (room; `ukuran` = size), with
    x and y in −3..3 and z in 0..3.
  - `GERBANG_BAWAAN = (Gerbang((1.5, 0, 1.0), "x"), Gerbang((0, 1.5, 0.8), "y"), Gerbang((-1.5, -1.0, 1.2), "x"))` (default gates).
  - `tabrakan(ruang, pos) -> str | None` (collision): returns `"dinding"` (wall), `"plafon"` (ceiling), `"gerbang"` (gate), or
    `None`. The floor is not counted, because the plant handles it.
  - `lewat_gerbang(ruang, pos_lama, pos_baru) -> int | None` (gate passed): index of the gate whose plane
    is crossed inside the opening, with a distance to the frame ≥ R_DRONE.
  - `ruang_ke_dict(ruang) -> dict`: for sending to the client.

- [ ] **Step 1: Write the tests.**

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

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement** with point-to-segment distance for the posts and bars.
- [ ] **Step 4: Run.** → PASS.

---

### Task 5: Real-time session: input, watchdog, crash, settings, recording

**Files:**
- Create: `sim/live/sesi.py`
- Test: `sim/tests/test_live_sesi.py`

**Interfaces:**
- Consumes: `SimSession`, `AltHelper`, `Stik`, `Batas`, `stik_ke_cmd`, `stik_idle`, `Ruang`,
  `tabrakan`, `lewat_gerbang`, `analytic_remap`, `AxisRemap.FIRMWARE_DEFAULT`, `Wind`, `Gust`.
- Produces:
  - `@dataclass class Setelan` (settings), with fields:
    - `skala_motor="T/W 2.0"` (motor scale; or `"placeholder"`)
    - `bantuan_ketinggian=False` (altitude assist), `kompensasi_baterai=False` (battery compensation)
    - `baterai="tetap"` (battery: fixed; or `"menurun"`, draining), `remap="pcb"` (or `"bawaan"`, default)
    - `motor_lemah: int | None = None` (weak motor)
    - `angin=(0.0, 0.0)` (wind), `turbulensi=0.0` (turbulence)
    - `kecepatan=1.0` (speed), `jeda=False` (pause)
    - `batas: Batas = Batas()`
  - `SETELAN_RESET = {"skala_motor", "baterai", "remap"}`: the settings that make the session rebuild.
  - `class LiveSession(setelan: Setelan | None = None, ruang: Ruang | None = None, max_rekam_s: float = 300.0)`:
    - `.masukan(stik: Stik, sumber: str, now_wall: float) -> None` (input; `sumber` = source). Active
      source rule:
      - input from another source is accepted if it is not idle, or if the active source has been idle
        > 0.5 s (wall clock);
      - idle input from another source is ignored.
    - `.event(nama: str, **p) -> None`, with names:
      - `"hembusan"` (gust; `arah_deg` direction, `kuat` strength in m/s; 1−cos 0.5 s starting now)
      - `"benturan"` (knock; `sumbu` axis: "roll" or "pitch", 500 °/s)
      - `"reset"`
    - `.ubah_setelan(**kw) -> list[str]` (change settings): applies the settings and returns messages.
      Settings in `SETELAN_RESET` trigger a session reset; the others take effect immediately.
    - `.maju(dt_sim: float) -> None` (advance): runs `round(dt_sim/0.001)` ticks.
      - On each tick, if there is new input since the last packet and ≥ 20 ms of sim time has passed,
        one `stik_ke_cmd(...)` packet is sent; otherwise `None`.
      - If altitude assist is on, the packet thrust = `AltHelper` with `z_ref = throttle·2.5`.
      - While `jatuh` (crashed), every tick sends a thrust 0 packet.
    - `.snapshot() -> dict` (JSON-ready) with the keys:
      - time and kinematics: `t`, `pos`, `quat`, `rpy`, `rpy_est`, `omega_motor`
      - motors and electrical: `thrust`, `duty`, `v_bus`, `v_bat_fw`, `i_batt`
      - environment: `wind`
      - status: `jatuh`, `alasan_jatuh` (crash reason), `skor` (score), `sumber`, `banner`, `pesan`
        (messages), `watchdog` ("normal"/"diratakan" levelled/"mati" off), `lambat` (slow), `rekam`
        (recording), `bantuan` (assist), `kalibrasi` (calibrating)
    - `.mulai_rekam() -> None` and `.berhenti_rekam() -> dict` (start/stop recording). The recording
      holds `meta` (banner, settings, time), `frames` (60 Hz in sim time; same fields as the snapshot
      without `pesan`), and `events`. Recording stops automatically at `max_rekam_s` with a message.
    - Attributes `.jatuh: bool`, `.skor: int`, `.sesi: SimSession` (the active session, replaced on reset).
    - `snapshot()["kalibrasi"]` is `True` only while the pre-roll is running. The pre-roll runs
      synchronously inside reset, so outside reset its value is `False`.
    - A crash happens if `tabrakan(...)` is not `None`, if |roll| or |pitch| > 120°, or if the state is
      not finite. In the last case the session is reset automatically with a message, with no exception.
  - `class Pacer(clock=time.perf_counter, max_lag_s=0.05)`:
    - `.dt_sim(kecepatan: float) -> float`: wall time since the last call × speed, capped at
      `max_lag_s × kecepatan`.
    - Attribute `.lambat: float`: the sim/real ratio while capped, 1.0 otherwise.

- [ ] **Step 1: Write the tests.** Helpers in the test file:
  - `WALL`: a fake wall clock (module global) that every `kirim` increases by 0.02.
  - `kirim(s, stik, detik)` (send): repeatedly calls `s.masukan(stik, "uji", WALL)` then `s.maju(0.02)`.
  - `sesi_hover(**setelan)`: `LiveSession(Setelan(bantuan_ketinggian=True, **setelan))`, then
    `kirim` throttle 0 for 0.1 s and throttle 0.2 (z_ref 0.5 m) for 2 s.
  - `terbang_maju(s, detik)` (fly forward): `kirim(s, Stik(throttle=0), 0.1)` then
    `kirim(s, Stik(pitch=0.4, throttle=0.2), detik)`.
  - `FakeClock`: attribute `t`, and `__call__` returns `t`.

```python
def test_tanpa_masukan_diratakan_lalu_mati():
    s = sesi_hover(); s.maju(0.6); assert s.snapshot()["watchdog"] == "diratakan"
    s.maju(1.6); sn = s.snapshot(); assert sn["watchdog"] == "mati" and max(sn["duty"]) == 0

def test_kunci_thrust_setelah_watchdog():
    s = sesi_hover(); s.maju(2.2); kirim(s, Stik(throttle=0.6), 0.2)
    assert max(s.snapshot()["duty"]) == 0 and any("throttle ke 0" in p for p in s.snapshot()["pesan"])
    kirim(s, Stik(throttle=0.0), 0.1); kirim(s, Stik(throttle=0.6), 0.2); assert max(s.snapshot()["duty"]) > 0

def test_sumber_aktif():
    s = sesi_hover(); s.masukan(Stik(), "gamepad", now_wall=WALL + 0.01)          # idle from another source
    assert s.snapshot()["sumber"] == "uji"
    s.masukan(Stik(roll=0.5, throttle=0.2), "gamepad", now_wall=WALL + 0.02); assert s.snapshot()["sumber"] == "gamepad"

def test_remap_bawaan_jatuh_tanpa_exception():
    s = sesi_hover(remap="bawaan"); assert s.jatuh and "terbalik" in s.snapshot()["alasan_jatuh"]

def test_tabrakan_dinding_jatuh():
    s = sesi_hover(); kirim(s, Stik(roll=1.0, throttle=0.2), 4.0); assert s.jatuh and s.snapshot()["alasan_jatuh"] == "dinding"

def test_skor_gerbang():
    s = LiveSession(Setelan(bantuan_ketinggian=True), Ruang(gerbang=(Gerbang((0.8, 0, 0.5), "x"),)))
    terbang_maju(s, 3.0); assert s.skor == 1                                       # helper: pitch 0.4, throttle 0.2

def test_rekam_berhenti_batas():
    s = LiveSession(Setelan(bantuan_ketinggian=True), max_rekam_s=0.5); s.mulai_rekam(); s.maju(1.0)
    sn = s.snapshot(); assert not sn["rekam"] and any("batas" in p for p in sn["pesan"])

def test_pacer_batas_lag():
    c = FakeClock(); p = Pacer(clock=c); p.dt_sim(1.0); c.t += 0.016; assert abs(p.dt_sim(1.0) - 0.016) < 1e-12
    c.t += 0.016; assert abs(p.dt_sim(0.5) - 0.008) < 1e-12
    c.t += 1.0; assert p.dt_sim(1.0) == 0.05 and p.lambat < 1.0

def test_setelan_langsung_berlaku():
    s = sesi_hover(); kt = s.sesi.plant.motors[1].kt                  # .sesi = the active SimSession
    s.ubah_setelan(motor_lemah=1, angin=(1.0, 0.0)); s.maju(0.1)
    assert abs(s.sesi.plant.motors[1].kt - 0.9 * kt) < 1e-18 and abs(s.snapshot()["wind"][0] - 1.0) < 1e-9
    assert s.ubah_setelan(remap="bawaan") and s.snapshot()["kalibrasi"] is False   # reset + pre-roll done

def test_snapshot_json_dan_banner():
    s = LiveSession(); sn = json.loads(json.dumps(s.snapshot()))
    assert any("T/W 2.0" in b for b in sn["banner"]) and any("asumsi datasheet" in b for b in sn["banner"])
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement `sesi.py`.**
  - The "T/W 2.0" motor configuration uses the same scale as `checks.Ctx.dyn_cfg`. Factor the
    calculation out into a function `skala_tw(cfg: SimConfig, tw: float = 2.0) -> float` in `checks.py`,
    then use it in both places. `test_dyn_cfg_scales_to_tw_min` must stay green.
  - The session starts on the floor (`start_in_air=False`) with a pre-roll.
  - `watchdog` in the snapshot is derived from the age of the last packet, in ticks.
- [ ] **Step 4: Run the full suite.** → PASS.

---

### Task 6: Mesh data for the display

**Files:**
- Create: `sim/live/mesh.py`
- Test: `sim/tests/test_live_mesh.py`

**Interfaces:**
- Consumes: `assembled_meshes`, `model_to_body`, `load_geom`, `load_pcb`, `drone_mass_props`,
  `layout_from`, and `build_parts` (camera/battery/FC positions).
- Produces: `mesh_payload(with_camera: bool = True) -> dict` containing:
  - `com_body_m: [3]`
  - `meshes: [{nama, warna, posisi_b64}]` (name, color, positions): the frame, tray, and camera mount
    STLs. `posisi_b64` = little-endian float32, vertex triplets per triangle, body frame in meters,
    relative to the board center.
  - `kotak: [{nama, pusat, ukuran, quat, warna}]` (boxes: name, center, size, quat, color) for the FC,
    battery, and camera.
  - `motor: [{pos, spin, prop_d_m, motor_d_m, motor_len_m}] × 4`, ordered M1..M4.
  - `kamera_fpv: {pos, tilt_deg, fov_deg: 120}`.

  Materials are rendered `DoubleSide`, because the mirrored tray flips the winding.

- [ ] **Step 1: Write the tests.**

```python
def test_frame_bbox_kerangka_badan():
    p = mesh_payload(); v = decode(p, "frame").reshape(-1, 3)            # helper: base64 -> float32
    assert np.allclose(v.min(0), [-0.04108, -0.04108, 0.0], atol=2e-5) and np.allclose(v.max(0)[2], 0.01109, atol=2e-5)

def test_motor_sesuai_layout():
    p = mesh_payload(); lay = layout_from(load_geom())
    assert np.allclose([m["pos"] for m in p["motor"]], lay.pos_body_m) and [m["spin"] for m in p["motor"]] == [1, -1, 1, -1]

def test_json_dan_ukuran():
    s = json.dumps(mesh_payload()); assert len(s) < 3_000_000
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** → PASS.

---

### Task 7: Tornado server (HTTP + WebSocket + simulation thread)

**Files:**
- Create: `sim/live/server.py`
- Test: `sim/tests/test_live_server.py`

**Interfaces:**
- Consumes: `LiveSession`, `Pacer`, `mesh_payload`, `ruang_ke_dict`, `Stik`, and (Task 9)
  `ekspor_file`, `DEMO`.
- Produces:
  - `make_app(sesi: LiveSession, jalankan_thread: bool = True, static_dir=STATIC, rekaman_dir=REKAMAN) -> tornado.web.Application`.
  - Routes:
    - `GET /` → `viewer.html`
    - `GET /hp` → `hp.html`
    - `GET /static/(.*)`
    - `GET /mesh` → JSON `mesh_payload()` (cached)
    - `WS /ws`
    - `POST /ekspor` → replay HTML from the last recording (`Content-Disposition: attachment`). If
      there is no recording yet, 400 with the text `"belum ada rekaman"` (no recording yet).
  - **WS protocol:**
    - Client → server:
      - `{"type":"input","stik":{roll,pitch,yaw,throttle},"sumber":...}`
      - `{"type":"event","nama":...,...}`
      - `{"type":"setelan",...}`
      - `{"type":"rekam","aksi":"mulai"|"berhenti"}` (record: start/stop)
      - `{"type":"demo","nama":...}`
    - Server → client:
      - on connect: `{"type":"init","mesh_url":"/mesh","ruang":...,"batas":...,"setelan":...}`
      - every 1/60 s: `{"type":"state",...snapshot}`
      - `{"type":"pesan","teks":...}` (message, text)
      - for a demo: `{"type":"replay","rekaman":...}`
  - `class SimThread(sesi, pacer)` (daemon, with `.start()` and `.stop()`):
    - Loop: `dt = pacer.dt_sim(kecepatan)` then `sesi.maju(dt)` under a `threading.Lock`, then
      `sleep(0.002)`.
    - Does not advance while `jeda` (paused).
    - An exception inside the loop is logged and turned into a session reset, so the thread does not die.
  - `main(argv=None)` with the options `--port 8765` and `--host 0.0.0.0`. Prints the PC URL and
    `http://<IP-LAN>:8765/hp`.

- [ ] **Step 1: Write the tests** (`tornado.testing.AsyncHTTPTestCase`, with
  `make_app(LiveSession(), jalankan_thread=False)`; the tests call `sesi.maju` themselves).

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
    def test_simthread_real_time(self):                                  # DESAIN_TERBANG 7.7: falls behind <= 5%
        th = SimThread(self.sesi, Pacer()); t0 = self.sesi.snapshot()["t"]; th.start(); time.sleep(2.0); th.stop()
        assert self.sesi.snapshot()["t"] - t0 >= 1.9
    @gen_test
    async def test_ws_tetap_hidup_setelah_jatuh(self):
        ws = await websocket_connect(self.get_url("/ws").replace("http", "ws")); await ws.read_message()
        ws.write_message(json.dumps({"type": "setelan", "remap": "bawaan"})); await asyncio.sleep(0.05)
        self.sesi.maju(3.0); m = json.loads(await ws.read_message()); assert m["type"] in ("state", "pesan")
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement `server.py`.** The minimal `viewer.html` and `hp.html` are built in
  Task 8; for this test a placeholder containing `id="tampilan"` (display) is enough.
- [ ] **Step 4: Run the full suite.** → PASS.

---

### Task 8: Front end: viewer, phone, JS utilities (+ download three.js)

**Files:**
- Create: `sim/live/static/vendor/three/three.min.js`, `OrbitControls.js` (download from the URLs in Global Constraints, then check their byte sizes)
- Create: `sim/live/static/viewer.html`, `hp.html`, `js/util.js`, `js/scene.js`, `js/hud.js`, `js/graf.js`, `js/input.js`, `js/app_live.js`
- Test: `sim/live/tests_js/util.test.js`

**Interfaces:**
- Consumes: the WS protocol and `/mesh` (Task 7). The shape of `mesh_payload` (Task 6). The snapshot
  keys (Task 5).
- Produces (`util.js`):
  - A light UMD pattern: `module.exports` in Node and `window.SimUtil` in the browser.
  - Functions:
    - `duniaKeThree([x,y,z]) -> [x, z, -y]`
    - `quatKeThree([w,x,y,z]) -> {x, y: z, z: -y, w}`
    - `deadzone(v, dz)`
    - `keyboardKeStik(tombol: Set<string>, throttleLama, dt) -> {roll, pitch, yaw, throttle}` (`tombol` = keys, `throttleLama` = previous throttle):
      - W/S → pitch ±1, D/A → roll ±1, →/← → yaw ±1
      - ↑/↓ → throttle ±0.5·dt, clamped to 0..1
      - " " (space) → throttle 0
    - `gamepadKeStik(axes, dz = 0.08)` (mode 2):
      - `yaw = axes[0]`
      - `throttle = clamp((1 - axes[1]) / 2, 0, 1)`
      - `roll = axes[2]`
      - `pitch = -axes[3]`
    - `interpFrame(frames, t)`: linear interpolation for vectors, nlerp for quaternions, and clamping
      at both ends.
- Produces (`scene.js`):
  - `buatAdegan(kanvas, mesh, ruang) -> {render(state), setKamera(mode), fpv: true|false}` (build
    scene). Camera modes: `"ikut"` (follow), `"tetap"` (fixed), or `"orbit"`.
  - Drone, ghost drone (`rpy_est`), thrust arrows, wind arrow, room, gates, spinning props, and the
    FPV inset.
  - The replay (Task 9) uses the same module.
- Produces (`hud.js`, `graf.js`): the HUD (banner, battery ×2, current, duty, T/W, source, watchdog,
  score, slow) and running graphs of true vs estimated roll/pitch, and of duty.
- Produces (`app_live.js`):
  - WS; sends `input` at 50 Hz while there is an active source.
  - Button panel: gust (direction), knock, settings (motor, assist, compensation, battery, remap,
    weak motor, wind, speed, pause), record, export, demo.
- `hp.html`: two touch joysticks (left throttle/yaw with no vertical spring, right roll/pitch
  spring-loaded), sends `input` with `sumber: "hp"` at 50 Hz.

- [ ] **Step 1: Write the JS tests** (`node:test` + `node:assert`).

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

- [ ] **Step 2: Run.** `node --test sim/live/tests_js/` → FAIL.
- [ ] **Step 3: Download three.js r147 and implement the front end.**
  - The viewer loads `/static/vendor/three/three.min.js` and `OrbitControls.js` as classic scripts.
  - Our own code is also written as classic scripts that attach to `window`, with no ES modules,
    so it can be inlined in the replay.
- [ ] **Step 4: Run.** `node --test sim/live/tests_js/` → PASS, and the Python suite → PASS.
- [ ] **Step 5: Visual check in the built-in browser.**
  - Run `D:\Anaconda\python.exe sim\live\server.py` in the background, then open
    `http://localhost:8765`.
  - Take a screenshot. It must show: the drone on the floor, the room and gates, the HUD with the banner,
    and the status going from calibrating to ready.
  - With the keyboard: space, then ↑ for a moment. The drone must lift off and the thrust arrows must be visible.
  - Check `/hp` in a mobile viewport.
  - Note the findings and fix them before moving on.

---

### Task 9: Recording, standalone replay export, demos

**Files:**
- Create: `sim/live/ekspor.py`, `sim/live/demo.py`, `sim/live/static/replay_template.html`, `sim/live/static/js/app_replay.js`
- Modify: `sim/live/server.py` (the `demo` message, `/ekspor` uses `ekspor_file`)
- Test: `sim/tests/test_live_ekspor.py`

**Interfaces:**
- Consumes: the recording from `LiveSession.berhenti_rekam()` (Task 5), `mesh_payload` (Task 6), and the
  JS/vendor files (Task 8).
- Produces (`ekspor.py`, export):
  - The recording and mesh data go in `<script id="rekaman" type="application/json">/*__DATA__*/</script>`.
    On insertion, `</` is replaced with `<\/`.
  - `html_replay(rekaman: dict, mesh: dict) -> str`: replaces the markers
    `/*__THREE__*/ /*__ORBIT__*/ /*__UTIL__*/ /*__SCENE__*/ /*__HUD__*/ /*__GRAF__*/ /*__APP__*/ /*__DATA__*/`
    in the template with file contents or JSON. Raises `ValueError("rekaman kosong")` (empty recording)
    if there are no frames.
  - `simpan_rekaman(rekaman, folder=REKAMAN) -> Path` (save recording).
  - `ekspor_file(rekaman, mesh, folder=REKAMAN) -> Path` (`.html`).
- Produces (`demo.py`):
  - `DEMO: dict[str, Callable[[], dict]]` with the keys `"lepas_landas"` (take-off), `"hover"`,
    `"langkah_roll"` (roll step), `"hembusan"` (gust), `"imu_salah"` (wrong IMU).
  - Each demo uses a `LiveSession` with scripted input, runs as fast as possible, and
    returns a recording.
  - `buat_demo(nama) -> dict` (make demo).

- [ ] **Step 1: Write the tests.**

```python
def test_ekspor_kosong():
    with pytest.raises(ValueError, match="rekaman kosong"): html_replay({"meta": {}, "frames": [], "events": []}, mesh_payload())

def test_replay_mandiri(tmp_path):
    r = buat_demo("hover"); h = html_replay(r, mesh_payload())
    assert 'src="http' not in h and "href=\"http" not in h and "cdn." not in h
    assert "/*__" not in h                                             # all markers replaced
    assert json.loads(ekstrak_data(h))["frames"][-1]["t"] == r["frames"][-1]["t"]   # helper: contents of <script id="rekaman">
    assert "</script" not in ekstrak_data(h)                           # JSON safely escaped inside <script>

def test_ukuran_60_detik():
    r = rekaman_sintetis(60.0); assert len(html_replay(r, mesh_payload()).encode()) < 10_000_000

def test_demo_lengkap_dan_imu_salah_jatuh():
    for n in DEMO: assert len(buat_demo(n)["frames"]) > 30
    r = buat_demo("imu_salah"); assert r["frames"][-1]["jatuh"] and any("asumsi datasheet" in b for b in r["meta"]["banner"])
```

- [ ] **Step 2: Run.** → FAIL.
- [ ] **Step 3: Implement.**
  - Frames are rounded to 4 decimals to save size.
  - `app_replay.js` uses the same `scene.js`/`hud.js`/`graf.js`, with a timeline, a play/pause
    button, speeds 0.25×/0.5×/1×, and camera modes.
- [ ] **Step 4: Run the full suite + `node --test`.** → PASS.
- [ ] **Step 5: Visual check.** Export the `hembusan` demo, open its HTML file via `file:///` in
  the built-in browser, then take a screenshot. The drone, the wind arrow, and the timeline must be running.

---

### Task 10: Documentation and final verification

**Files:**
- Modify: `D:\drone\README.md` (new section "Simulator terbang", now "Flight simulator"), `D:\drone\CLAUDE.md` (the `sim/live/` row in "Isi folder", now "Folder contents", and a short note in the "Simulasi" section, now "Simulation")

- [ ] **Step 1: Run all tests.** `-m pytest -q -m "slow or not slow"` → all PASS, and
  `node --test sim/live/tests_js/` → PASS. Check that `run_checks.py` still gives the same status
  as the previous `hasil/laporan.md`.
- [ ] **Step 2: Real-time pace test.** Run the server, fly with the keyboard for 30 s, and
  check that the HUD `lambat` stays at 1.0. If it does not, profile `maju` and record the result.
- [ ] **Step 3: Write the README.**
  - How to run it, the PC/phone URLs, and the firewall permission.
  - Keyboard and gamepad controls.
  - What each overlay means.
  - What the banners mean.
  - How to record, export, and run demos.
  - Limitations: placeholder motor, datasheet assumption, and altitude assist is not firmware.
- [ ] **Step 4: Write CLAUDE.md.** The `sim/live/` row, and new pitfalls if there are any.
