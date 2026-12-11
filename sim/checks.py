"""Definisi cek kestabilan. Urutan pendaftaran = urutan di laporan.

Konfigurasi:
- ctx.base_cfg: drone apa adanya (parameter placeholder), dipakai cek statis/daya.
- ctx.dyn_cfg: dipakai cek dinamis. Kalau T/W(3.7 V) placeholder < TW_MIN_3V7, dorong
  diskalakan tepat ke TW_MIN_3V7 (ctx.dyn_scale) supaya kestabilan pengendali tetap terbaca;
  laporan menampilkan banner skala ini.
"""
from __future__ import annotations

import traceback
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import config_cek as C  # noqa: E402
from export_geom import load_geom  # noqa: E402
from firmware.defines import load_espdrone_defines  # noqa: E402
from geom_frames import load_pcb  # noqa: E402
from metrics import decay_ratio  # noqa: E402
from simulate import SimConfig, SimResult, Scenario, _prm, build, run  # noqa: E402
from trim import flight_time_min, hover_trim, max_thrust  # noqa: E402

G = 9.81


def tw_37(cfg: SimConfig) -> float:
    """Rasio dorong/berat pada 3.7 V (semua motor 100%, dengan sag baterai)."""
    pc = build(cfg)[0].cfg
    return max_thrust(pc, 3.7)[0] / (pc.mp.mass_kg * G)


def skala_tw(cfg: SimConfig, target: float = 2.0, tw: float | None = None) -> float:
    """Skala dorong agar T/W(3.7 V) = target (1.0 kalau sudah cukup). Eksak: dorong sebanding kt."""
    tw = tw_37(cfg) if tw is None else tw
    return 1.0 if tw >= target else target / tw


@dataclass
class CheckResult:
    nama: str
    status: str                   # "OK" | "GAGAL" | "INFO"
    ringkasan: str
    angka: dict = field(default_factory=dict)
    grafik: list = field(default_factory=list)
    catatan: list = field(default_factory=list)


class Ctx:
    def __init__(self, out_dir: Path, fast: bool = False):
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.fast = fast
        self.base_cfg = SimConfig()
        self._runs: dict = {}
        self._dyn: tuple | None = None
        self._dyn_key = None

    @property
    def geom(self):
        return load_geom()

    @property
    def pcb(self):
        return load_pcb()

    @property
    def defs(self):
        return load_espdrone_defines()

    def dur(self, seconds: float) -> float:
        return seconds / 2.0 if self.fast else seconds

    def plant_cfg(self, cfg: SimConfig):
        return build(cfg)[0].cfg

    def _compute_dyn(self):
        key = repr(self.base_cfg)
        if self._dyn is None or self._dyn_key != key:
            tw = tw_37(self.base_cfg)
            scale = skala_tw(self.base_cfg, C.TW_MIN_3V7, tw=tw)
            cfg = self.base_cfg if scale == 1.0 else replace(self.base_cfg, thrust_scale=self.base_cfg.thrust_scale * scale)
            self._dyn, self._dyn_key = (cfg, scale, tw), key
        return self._dyn

    @property
    def dyn_cfg(self) -> SimConfig:
        return self._compute_dyn()[0]

    @property
    def dyn_scale(self) -> float:
        return self._compute_dyn()[1]

    @property
    def base_tw(self) -> float:
        return self._compute_dyn()[2]

    def run(self, scenario: Scenario, cfg: SimConfig) -> SimResult:
        key = (scenario.name, repr(cfg))
        if key not in self._runs:
            self._runs[key] = run(scenario, cfg)
        return self._runs[key]

    def savefig(self, fig, name: str) -> Path:
        p = self.out_dir / f"{name}.png"
        fig.tight_layout()
        fig.savefig(p, dpi=90)
        plt.close(fig)
        return p


CHECKS: dict[str, Callable[[Ctx], CheckResult]] = {}


def register(name: str):
    def deco(fn):
        CHECKS[name] = fn
        return fn
    return deco


def run_one(name: str, ctx: Ctx) -> CheckResult:
    try:
        return CHECKS[name](ctx)
    except Exception as e:  # noqa: BLE001 - cek yang error harus jadi GAGAL, bukan menghentikan run
        return CheckResult(name, "GAGAL", f"error: {type(e).__name__}: {e}", catatan=traceback.format_exc().splitlines())


# ---------------------------------------------------------------- cek statis / daya

@register("check_massa")
def check_massa(ctx: Ctx) -> CheckResult:
    angka, rows = {}, []
    for cam, suf in ((True, ""), (False, "_tanpa_kamera")):
        pc = ctx.plant_cfg(replace(ctx.base_cfg, with_camera=cam))
        center = pc.layout.pos_body_m.mean(axis=0)
        d = (pc.mp.com_m - center) * 1000.0
        J = np.diag(pc.mp.inertia_kgm2) * 1e6
        angka.update({f"massa_g{suf}": pc.mp.mass_kg * 1000, f"com_x_mm{suf}": d[0], f"com_y_mm{suf}": d[1],
                      f"com_z_mm{suf}": d[2], f"Ixx_gcm2{suf}": J[0] * 10, f"Iyy_gcm2{suf}": J[1] * 10,
                      f"Izz_gcm2{suf}": J[2] * 10})
    ring = (f"massa {angka['massa_g']:.1f} g (tanpa kamera {angka['massa_g_tanpa_kamera']:.1f} g); titik berat "
            f"x {angka['com_x_mm']:+.2f}, y {angka['com_y_mm']:+.2f} mm dari pusat motor, "
            f"{angka['com_z_mm']:+.1f} mm dari bidang prop")
    cat = ["Sumbu badan: x depan, y kiri, z atas. Inersia terhadap titik berat."]
    return CheckResult("check_massa", "INFO", ring, angka, [], cat)


def _hover_numbers(ctx: Ctx, cfg: SimConfig) -> dict:
    pc = ctx.plant_cfg(cfg)
    prm = _prm(cfg)
    w = pc.mp.mass_kg * G
    out = {}
    for v, tag in ((3.7, "3v7"), (3.5, "3v5")):
        tr = hover_trim(pc, v)
        T, _ = max_thrust(pc, v)
        out[f"duty_hover_{tag}"] = float(np.max(tr.duty))
        out[f"tw_{tag}"] = T / w
        out[f"feasible_{tag}"] = float(tr.feasible)
        if tag == "3v7":
            out["arus_hover_A"] = tr.i_total + prm("i_elec")
            out["waktu_terbang_min"] = flight_time_min(pc, tr, prm)
            out["dorong_maks_per_motor_g"] = T / 4 / G * 1000
    return out


@register("check_hover")
def check_hover(ctx: Ctx) -> CheckResult:
    a = _hover_numbers(ctx, ctx.base_cfg)
    b = _hover_numbers(ctx, replace(ctx.base_cfg, with_camera=False))
    angka = dict(a)
    angka.update({f"{k}_tanpa_kamera": v for k, v in b.items()})
    gagal = []
    if a["duty_hover_3v7"] > C.HOVER_DUTY_MAKS:
        gagal.append(f"duty hover {a['duty_hover_3v7']:.2f} > {C.HOVER_DUTY_MAKS}")
    if a["tw_3v7"] < C.TW_MIN_3V7:
        gagal.append(f"T/W 3.7 V {a['tw_3v7']:.2f} < {C.TW_MIN_3V7}")
    if a["tw_3v5"] < C.TW_MIN_3V5:
        gagal.append(f"T/W 3.5 V {a['tw_3v5']:.2f} < {C.TW_MIN_3V5}")
    if not a["feasible_3v7"]:
        gagal.append("tidak bisa melayang di 3.7 V (duty > 100%)")
    ring = (f"duty hover {a['duty_hover_3v7']:.2f}, T/W {a['tw_3v7']:.2f} (3.7 V) / {a['tw_3v5']:.2f} (3.5 V), "
            f"arus {a['arus_hover_A']:.2f} A, ~{a['waktu_terbang_min']:.1f} menit; tanpa kamera T/W {b['tw_3v7']:.2f}")
    cat = ["Duty hover = motor terberat. T/W memakai sag baterai saat semua motor 100%.",
           f"Dorong maks per motor {a['dorong_maks_per_motor_g']:.1f} g (3.7 V) dari parameter motor/prop "
           "placeholder; ukur motor lalu jalankan fit_motor.py."]
    if gagal:
        cat.insert(0, "GAGAL: " + "; ".join(gagal))
    fig, ax = plt.subplots(figsize=(5, 3))
    vs = np.array(C.BATERAI_V)
    pc = ctx.plant_cfg(ctx.base_cfg)
    ax.plot(vs, [np.max(hover_trim(pc, v).duty) for v in vs], "o-", label="dengan kamera")
    pc0 = ctx.plant_cfg(replace(ctx.base_cfg, with_camera=False))
    ax.plot(vs, [np.max(hover_trim(pc0, v).duty) for v in vs], "s--", label="tanpa kamera")
    ax.axhline(C.HOVER_DUTY_MAKS, color="r", lw=0.8, label="ambang")
    ax.axhline(60000 / 65536, color="k", ls=":", lw=0.8, label="MAX_THRUST")
    ax.set_xlabel("tegangan baterai tanpa beban (V)")
    ax.set_ylabel("duty hover motor terberat")
    ax.invert_xaxis()
    ax.legend(fontsize=7)
    return CheckResult("check_hover", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "hover")], cat)


@register("check_beban_motor")
def check_beban_motor(ctx: Ctx) -> CheckResult:
    pc = ctx.plant_cfg(ctx.base_cfg)
    tr = hover_trim(pc, 3.7)
    mean = float(np.mean(tr.thrust_n))
    beban = float((np.max(tr.thrust_n) - mean) / mean)
    dmax = float(np.max(tr.duty))
    from trim import DUTY_MAX_FW
    # sisa kendali terhadap duty maksimum yang bisa diminta firmware (MAX_THRUST 60000), bukan 100%
    angka = {"beban_maks": beban, "duty_motor_terberat": dmax, "sisa_kendali": DUTY_MAX_FW - dmax}
    for i in range(4):
        angka[f"T_M{i + 1}_g"] = float(tr.thrust_n[i] / G * 1000)
    heavy = int(np.argmax(tr.thrust_n)) + 1
    ring = (f"motor terberat M{heavy} {beban * 100:+.1f}% dari rata-rata, duty {dmax:.2f}, "
            f"sisa kendali {DUTY_MAX_FW - dmax:+.2f} (batas firmware duty {DUTY_MAX_FW:.3f})")
    st = "OK" if beban <= C.BEBAN_MOTOR_MAKS else "GAGAL"
    cat = ["Dari trim hover 3.7 V, konfigurasi dengan kamera.",
           f"Sisa kendali = duty maks firmware ({DUTY_MAX_FW:.3f}, dari MAX_THRUST 60000) - duty motor terberat; "
           "negatif berarti motor itu tidak bisa lagi diberi tambahan dorong."]
    return CheckResult("check_beban_motor", st, ring, angka, [], cat)


# ---------------------------------------------------------------- arah dan orientasi IMU

_C_SWAP = (1, 0, 2)          # langkah 2.1 C: gyroRaw = (regY, regX, regZ)
_XYZ = "xyz"


def remap_to_c(remap) -> list[str]:
    """Baris C pengganti langkah 2.4 (sensors_mpu6050_hm5883L_ms5611.c) untuk remap register ini.

    Langkah 2.1 (urutan baca buffer, tukar x<->y) dibiarkan; baris ditulis terhadap gyroRaw C.
    """
    lines = []
    for kind in ("gyro", "acc"):
        for i in range(3):
            b = _XYZ[_C_SWAP[remap.perm[i]]]
            neg = "-" if remap.sign[i] < 0 else ""
            if kind == "gyro":
                lines.append(f"sensorData.gyro.{_XYZ[i]} = {neg}(gyroRaw.{b} - gyroBias.{b}) * SENSORS_DEG_PER_LSB_CFG;")
            else:
                lines.append(f"accScaled.{_XYZ[i]} = {neg}(accelRaw.{b}) * SENSORS_G_PER_LSB_CFG / accScale;")
    return lines


def remap_change_text(old, new) -> str:
    """Ringkasan baris langkah 2.4 yang berubah dari remap `old` ke `new` (mis. "ubah baris ...: gyro.y, acc.z")."""
    a, b = remap_to_c(old), remap_to_c(new)
    names = [f"{'gyro' if k < 3 else 'acc'}.{_XYZ[k % 3]}" for k in range(6) if a[k] != b[k]]
    return "ubah baris langkah 2.4: " + ", ".join(names) if names else "tidak perlu diubah"


def _hover_cmd(t, o):
    return 0.0, 0.0, 0.0, None


def _stable(r: SimResult, max_tilt=10.0) -> bool:
    return (not r.diverged) and float(np.max(np.abs(r.euler_true[:, :2]))) < max_tilt


@register("check_arah")
def check_arah(ctx: Ctx) -> CheckResult:
    cfg = ctx.dyn_cfg
    dur = ctx.dur(2.0)
    angka, cat, gagal = {}, [], []
    fig, axs = plt.subplots(1, 3, figsize=(9, 2.8))
    for i, ax_name in enumerate(("roll", "pitch", "yaw")):
        imp = [0.0, 0.0, 0.0]
        imp[i] = 100.0
        r = ctx.run(Scenario(f"arah_{ax_name}", dur, _hover_cmd, impulses=((0.5, tuple(imp)),)), cfg)
        ratio = float("inf") if r.diverged else decay_ratio(r.t, r.omega_dps[:, i], 0.5, 0.3)
        angka[f"peluruhan_{ax_name}"] = ratio
        if r.diverged or ratio >= 0.2:
            gagal.append(f"{ax_name}: gangguan +100 deg/s tidak terkoreksi (rasio {ratio:.2f}{', ' + r.reason if r.diverged else ''})")
        axs[i].plot(r.t, r.omega_dps[:, i])
        axs[i].set_title(f"impuls {ax_name}")
        axs[i].set_xlabel("t (s)")
    axs[0].set_ylabel("kecepatan sudut (deg/s)")

    def yaw_step(spin):
        def cmd(t, o):
            return 0.0, 0.0, (90.0 if 0.5 <= t < 1.5 else 0.0), None
        c = replace(cfg, spin=spin)
        r = ctx.run(Scenario(f"arah_yawstep_{spin}", max(dur, 1.6), cmd), c)
        if r.diverged:
            return False, r, float("nan")
        m = (r.t >= 1.0) & (r.t < 1.5)
        follow = float(np.mean(r.omega_dps[m, 2]) / np.mean(r.yaw_rate_sp[m]))
        return 0.7 < follow < 1.3 and _stable(r, 15.0), r, follow

    ok_readme, r_y, follow = yaw_step(ctx.dyn_cfg.spin)
    angka["yaw_ikut_setpoint"] = follow
    if not ok_readme:
        swapped = tuple(-s for s in cfg.spin)
        ok_sw, _, follow_sw = yaw_step(swapped)
        angka["yaw_ikut_setpoint_spin_dibalik"] = follow_sw
        if ok_sw:
            arah = ", ".join(f"M{k + 1} {'CCW' if s > 0 else 'CW'}" for k, s in enumerate(swapped))
            gagal.append(f"arah prop README terbalik; yang benar: {arah}")
        else:
            gagal.append("rantai yaw tidak stabil dengan kedua arah prop" + (f" ({r_y.reason})" if r_y.diverged else ""))
    else:
        cat.append("Arah prop README (M1/M3 CCW, M2/M4 CW) cocok dengan mixer ESP-Drone.")
    cat.append("Setpoint yaw rate firmware = -(yaw rate aplikasi) ('legacy rate input is inverted').")
    ring = ("semua sumbu terkoreksi, arah prop README cocok" if not gagal else "; ".join(gagal))
    return CheckResult("check_arah", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "arah")], gagal + cat)


@register("check_imu_orientasi")
def check_imu_orientasi(ctx: Ctx) -> CheckResult:
    from firmware.fw_types import AxisRemap, all_remaps
    from firmware.stabilizer import FirmwareConfig
    from simulate import analytic_remap

    cfg = ctx.dyn_cfg
    dur = ctx.dur(2.0)
    ana = analytic_remap()
    fw_base = cfg.fw or FirmwareConfig()
    r_a = ctx.run(Scenario("imu_analitik", dur, _hover_cmd), replace(cfg, fw=replace(fw_base, remap=ana)))
    r_d = ctx.run(Scenario("imu_bawaan", dur, _hover_cmd), replace(cfg, fw=replace(fw_base, remap=AxisRemap.FIRMWARE_DEFAULT)))
    ok_a, ok_d = _stable(r_a), _stable(r_d)
    angka = {"stabil_analitik": float(ok_a), "stabil_bawaan": float(ok_d),
             "waktu_divergen_bawaan_s": float(r_d.t[-1]) if r_d.diverged else float("nan")}
    cat = [f"Remap analitik dari PCB (U3 sisi {ctx.pcb['U3']['side']}): perm {ana.perm}, tanda {ana.sign} "
           "(terhadap register chip).",
           f"Kode bawaan firmware (langkah 2.1 + 2.4): perm {AxisRemap.FIRMWARE_DEFAULT.perm}, tanda "
           f"{AxisRemap.FIRMWARE_DEFAULT.sign} -> " + ("stabil" if ok_d else f"TIDAK stabil ({r_d.reason or 'miring > 10 derajat'})"),
           "Perubahan yang dibutuhkan di sensors_mpu6050_hm5883L_ms5611.c langkah 2.4 (langkah 2.1 dibiarkan):"]
    cat += ["    " + line for line in remap_to_c(ana)]
    cat += ["PENTING (asumsi): arah sumbu chip diturunkan dari posisi pad U3 di PCB DITAMBAH konvensi sumbu "
            "datasheet MPU-6050 (pin 1 kiri-atas, +X ke kanan, +Y ke atas, +Z keluar muka atas, dilihat dari atas). "
            "Konvensi datasheet itu belum dicek ulang ke PDF. Model sensor dan remap analitik memakai asumsi yang "
            "sama, jadi simulasi hanya membuktikan rantai tanda firmware, bukan konvensi datasheet.",
            "Uji meja sebelum terbang (tanpa prop, lihat log sudut di aplikasi): sisi kanan diturunkan -> roll +; "
            "hidung dinaikkan -> pitch +; diputar berlawanan jarum jam dilihat dari atas -> yaw bertambah."]
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.plot(r_a.t, r_a.euler_true[:, 0], label="roll, remap analitik")
    ax.plot(r_d.t, r_d.euler_true[:, 0], label="roll, kode bawaan")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("roll (deg)")
    ax.legend(fontsize=7)
    graf = [ctx.savefig(fig, "imu_orientasi")]
    if ok_a:
        change = remap_change_text(AxisRemap.FIRMWARE_DEFAULT, ana)
        ring = (f"remap analitik stabil; kode sumbu bawaan membuat drone tidak stabil -> {change} "
                "(dengan asumsi sumbu datasheet; uji meja tetap perlu)" if not ok_d
                else "remap analitik dan bawaan sama-sama stabil")
        return CheckResult("check_imu_orientasi", "OK", ring, angka, graf, cat)
    stable = []
    for rm in all_remaps():
        r = ctx.run(Scenario(f"imu_{rm.perm}_{rm.sign}", ctx.dur(1.5), _hover_cmd), replace(cfg, fw=replace(fw_base, remap=rm)))
        if _stable(r):
            stable.append(rm)
    cat.append("Remap yang stabil dari 48 kemungkinan: " + (", ".join(f"{s.perm}/{s.sign}" for s in stable) or "tidak ada"))
    return CheckResult("check_imu_orientasi", "GAGAL", "remap analitik dari PCB TIDAK stabil; lihat daftar remap stabil",
                       angka, graf, cat)


# ---------------------------------------------------------------- respons frekuensi

MARGIN_LOOPS = (("roll", "sudut"), ("pitch", "sudut"), ("roll", "rate"), ("pitch", "rate"), ("yaw", "rate"))


def frd_cached(ctx: Ctx, cfg: SimConfig, axis: str, mode: str):
    from linear import loop_frd
    dur = ctx.dur(8.0)
    key = ("frd", axis, mode, dur, repr(cfg))
    if key not in ctx._runs:
        ctx._runs[key] = loop_frd(cfg, axis, mode, duration_s=dur)
    return ctx._runs[key]


def margins_cached(ctx: Ctx, cfg: SimConfig, axis: str, mode: str) -> dict:
    from linear import margins
    return margins(frd_cached(ctx, cfg, axis, mode))


@register("check_margin")
def check_margin(ctx: Ctx) -> CheckResult:
    cfg = ctx.dyn_cfg
    angka, gagal = {}, []
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(6.5, 5), sharex=True)
    for axis, mode in MARGIN_LOOPS:
        f = frd_cached(ctx, cfg, axis, mode)
        m = margins_cached(ctx, cfg, axis, mode)
        tag = f"{axis}_{mode}"
        angka[f"{tag}_pm_deg"], angka[f"{tag}_gm_db"], angka[f"{tag}_wc_hz"] = m["pm_deg"], m["gm_db"], m["wc_hz"]
        if m["pm_deg"] < C.PM_MIN_DEG or m["gm_db"] < C.GM_MIN_DB:
            gagal.append(f"{tag}: PM {m['pm_deg']:.0f} deg, GM {m['gm_db']:.1f} dB")
        L = f.frdata[0, 0]
        hz = f.omega / (2 * np.pi)
        a1.semilogx(hz, 20 * np.log10(np.abs(L)), label=tag)
        a2.semilogx(hz, np.degrees(np.unwrap(np.angle(L))), label=tag)
    a1.axhline(0, color="k", lw=0.6)
    a2.axhline(-180, color="k", lw=0.6)
    a1.set_ylabel("|L| (dB)")
    a2.set_ylabel("fase (deg)")
    a2.set_xlabel("frekuensi (Hz)")
    a1.legend(fontsize=7)
    r = angka["roll_sudut_pm_deg"]
    ring = (f"roll PM {r:.0f} deg / GM {angka['roll_sudut_gm_db']:.1f} dB @ {angka['roll_sudut_wc_hz']:.1f} Hz; "
            f"pitch PM {angka['pitch_sudut_pm_deg']:.0f} deg; yaw PM {angka['yaw_rate_pm_deg']:.0f} deg")
    cat = gagal + [f"Ambang: PM >= {C.PM_MIN_DEG:g} deg, GM >= {C.GM_MIN_DB:g} dB.",
                   "Loop diputus di masukan mixer (injeksi multisine). 'sudut' = kaskade sudut+rate (mode aplikasi); "
                   "'rate' = roll/pitch mode rate. Yaw selalu mode bawaan (sudut yaw dari integrasi setpoint rate).",
                   "Konstanta waktu motor (j_rotor placeholder) paling menentukan fase di sekitar crossover; lihat check_kepekaan."]
    return CheckResult("check_margin", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "margin_bode")], cat)


# ---------------------------------------------------------------- cek waktu

def _fw_base(cfg: SimConfig):
    from firmware.stabilizer import FirmwareConfig
    from simulate import analytic_remap
    return cfg.fw or FirmwareConfig(remap=analytic_remap())


def _step_cmd(axis: str, t0: float, value: float):
    def cmd(t, o):
        v = value if t >= t0 else 0.0
        if axis == "roll":
            return v, 0.0, 0.0, None
        if axis == "pitch":
            return 0.0, v, 0.0, None
        return 0.0, 0.0, v, None
    return cmd


def _max_tilt(r: SimResult) -> float:
    return float(np.max(np.maximum(np.abs(r.euler_true[:, 0]), np.abs(r.euler_true[:, 1]))))


STEP_T0 = 0.5


def step_metrics(r: SimResult, axis: str, t0: float, target: float) -> dict:
    """Ukuran respons langkah yang SAMA untuk semua cek.

    roll/pitch dinilai dari sudut ESTIMASI firmware (yang dikendalikan PID); selisih sudut sebenarnya
    terhadap estimasi di 0.3 s terakhir dilaporkan sebagai drift (efek filter Mahony saat berakselerasi).
    "Menetap" dinilai di jendela t0 .. t0 + 2*MENETAP_MAKS_S. yaw dinilai dari kecepatan sudut badan.
    """
    from metrics import overshoot, saturation_time, settling_time
    if r.diverged:
        inf = float("inf")
        return {"overshoot": inf, "menetap_s": inf, "jenuh_s": inf, "drift_deg": float("nan")}
    i = {"roll": 0, "pitch": 1, "yaw": 2}[axis]
    y = r.omega_dps[:, 2] if axis == "yaw" else r.euler_est[:, i]
    win = r.t <= t0 + 2 * C.MENETAP_MAKS_S
    out = {"overshoot": overshoot(r.t, y, t0, target),
           "menetap_s": settling_time(r.t[win], y[win], t0, target, C.PITA_MENETAP),
           "jenuh_s": saturation_time(r.t, r.duty, t0), "drift_deg": float("nan")}
    if axis != "yaw":
        tail = r.t >= r.t[-1] - 0.3
        out["drift_deg"] = float(np.mean(r.euler_true[tail, i] - r.euler_est[tail, i]))
    return out


def _roll_step(ctx: Ctx, cfg: SimConfig, name: str) -> SimResult:
    """Langkah roll 20 derajat yang sama persis dengan check_langkah (durasi dan waktu langkah)."""
    return ctx.run(Scenario(name, STEP_T0 + ctx.dur(2.0), _step_cmd("roll", STEP_T0, C.LANGKAH_SUDUT_DEG)), cfg)


@register("check_langkah")
def check_langkah(ctx: Ctx) -> CheckResult:
    cfg = ctx.dyn_cfg
    t0 = STEP_T0
    dur = t0 + ctx.dur(2.0)
    # yaw: aplikasi +180 deg/s -> setpoint firmware -180 deg/s (input legacy dibalik)
    cases = (("roll", 0, C.LANGKAH_SUDUT_DEG, C.LANGKAH_SUDUT_DEG),
             ("pitch", 1, C.LANGKAH_SUDUT_DEG, C.LANGKAH_SUDUT_DEG),
             ("yaw", 2, C.LANGKAH_YAW_DPS, -C.LANGKAH_YAW_DPS))
    angka, gagal = {}, []
    fig, axs = plt.subplots(1, 3, figsize=(9.5, 2.8))
    for (name, i, cmd_value, target), ax in zip(cases, axs):
        r = ctx.run(Scenario(f"langkah_{name}", dur, _step_cmd(name, t0, cmd_value)), cfg)
        y = r.omega_dps[:, 2] if name == "yaw" else r.euler_est[:, i]
        sm = step_metrics(r, name, t0, target)
        os_, ts, sat = sm["overshoot"], sm["menetap_s"], sm["jenuh_s"]
        if name != "yaw":
            angka[f"{name}_drift_estimator_deg"] = sm["drift_deg"]
            ax.plot(r.t, r.euler_true[:, i], color="0.6", lw=0.8, label="sebenarnya")
        if r.diverged:
            gagal.append(f"{name}: divergen ({r.reason})")
        elif os_ > C.OVERSHOOT_MAKS or ts > C.MENETAP_MAKS_S or sat > C.SATURASI_MAKS_S:
            gagal.append(f"{name}: overshoot {os_ * 100:.0f}%, menetap {ts:.2f} s, jenuh {sat * 1000:.0f} ms")
        angka.update({f"{name}_overshoot": os_, f"{name}_menetap_s": ts, f"{name}_jenuh_s": sat})
        ax.plot(r.t, y, label="estimasi firmware" if name != "yaw" else "respons")
        ax.axhline(target, color="r", lw=0.6, ls="--", label="setpoint")
        ax.set_title(f"langkah {name}")
        ax.set_xlabel("t (s)")
    axs[0].set_ylabel("sudut (deg) / yaw rate (deg/s)")
    axs[0].legend(fontsize=7)
    ring = (f"roll overshoot {angka['roll_overshoot'] * 100:.0f}%, menetap {angka['roll_menetap_s']:.2f} s; "
            f"pitch {angka['pitch_overshoot'] * 100:.0f}%; yaw {angka['yaw_overshoot'] * 100:.0f}%; "
            f"drift estimator roll {angka['roll_drift_estimator_deg']:+.1f} deg")
    cat = gagal + [
        f"Drift estimator: saat ditahan miring {C.LANGKAH_SUDUT_DEG:g} deg drone berakselerasi ke samping; "
        "akselerometer hanya merasakan dorong, sehingga filter Mahony menyeret estimasi. Sudut sebenarnya akhirnya "
        f"{angka['roll_drift_estimator_deg']:+.1f} deg (roll) dan {angka['pitch_drift_estimator_deg']:+.1f} deg (pitch) "
        "dari estimasi. Ini perilaku nyata complementary filter, bukan kesalahan pengendali.",f"Ambang: overshoot <= {C.OVERSHOOT_MAKS * 100:.0f}%, menetap (pita {C.PITA_MENETAP * 100:.0f}%) <= "
                   f"{C.MENETAP_MAKS_S} s, jenuh <= {C.SATURASI_MAKS_S * 1000:.0f} ms.",
                   f"Yaw: aplikasi +{C.LANGKAH_YAW_DPS:g} deg/s = setpoint firmware {-C.LANGKAH_YAW_DPS:g} deg/s (input legacy dibalik)."]
    return CheckResult("check_langkah", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "langkah")], cat)


@register("check_hembusan")
def check_hembusan(ctx: Ctx) -> CheckResult:
    from aero import Gust, Wind
    from metrics import recovery_time
    cfg = ctx.dyn_cfg
    t0, d = 1.0, C.HEMBUSAN_DURASI_S
    dur = t0 + d + 1.5
    angka, gagal = {}, []
    fig, ax = plt.subplots(figsize=(6, 3))
    for name, amp, idx in (("depan", (C.HEMBUSAN_MPS, 0.0, 0.0), 1), ("samping", (0.0, C.HEMBUSAN_MPS, 0.0), 0)):
        wind = Wind(gusts=(Gust(t0, d, amp),))
        r = ctx.run(Scenario(f"hembusan_{name}", dur, _hover_cmd, wind=wind), cfg)
        tilt = _max_tilt(r)
        rec = float("inf") if r.diverged else recovery_time(r.t, r.euler_true[:, 0], r.euler_true[:, 1], t0 + d, C.PULIH_TOL_DEG)
        angka[f"{name}_miring_maks_deg"], angka[f"{name}_pulih_s"] = tilt, rec
        if r.diverged or tilt > C.MIRING_MAKS_DEG or rec > C.PULIH_HEMBUSAN_S:
            gagal.append(f"{name}: miring {tilt:.1f} deg, pulih {rec:.2f} s" + (f" ({r.reason})" if r.diverged else ""))
        ax.plot(r.t, r.euler_true[:, idx], label=f"{name} ({'pitch' if idx == 1 else 'roll'})")
    ax.axvspan(t0, t0 + d, color="0.9")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("sudut (deg)")
    ax.legend(fontsize=7)
    ring = (f"hembusan {C.HEMBUSAN_MPS:g} m/s: depan miring {angka['depan_miring_maks_deg']:.1f} deg, "
            f"samping {angka['samping_miring_maks_deg']:.1f} deg, pulih "
            f"{max(angka['depan_pulih_s'], angka['samping_pulih_s']):.2f} s")
    cat = gagal + [f"Hembusan 1-cos {d:g} s; pulih dihitung dari akhir hembusan, toleransi {C.PULIH_TOL_DEG:g} deg.",
                   "Torsi angin berasal dari drag rotor di hub prop (k_rotor_drag placeholder)."]
    return CheckResult("check_hembusan", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "hembusan")], cat)


@register("check_benturan")
def check_benturan(ctx: Ctx) -> CheckResult:
    from metrics import recovery_time
    cfg = ctx.dyn_cfg
    t0 = 1.0
    dur = t0 + 1.5
    angka, gagal = {}, []
    fig, ax = plt.subplots(figsize=(6, 3))
    for name, imp, idx in (("roll", (C.BENTURAN_DPS, 0.0, 0.0), 0), ("pitch", (0.0, C.BENTURAN_DPS, 0.0), 1)):
        r = ctx.run(Scenario(f"benturan_{name}", dur, _hover_cmd, impulses=((t0, imp),)), cfg)
        tilt = _max_tilt(r)
        rec = float("inf") if r.diverged else recovery_time(r.t, r.euler_true[:, 0], r.euler_true[:, 1], t0, C.PULIH_TOL_DEG)
        angka[f"{name}_miring_maks_deg"], angka[f"{name}_pulih_s"] = tilt, rec
        if r.diverged or tilt >= 90 or rec > C.PULIH_BENTURAN_S:
            gagal.append(f"{name}: miring {tilt:.0f} deg, pulih {rec:.2f} s" + (f" ({r.reason})" if r.diverged else ""))
        ax.plot(r.t, r.euler_true[:, idx], label=name)
    ax.set_xlabel("t (s)")
    ax.set_ylabel("sudut (deg)")
    ax.legend(fontsize=7)
    ring = (f"lonjakan {C.BENTURAN_DPS:g} deg/s: roll miring {angka['roll_miring_maks_deg']:.0f} deg pulih "
            f"{angka['roll_pulih_s']:.2f} s, pitch pulih {angka['pitch_pulih_s']:.2f} s")
    cat = gagal + [f"Ambang: pulih <= {C.PULIH_BENTURAN_S} s ke |sudut| < {C.PULIH_TOL_DEG:g} deg, tidak terbalik."]
    return CheckResult("check_benturan", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "benturan")], cat)


@register("check_motor_lemah")
def check_motor_lemah(ctx: Ctx) -> CheckResult:
    cfg = ctx.dyn_cfg
    dur = ctx.dur(4.0)
    angka, gagal = {}, []
    fig, ax = plt.subplots(figsize=(6, 3))
    for i in range(4):
        ms = [1.0] * 4
        ms[i] = C.MOTOR_LEMAH
        tag = f"M{i + 1}"
        r = ctx.run(Scenario(f"motor_lemah_{tag}", dur, _hover_cmd), replace(cfg, motor_scale=tuple(ms)))
        if r.diverged:
            gagal.append(f"{tag}: divergen ({r.reason})")
            angka[f"{tag}_galat_deg"], angka[f"{tag}_yaw_dps"] = float("inf"), float("inf")
            continue
        m = r.t >= r.t[-1] - 1.0
        err = float(max(np.mean(np.abs(r.euler_true[m, 0])), np.mean(np.abs(r.euler_true[m, 1]))))
        yaw = float(np.mean(np.abs(r.omega_dps[m, 2])))
        angka[f"{tag}_galat_deg"], angka[f"{tag}_yaw_dps"] = err, yaw
        if err > C.GALAT_TUNAK_MAKS_DEG or yaw > 5.0:
            gagal.append(f"{tag}: galat {err:.2f} deg, yaw {yaw:.1f} deg/s")
        ax.plot(r.t, np.maximum(np.abs(r.euler_true[:, 0]), np.abs(r.euler_true[:, 1])), label=f"{tag} x{C.MOTOR_LEMAH:g}")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("|kemiringan| (deg)")
    ax.legend(fontsize=7)
    worst = max(v for k, v in angka.items() if k.endswith("_galat_deg"))
    ring = f"motor {C.MOTOR_LEMAH * 100:.0f}% bergiliran: galat tunak maks {worst:.2f} deg"
    cat = gagal + [f"Ambang: galat tunak <= {C.GALAT_TUNAK_MAKS_DEG:g} deg dan |yaw rate| <= 5 deg/s (rata-rata 1 s terakhir)."]
    return CheckResult("check_motor_lemah", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "motor_lemah")], cat)


@register("check_baterai")
def check_baterai(ctx: Ctx) -> CheckResult:
    from linear import loop_frd, margins
    cfg0 = ctx.dyn_cfg
    fw0 = _fw_base(cfg0)
    angka, gagal = {}, []
    fig, ax = plt.subplots(figsize=(6, 3))
    for comp in (False, True):
        pms = []
        for v in C.BATERAI_V:
            cfg = replace(cfg0, v_ocv=v, fw=replace(fw0, bat_comp=comp))
            tag = f"{v:.1f}V_{'komp' if comp else 'tanpa'}"
            duty = float(np.max(hover_trim(ctx.plant_cfg(cfg), v).duty))
            key = ("frd_bat", tag, repr(cfg), ctx.fast)
            try:
                if key not in ctx._runs:
                    ctx._runs[key] = loop_frd(cfg, "roll", "sudut", duration_s=ctx.dur(5.0))
                pm = margins(ctx._runs[key])["pm_deg"]
            except RuntimeError as e:
                pm = float("nan")
                gagal.append(f"{tag}: respons frekuensi divergen ({e})")
            r = _roll_step(ctx, cfg, f"baterai_langkah_{tag}")
            sm = step_metrics(r, "roll", STEP_T0, C.LANGKAH_SUDUT_DEG)       # ukuran sama dengan check_langkah
            angka[f"duty_{tag}"], angka[f"pm_{tag}"] = duty, pm
            angka[f"overshoot_{tag}"], angka[f"drift_{tag}"] = sm["overshoot"], sm["drift_deg"]
            if r.diverged:
                gagal.append(f"{tag}: langkah divergen ({r.reason})")
            elif not pm >= C.PM_MIN_DEG:
                gagal.append(f"{tag}: PM {pm:.0f} deg")
            pms.append(pm)
        ax.plot(C.BATERAI_V, pms, "o-" if comp else "s--", label=f"PM roll, kompensasi {'nyala' if comp else 'mati'}")
    ax.axhline(C.PM_MIN_DEG, color="r", lw=0.6)
    ax.invert_xaxis()
    ax.set_xlabel("tegangan baterai tanpa beban (V)")
    ax.set_ylabel("margin fase roll (deg)")
    ax.legend(fontsize=7)
    pm_off = [angka[f"pm_{v:.1f}V_tanpa"] for v in C.BATERAI_V]
    pm_on = [angka[f"pm_{v:.1f}V_komp"] for v in C.BATERAI_V]
    v_hi, v_lo = C.BATERAI_V[0], C.BATERAI_V[-1]
    ring = (f"PM roll {np.nanmin(pm_off):.0f}-{np.nanmax(pm_off):.0f} deg (kompensasi mati), "
            f"{np.nanmin(pm_on):.0f}-{np.nanmax(pm_on):.0f} deg (nyala); duty hover "
            f"{angka[f'duty_{v_hi:.1f}V_tanpa']:.2f} -> {angka[f'duty_{v_lo:.1f}V_tanpa']:.2f}")
    cat = gagal[:12] + ["Kompensasi = ENABLE_THRUST_BAT_COMPENSATED di motors.h (default mati). Kurvanya kurva motor "
                        "Crazyflie (65536 = 40 g), bukan motor ini.",
                        "Tegangan yang dipakai kompensasi = pmGetBatteryVoltage(): satu sampel tiap 100 ms, ditahan "
                        "(pm_esplane.c pmTask), seperti di firmware.",
                        "Overshoot dan drift memakai ukuran yang sama dengan check_langkah (sudut estimasi firmware)."]
    return CheckResult("check_baterai", "GAGAL" if gagal else "OK", ring, angka, [ctx.savefig(fig, "baterai")], cat)


# ---------------------------------------------------------------- kepekaan, gain, getaran, lepas landas

def _margin_short(ctx: Ctx, cfg: SimConfig, tag: str):
    """Margin roll mode sudut dengan FRD pendek; None kalau simulasinya divergen."""
    from linear import loop_frd, margins
    key = ("frd_short", tag, repr(cfg), ctx.fast)
    if key not in ctx._runs:
        try:
            ctx._runs[key] = margins(loop_frd(cfg, "roll", "sudut", duration_s=ctx.dur(5.0)))
        except RuntimeError:
            ctx._runs[key] = None
    return ctx._runs[key]


def _tw(ctx: Ctx, cfg: SimConfig, v: float = 3.7) -> float:
    pc = ctx.plant_cfg(cfg)
    return max_thrust(pc, v)[0] / (pc.mp.mass_kg * G)


@register("check_kepekaan")
def check_kepekaan(ctx: Ctx) -> CheckResult:
    base = ctx.dyn_cfg
    rows = [("acuan", 1.0, base)]
    for key, vals in C.KEPEKAAN.items():
        for v in vals:
            if key == "thrust_scale":
                cfg = replace(base, thrust_scale=base.thrust_scale * v)
            else:
                cfg = replace(base, **{key: v})
            rows.append((key, v, cfg))
    angka, cat = {}, []
    labels, pms = [], []
    for key, v, cfg in rows:
        tag = "acuan" if key == "acuan" else f"{key}={v:g}"
        m = _margin_short(ctx, cfg, tag)
        pm = m["pm_deg"] if m else float("nan")
        gm = m["gm_db"] if m else float("nan")
        angka[f"{tag}_pm_deg"], angka[f"{tag}_gm_db"], angka[f"{tag}_tw_3v7"] = pm, gm, _tw(ctx, cfg)
        bad = (m is None) or pm < C.PM_MIN_DEG or gm < C.GM_MIN_DB
        cat.append(f"{tag}: PM {pm:.0f} deg, GM {gm:.1f} dB, T/W {angka[f'{tag}_tw_3v7']:.2f}" + ("  <- GAGAL" if bad else "")
                   + ("  (divergen)" if m is None else ""))
        labels.append(tag)
        pms.append(pm)
    fig, ax = plt.subplots(figsize=(7, 3))
    ax.barh(labels, pms, color=["0.4" if p >= C.PM_MIN_DEG else "tab:red" for p in pms])
    ax.axvline(C.PM_MIN_DEG, color="k", lw=0.6)
    ax.set_xlabel("margin fase roll (deg)")
    ax.invert_yaxis()
    worst = labels[int(np.nanargmin(pms))] if np.any(np.isfinite(pms)) else "-"
    ring = f"PM roll {np.nanmin(pms):.0f}-{np.nanmax(pms):.0f} deg di semua variasi; terburuk: {worst}"
    cat.insert(0, "thrust_scale relatif terhadap konfigurasi dinamis; inersia, j_rotor (konstanta waktu motor), "
                  "dan delay tambahan absolut.")
    return CheckResult("check_kepekaan", "INFO", ring, angka, [ctx.savefig(fig, "kepekaan")], cat)


def gain_consistency(scales, gms_db, stables) -> tuple[int, list]:
    """Cocokkan prediksi linear (GM > 0 dB berarti stabil) dengan hasil simulasi waktu per skala gain.

    GM tak terukur (NaN, FRD divergen) dianggap memprediksi tidak stabil. Kembalian: (jumlah cocok, skala yang tidak cocok).
    """
    bad = [s for s, gm, st in zip(scales, gms_db, stables) if (bool(np.isfinite(gm)) and gm > 0) != bool(st)]
    return len(scales) - len(bad), bad


@register("check_sapuan_gain")
def check_sapuan_gain(ctx: Ctx) -> CheckResult:
    base = ctx.dyn_cfg
    fw0 = _fw_base(base)
    prefixes = ("PID_ROLL", "PID_PITCH", "PID_ROLL_RATE", "PID_PITCH_RATE")
    angka, cat = {}, []
    first_div = None
    pms, gms, stables = [], [], []
    for s in C.SKALA_GAIN:
        cfg = replace(base, fw=replace(fw0, gain_scale={p: s for p in prefixes}))
        m = _margin_short(ctx, cfg, f"gain={s:g}")
        r = ctx.run(Scenario(f"gain_{s:g}", 1.0 + ctx.dur(2.0), _hover_cmd, impulses=((1.0, (100.0, 0.0, 0.0)),)), cfg)
        stable = _stable(r, 30.0)
        pm = m["pm_deg"] if m else float("nan")
        gm = m["gm_db"] if m else float("nan")
        angka[f"gain={s:g}_pm_deg"], angka[f"gain={s:g}_gm_db"], angka[f"gain={s:g}_stabil"] = pm, gm, float(stable)
        if not stable and first_div is None:
            first_div = s
        cat.append(f"skala x{s:g}: PM {pm:.0f} deg, GM {gm:.1f} dB, simulasi {'stabil' if stable else 'DIVERGEN'}")
        pms.append(pm)
        gms.append(gm)
        stables.append(stable)
    n_ok, mismatch = gain_consistency(C.SKALA_GAIN, gms, stables)
    angka["skala_divergen_pertama"] = first_div if first_div is not None else float("nan")
    angka["prediksi_linear_cocok"] = float(n_ok)
    cat.append(f"Prediksi linear (GM > 0 dB = stabil) cocok dengan simulasi waktu di {n_ok}/{len(C.SKALA_GAIN)} skala"
               + (f"; TIDAK cocok di {', '.join('x%g' % s for s in mismatch)}" if mismatch else "") + ".")
    fig, ax = plt.subplots(figsize=(5, 3))
    ax.plot(C.SKALA_GAIN, pms, "o-")
    ax.axhline(C.PM_MIN_DEG, color="r", lw=0.6)
    ax.set_xlabel("skala gain PID roll/pitch")
    ax.set_ylabel("margin fase roll (deg)")
    best = C.SKALA_GAIN[int(np.nanargmax(pms))] if np.any(np.isfinite(pms)) else float("nan")
    ring = (f"PM terbaik x{best:g} ({np.nanmax(pms):.0f} deg); divergen pertama "
            f"{'tidak ada' if first_div is None else 'x%g' % first_div}; prediksi linear cocok {n_ok}/{len(C.SKALA_GAIN)}")
    cat.append("Gain roll/pitch (sudut + rate) diskalakan bersama. Ini bukan tuning otomatis; hanya peta rentang aman.")
    return CheckResult("check_sapuan_gain", "INFO", ring, angka, [ctx.savefig(fig, "sapuan_gain")], cat)


@register("check_getaran")
def check_getaran(ctx: Ctx) -> CheckResult:
    base = ctx.dyn_cfg
    angka, cat = {}, []
    diverged = []
    for vib in (0.0, 0.5, 1.0):
        r = ctx.run(Scenario(f"getaran_{vib:g}", ctx.dur(3.0), _hover_cmd), replace(base, vibration_g=vib))
        if r.diverged:
            diverged.append(f"getaran {vib:g} g: divergen ({r.reason})")
        m = r.t >= 0.5
        sd_duty = float(np.mean(np.std(r.duty[m], axis=0))) if not r.diverged else float("inf")
        sd_tilt = float(np.std(r.euler_true[m, 0])) if not r.diverged else float("inf")
        angka[f"getaran={vib:g}g_std_duty"], angka[f"getaran={vib:g}g_std_roll_deg"] = sd_duty, sd_tilt
        cat.append(f"getaran {vib:g} g: simpangan duty motor {sd_duty:.4f}, roll {sd_tilt:.3f} deg"
                   + (f" (divergen: {r.reason})" if r.diverged else ""))
    ring = (f"simpangan duty {angka['getaran=0g_std_duty']:.4f} -> {angka['getaran=1g_std_duty']:.4f} "
            "(tanpa -> 1 g getaran)")
    cat.append("Amplitudo getaran asli belum diketahui; getaran masuk ke akselerometer, gyro dimodelkan bersih.")
    if diverged:
        return CheckResult("check_getaran", "GAGAL", "; ".join(diverged), angka, [], diverged + cat)
    return CheckResult("check_getaran", "INFO", ring, angka, [], cat)


@register("check_lepas_landas")
def check_lepas_landas(ctx: Ctx) -> CheckResult:
    from aero import ground_effect_factor
    base = ctx.dyn_cfg
    geom = ctx.geom
    r_prop = geom["prop_d"] / 2000.0
    pc = ctx.plant_cfg(base)
    prop_above_ground = (geom["prop_z"] + 9.2) / 1000.0           # bidang prop di atas dasar tray saat diam
    f_ground = ground_effect_factor(prop_above_ground, r_prop)
    tr = hover_trim(pc, base.v_ocv or 3.8)
    r = ctx.run(Scenario("lepas_landas", ctx.dur(4.0), _hover_cmd, start_in_air=False), base)
    rest = (pc.mp.com_m[2] + 0.0092)
    lifted = bool(np.any(r.pos[:, 2] > rest + 0.02))
    reached = bool(not r.diverged and abs(r.pos[-1, 2] - 0.5) < 0.15)
    angka = {"faktor_efek_tanah_diam": f_ground, "duty_hover_luar": float(np.mean(tr.duty)),
             "duty_hover_di_tanah_perkiraan": float(np.mean(tr.duty)) / np.sqrt(f_ground),
             "terangkat": float(lifted), "sampai_0.5m": float(reached), "miring_maks_deg": _max_tilt(r)}
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.plot(r.t, r.pos[:, 2] - rest, label="tinggi dasar (m)")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("tinggi (m)")
    ring = (f"efek tanah x{f_ground:.2f} dorong saat diam; {'terangkat' if lifted else 'TIDAK terangkat'}, "
            f"{'sampai 0.5 m' if reached else 'belum sampai 0.5 m'}, miring maks {angka['miring_maks_deg']:.1f} deg")
    cat = ["Lepas landas dari tanah dengan pembantu ketinggian (alat uji) ke 0.5 m.",
           "Efek tanah: Cheeseman-Bennett, bidang prop setinggi prop_z + 9.2 mm (dasar tray) di atas tanah."]
    if r.diverged:
        ring = f"lepas landas DIVERGEN: {r.reason}"
        return CheckResult("check_lepas_landas", "GAGAL", ring, angka, [ctx.savefig(fig, "lepas_landas")], [ring] + cat)
    return CheckResult("check_lepas_landas", "INFO", ring, angka, [ctx.savefig(fig, "lepas_landas")], cat)
