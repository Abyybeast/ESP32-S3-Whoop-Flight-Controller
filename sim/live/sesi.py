"""Sesi terbang real-time di atas SimSession: masukan, watchdog, jatuh, setelan, rekaman.

- Klien mengirim stik ~50 Hz (jam dinding). Firmware hanya menerima PAKET saat ada masukan baru,
  paling sering tiap 20 ms waktu simulasi; di antaranya watchdog commander firmware berjalan
  (dihitung dalam tik simulasi, jadi gerak lambat/jeda tidak memicunya).
- Sumber masukan aktif: sumber lain hanya merebut kendali kalau masukannya tidak diam, atau kalau
  sumber aktif sudah diam > 0.5 s (jam dinding).
- Jatuh: tabrakan dunia atau |roll|/|pitch| > 120 derajat -> setiap tik paket thrust 0 sampai reset.
  State tak hingga -> reset otomatis dengan pesan (tanpa exception).
- Bantuan ketinggian (AltHelper) adalah ALAT LATIHAN, bukan firmware: throttle -> z_ref 0..2.5 m.
"""
from __future__ import annotations

import datetime as _dt
import math
import time
from collections import deque
from dataclasses import asdict, dataclass, field, replace

import numpy as np

from aero import Gust, Wind
from firmware.fw_types import AxisRemap
from firmware.stabilizer import FirmwareConfig
from live.dunia import R_DRONE, Ruang, lewat_gerbang, ruang_ke_dict, tabrakan
from physics import MOT, OMEGA, VEL
from live.kendali import Batas, Stik, stik_idle, stik_ke_cmd
from simulate import AltHelper, SimConfig, SimSession, analytic_remap

TICK = 0.001
PAKET_MIN_S = 0.020
FRAME_S = 1.0 / 60.0
SUMBER_DIAM_S = 0.5
Z_REF_MAKS = 2.5
TABRAK = {"dinding": "hit a wall", "plafon": "hit the ceiling", "gerbang": "hit a gate"}   # kode dunia.tabrakan -> teks pesan


@dataclass
class Setelan:
    skala_motor: str = "T/W 2.0"          # atau "placeholder"
    bantuan_ketinggian: bool = False
    kompensasi_baterai: bool = False
    baterai: str = "tetap"                # atau "menurun"
    remap: str = "pcb"                    # atau "bawaan"
    motor_lemah: int | None = None
    angin: tuple = (0.0, 0.0)
    turbulensi: float = 0.0
    kecepatan: float = 1.0
    jeda: bool = False
    batas: Batas = field(default_factory=Batas)


SETELAN_RESET = {"skala_motor", "baterai", "remap"}
_SKALA_CACHE: dict = {}


def _skala_tw() -> float:
    if "s" not in _SKALA_CACHE:
        from checks import skala_tw
        _SKALA_CACHE["s"] = skala_tw(SimConfig())
    return _SKALA_CACHE["s"]


def _r(v, n=4):
    return [round(float(x), n) for x in v]


class Pacer:
    """Langkah waktu simulasi dari jam dinding x kecepatan, dibatasi max_lag (tidak menumpuk)."""

    def __init__(self, clock=time.perf_counter, max_lag_s: float = 0.05):
        self.clock = clock
        self.max_lag_s = max_lag_s
        self._last = None
        self.lambat = 1.0

    def dt_sim(self, kecepatan: float) -> float:
        now = self.clock()
        if self._last is None:
            self._last = now
            return 0.0
        wall, self._last = now - self._last, now
        dt, cap = wall * kecepatan, self.max_lag_s * kecepatan
        if dt > cap:
            self.lambat = cap / dt
            return cap
        self.lambat = 1.0
        return dt


class LiveSession:
    def __init__(self, setelan: Setelan | None = None, ruang: Ruang | None = None, max_rekam_s: float = 300.0):
        self.setelan = setelan or Setelan()
        self.ruang = ruang or Ruang()
        self.max_rekam_s = max_rekam_s
        self.pesan: deque = deque(maxlen=8)
        self.sumber: str | None = None
        self._t_sumber_wall = -math.inf
        self._stik = Stik()
        self._baru = False
        self.lambat = 1.0
        self.rekam: list | None = None
        self.rekaman_terakhir: dict | None = None
        self._events: list = []
        self._kalibrasi = False
        self._reset()

    # ------------------------------------------------------------------ pembangunan sesi
    def _cfg(self) -> SimConfig:
        st = self.setelan
        fw = FirmwareConfig(remap=analytic_remap() if st.remap == "pcb" else AxisRemap.FIRMWARE_DEFAULT,
                            bat_comp=st.kompensasi_baterai)
        cfg = SimConfig(v_ocv=3.8 if st.baterai == "tetap" else None, start_soc=1.0, fw=fw)
        if st.skala_motor == "T/W 2.0":
            cfg = replace(cfg, thrust_scale=_skala_tw())
        return cfg

    def _wind(self) -> Wind:
        ax, ay = self.setelan.angin
        return Wind(constant=(float(ax), float(ay), 0.0), turb_sigma=float(self.setelan.turbulensi), seed=1)

    def _reset(self) -> None:
        self._kalibrasi = True
        # Tanpa paket selama prarol: firmware "baru menyala", thrust terkunci sampai throttle 0.
        self.sesi = SimSession(self._cfg(), start_in_air=False, wind=self._wind(), prarol_paket=False)
        self._kalibrasi = False
        self.jatuh = False
        self.alasan_jatuh = ""
        self.skor = 0
        self._t_paket = -math.inf
        self._sisa = 0.0
        self._lock_diberitahu = False
        self._terapkan_motor_lemah()
        self.alt = AltHelper(self.sesi.hover_thrust_raw())
        self._st = self.sesi.step(None)
        self._pos_lama = self._st.pos.copy()
        self._t_frame = -math.inf

    def _terapkan_motor_lemah(self) -> None:
        for i in range(4):
            self.sesi.set_motor_scale(i, 0.9 if self.setelan.motor_lemah == i else 1.0)

    def _psn(self, teks: str) -> None:
        self.pesan.append(teks)

    # ------------------------------------------------------------------ masukan dan kejadian
    def masukan(self, stik: Stik, sumber: str, now_wall: float) -> None:
        aktif_diam = now_wall - self._t_sumber_wall > SUMBER_DIAM_S
        if self.sumber is None or sumber == self.sumber or not stik_idle(stik) or aktif_diam:
            if sumber != self.sumber:
                self._psn(f"input switched to {'phone' if sumber == 'hp' else sumber}")
            self.sumber = sumber
            self._t_sumber_wall = now_wall
            self._stik = stik
            self._baru = True

    def event(self, nama: str, **p) -> None:
        s = self.sesi
        if nama == "hembusan":
            a = math.radians(float(p.get("arah_deg", 0.0)))
            k = float(p.get("kuat", 3.0))
            w = s.plant.cfg.wind
            w.gusts = tuple(w.gusts) + (Gust(s.t, 0.5, (k * math.cos(a), k * math.sin(a), 0.0)),)
            self._psn(f"gust {k:g} m/s for 0.5 s, toward {float(p.get('arah_deg', 0.0)):g}°")
        elif nama == "benturan":
            d = (500.0, 0.0, 0.0) if p.get("sumbu", "roll") == "roll" else (0.0, 500.0, 0.0)
            s.apply_impulse(d)
            self._psn(f"{p.get('sumbu', 'roll')} impulse: +500 °/s angular rate")
        elif nama == "reset":
            self._reset()
            self._psn("reset, gyro recalibrated. Lower throttle to 0 to unlock")
        else:
            raise ValueError(f"unknown event: {nama}")
        self._events.append({"t": round(s.t, 3), "nama": nama, **{k: v for k, v in p.items()}})

    def ubah_setelan(self, **kw) -> list[str]:
        notes = []
        for k, v in kw.items():
            if not hasattr(self.setelan, k):
                raise ValueError(f"unknown setting: {k}")
            if k == "batas" and isinstance(v, dict):
                v = Batas(**v)
            if k == "angin":
                v = tuple(v)
            setattr(self.setelan, k, v)
        if SETELAN_RESET & kw.keys():
            self._reset()
            notes.append("session reset, gyro recalibrated")
        else:
            if "motor_lemah" in kw:
                self._terapkan_motor_lemah()
                notes.append("weak motor: " + ("none" if self.setelan.motor_lemah is None else f"M{self.setelan.motor_lemah + 1} at 90%"))
            if "angin" in kw:
                self.sesi.plant.cfg.wind.constant = (float(self.setelan.angin[0]), float(self.setelan.angin[1]), 0.0)
                notes.append(f"steady wind x {self.setelan.angin[0]:g}, y {self.setelan.angin[1]:g} m/s")
            if "turbulensi" in kw:
                old = self.sesi.plant.cfg.wind
                nw = self._wind()
                nw.gusts = old.gusts
                self.sesi.plant.cfg.wind = nw
                notes.append(f"turbulence σ {self.setelan.turbulensi:g} m/s")
            if "kompensasi_baterai" in kw:
                self.sesi.fw.cfg.bat_comp = bool(self.setelan.kompensasi_baterai)
                self.alt = AltHelper(self.sesi.hover_thrust_raw())
                notes.append("battery compensation " + ("on" if self.setelan.kompensasi_baterai else "off"))
            if "bantuan_ketinggian" in kw:
                notes.append("altitude assist " + ("on" if self.setelan.bantuan_ketinggian else "off"))
            if "kecepatan" in kw:
                notes.append(f"simulation speed {self.setelan.kecepatan:g}×")
            if "jeda" in kw:
                notes.append("paused" if self.setelan.jeda else "resumed")
            if "batas" in kw:
                notes.append("stick limits changed")
        for n in notes:
            self._psn(n)
        return notes

    # ------------------------------------------------------------------ jalannya waktu
    def maju(self, dt_sim: float) -> None:
        self._sisa += dt_sim
        n = int(self._sisa / TICK + 1e-9)
        self._sisa -= n * TICK
        for _ in range(n):
            self._tik()

    def _paket(self) -> tuple | None:
        s = self.sesi
        if self.jatuh:
            return (0.0, 0.0, 0.0, 0)
        if not self._baru or s.t - self._t_paket < PAKET_MIN_S - 1e-9:
            return None
        roll, pitch, yaw, thr = stik_ke_cmd(self._stik, self.setelan.batas)
        if self.setelan.bantuan_ketinggian:
            thr = self.alt.thrust(self._stik.throttle * Z_REF_MAKS, s.x[2], s.x[5]) if self._stik.throttle > 0.02 else 0
        self._baru = False
        self._t_paket = s.t
        return (roll, pitch, yaw, thr)

    def _tik(self) -> None:
        cmd = self._paket()
        st = self.sesi.step(cmd)
        if not np.all(np.isfinite(self.sesi.x)):
            self._psn("non-finite state (simulation diverged), session reset")
            self._reset()
            return
        if self.jatuh:
            self._batasi_ruang()
        self._st = st
        if cmd is not None and cmd[3] > 0 and not self.jatuh and self.sesi.fw.commander.thrust_locked:
            if not self._lock_diberitahu:
                self._psn("thrust locked, lower throttle to 0 first")
                self._lock_diberitahu = True
        elif cmd is not None and cmd[3] == 0:
            self._lock_diberitahu = False
        if not self.jatuh:
            alasan = tabrakan(self.ruang, st.pos)
            if alasan is None and (abs(st.euler_true[0]) > 120 or abs(st.euler_true[1]) > 120):
                alasan = f"flipped (roll {st.euler_true[0]:.0f}°, pitch {st.euler_true[1]:.0f}°)"
            if alasan:
                self.jatuh = True
                self.alasan_jatuh = alasan
                if not alasan.startswith("flipped"):
                    self._hentikan_di_tabrakan()
                self._psn(f"crashed: {TABRAK.get(alasan, alasan)}. Press R to reset")
            else:
                g = lewat_gerbang(self.ruang, self._pos_lama, st.pos)
                if g is not None:
                    self.skor += 1
                    self._psn(f"passed gate {g + 1} (score {self.skor})")
        self._pos_lama = st.pos
        if self.rekam is not None:
            if st.t - self._t_frame >= FRAME_S - 1e-9:
                self.rekam.append(self._frame())
                self._t_frame = st.t
            if st.t - self._t_rekam0 >= self.max_rekam_s:
                self.berhenti_rekam()
                self._psn(f"recording stopped at the {self.max_rekam_s:g} s limit")

    def _hentikan_di_tabrakan(self) -> None:
        """Tabrakan dinding/plafon/gerbang: drone berhenti di titik kontak dan prop berhenti (menghantam),
        lalu jatuh. Tidak menembus dinding/plafon."""
        x = self.sesi.x
        x[VEL] = 0.0
        x[OMEGA] = 0.0
        x[MOT] = 0.0
        self._batasi_ruang()

    def _batasi_ruang(self) -> None:
        """Jaga titik berat di dalam ruangan (dipanggil tiap tik selama jatuh); kecepatan ke luar dinolkan."""
        x = self.sesi.x
        L, W, H = self.ruang.ukuran
        m = R_DRONE + 1e-3
        for i, half in ((0, L / 2), (1, W / 2)):
            if abs(x[i]) > half - m:
                x[i] = math.copysign(half - m, x[i])
                if x[3 + i] * x[i] > 0:
                    x[3 + i] = 0.0
        if x[2] > H - m:
            x[2] = H - m
            x[5] = min(0.0, x[5])

    # ------------------------------------------------------------------ keluaran
    def _watchdog(self) -> str:
        c = self.sesi.fw.cmd_store
        age = c.umur_ms(self.sesi.fw.ms)
        return "mati" if age > c.shutdown_ms else "diratakan" if age > c.stabilize_ms else "normal"

    def banner(self) -> list[str]:
        b = []
        if self.setelan.skala_motor == "T/W 2.0":
            b.append(f"Motors: placeholder scaled ×{_skala_tw():.2f} (T/W 2.0)")
        else:
            b.append("Motors: raw placeholder, cannot hover")
        if self.setelan.bantuan_ketinggian:
            b.append("Altitude assist: training aid, not in the firmware")
        b.append("IMU axes: datasheet assumption")
        if self.setelan.remap == "bawaan":
            b.append("IMU remap: stock ESP-Drone code (wrong for this board)")
        return b

    def _frame(self) -> dict:
        st = self._st
        return {"t": round(st.t, 4), "pos": _r(st.pos), "quat": _r(st.quat), "rpy": _r(st.euler_true, 2),
                "rpy_est": _r(st.euler_est, 2), "omega_motor": _r(st.motor_omega, 1), "thrust": _r(st.thrust, 5),
                "duty": _r(st.duty, 4), "v_bus": round(st.v_bus, 3), "v_bat_fw": round(st.v_bat_fw, 3),
                "i_batt": round(st.i_batt, 3), "wind": _r(st.wind, 3), "jatuh": self.jatuh, "skor": self.skor,
                "watchdog": self._watchdog()}

    def snapshot(self) -> dict:
        d = self._frame()
        d.update({"alasan_jatuh": self.alasan_jatuh, "sumber": self.sumber, "banner": self.banner(),
                  "pesan": list(self.pesan), "lambat": round(self.lambat, 3), "rekam": self.rekam is not None,
                  "bantuan": self.setelan.bantuan_ketinggian, "kalibrasi": self._kalibrasi,
                  "jeda": self.setelan.jeda, "kecepatan": self.setelan.kecepatan})
        return d

    def mulai_rekam(self) -> None:
        self.rekam = []
        self._events = []
        self._t_rekam0 = self.sesi.t
        self._t_frame = -math.inf
        self._psn("recording started")

    def berhenti_rekam(self) -> dict:
        frames = self.rekam or []
        st = asdict(self.setelan)
        self.rekaman_terakhir = {
            "meta": {"banner": self.banner(), "setelan": st, "ruang": ruang_ke_dict(self.ruang),
                     "dibuat": _dt.datetime.now().isoformat(timespec="seconds")},
            "frames": frames, "events": list(self._events)}
        self.rekam = None
        self._psn(f"recording finished: {len(frames)} frames")
        return self.rekaman_terakhir
