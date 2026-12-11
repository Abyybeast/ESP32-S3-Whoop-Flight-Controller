"""Demo siap putar: skenario berskrip dijalankan oleh LiveSession (mesin yang sama dengan terbang
langsung), secepat mungkin, lalu dikembalikan sebagai rekaman untuk replay/ekspor.

Demo yang memakai bantuan ketinggian menampilkan banner "ALAT LATIHAN, bukan firmware".
"""
from __future__ import annotations

from typing import Callable

from live.kendali import Stik
from live.sesi import LiveSession, Setelan


class _Skrip:
    def __init__(self, sesi: LiveSession):
        self.s = sesi
        self.wall = 0.0

    def tahan(self, stik: Stik, detik: float) -> None:
        for _ in range(int(round(detik / 0.02))):
            self.wall += 0.02
            self.s.masukan(stik, "demo", self.wall)
            self.s.maju(0.02)


def _mulai(**setelan) -> tuple[LiveSession, _Skrip]:
    s = LiveSession(Setelan(**setelan))
    s.mulai_rekam()
    k = _Skrip(s)
    k.tahan(Stik(throttle=0.0), 0.3)          # buka kunci thrust, seperti di aplikasi
    return s, k


def _lepas_landas() -> dict:
    s, k = _mulai(bantuan_ketinggian=True)
    k.tahan(Stik(throttle=0.2), 3.5)          # z_ref 0.5 m
    return s.berhenti_rekam()


def _hover() -> dict:
    s, k = _mulai(bantuan_ketinggian=True)
    k.tahan(Stik(throttle=0.2), 5.0)
    return s.berhenti_rekam()


def _langkah_roll() -> dict:
    s, k = _mulai(bantuan_ketinggian=True)
    k.tahan(Stik(throttle=0.2), 2.5)
    k.tahan(Stik(roll=20.0 / 30.0, throttle=0.2), 1.2)      # 20 derajat
    k.tahan(Stik(throttle=0.2), 2.0)
    return s.berhenti_rekam()


def _hembusan() -> dict:
    s, k = _mulai(bantuan_ketinggian=True)
    k.tahan(Stik(throttle=0.2), 2.5)
    s.event("hembusan", arah_deg=90.0, kuat=3.0)
    k.tahan(Stik(throttle=0.2), 2.5)
    return s.berhenti_rekam()


def _imu_salah() -> dict:
    s, k = _mulai(bantuan_ketinggian=True, remap="bawaan")
    k.tahan(Stik(throttle=0.2), 3.0)
    return s.berhenti_rekam()


DEMO: dict[str, Callable[[], dict]] = {"lepas_landas": _lepas_landas, "hover": _hover, "langkah_roll": _langkah_roll,
                                        "hembusan": _hembusan, "imu_salah": _imu_salah}
JUDUL = {"lepas_landas": "takeoff", "hover": "hover", "langkah_roll": "20° roll step",
         "hembusan": "3 m/s gust", "imu_salah": "stock IMU remap"}


def buat_demo(nama: str) -> dict:
    if nama not in DEMO:
        raise ValueError(f"unknown demo: {nama} (available: {', '.join(DEMO)})")
    r = DEMO[nama]()
    r["meta"]["demo"] = nama
    r["meta"]["judul"] = JUDUL[nama]
    return r
