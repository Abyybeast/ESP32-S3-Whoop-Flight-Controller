"""Pemetaan stik (ternormalisasi) -> perintah aplikasi ESP-Drone (roll, pitch, yaw_rate, thrust).

Satu-satunya tempat pemetaan ini; browser hanya mengirim stik -1..1. Tanda diuji dengan
simulasi (tests/test_live_kendali.py):
- stik roll kanan (+)  -> roll + (sisi kanan turun) -> drone bergerak ke kanan (-y badan)
- stik pitch maju (+)  -> pitch NEGATIF, karena di firmware pitch + = hidung naik
  (sensfusion6: pitch = asin(gx)) -> hidung turun -> drone bergerak maju
- stik yaw kanan (+)   -> yaw aplikasi +; commander membaliknya ("legacy rate input is
  inverted") -> berputar searah jarum jam dilihat dari atas
- throttle 0..1        -> thrust 0..max_thrust (tidak kembali ke tengah)
Batas bawaan mirip klien Crazyflie: 30 derajat, 200 derajat/s, 60000 (usulan, bisa diubah).
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Batas:
    max_sudut_deg: float = 30.0
    max_yaw_dps: float = 200.0
    max_thrust: int = 60000
    expo: float = 0.0


@dataclass
class Stik:
    roll: float = 0.0        # -1..1, kanan +
    pitch: float = 0.0       # -1..1, maju +
    yaw: float = 0.0         # -1..1, kanan +
    throttle: float = 0.0    # 0..1


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def expo(v: float, e: float) -> float:
    return (1.0 - e) * v + e * v ** 3


def stik_idle(s: Stik) -> bool:
    return abs(s.roll) < 0.05 and abs(s.pitch) < 0.05 and abs(s.yaw) < 0.05 and s.throttle < 0.02


def stik_ke_cmd(s: Stik, b: Batas = Batas()) -> tuple[float, float, float, int]:
    r = expo(_clamp(s.roll, -1.0, 1.0), b.expo)
    p = expo(_clamp(s.pitch, -1.0, 1.0), b.expo)
    y = expo(_clamp(s.yaw, -1.0, 1.0), b.expo)
    th = _clamp(s.throttle, 0.0, 1.0)
    return (r * b.max_sudut_deg, -p * b.max_sudut_deg, y * b.max_yaw_dps, int(round(th * b.max_thrust)))
