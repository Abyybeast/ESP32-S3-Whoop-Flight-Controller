"""Parameter fisik simulasi: nilai, rentang, satuan, sumber, dan status.

Status:
- "ukur": hasil pengukuran pengguna (misalnya dari fit_motor.py)
- "datasheet": dari datasheet/listing komponen
- "model": dari model 3D/README proyek ini
- "placeholder": perkiraan; hasil simulasi yang bergantung padanya belum pasti
"""
from __future__ import annotations

import json
from dataclasses import dataclass, replace
from pathlib import Path


@dataclass(frozen=True)
class Param:
    value: float
    lo: float
    hi: float
    satuan: str
    sumber: str
    status: str


def _p(value, lo, hi, satuan, status, sumber=""):
    return Param(float(value), float(lo), float(hi), satuan, sumber, status)


PARAMS: dict[str, Param] = {
    # Massa (g)
    "m_frame": _p(5.7, 5.5, 5.9, "g", "model", "frame.stl PLA (CLAUDE.md)"),
    "m_tray": _p(1.2, 1.1, 1.3, "g", "model", "tray.stl PLA (README)"),
    "m_cam_mount": _p(0.87, 0.8, 0.95, "g", "model", "cam_mount.stl PLA 702 mm3 (CLAUDE.md)"),
    "m_camera": _p(3.6, 3.3, 4.0, "g", "datasheet", "listing BETAFPV H01"),
    "m_battery": _p(7.5, 6.5, 8.5, "g", "placeholder", "LiPo 1S 300 mAh umum"),
    "m_motor": _p(2.1, 1.8, 2.8, "g", "placeholder", "coreless 0716 umum; 0720 ~2.6 g"),
    "m_prop": _p(0.25, 0.2, 0.35, "g", "placeholder", "prop 31 mm 4 bilah"),
    "m_fc": _p(2.6, 2.0, 3.5, "g", "placeholder", "PCB FR4 1.0 mm ~1.5 g + komponen"),
    "m_wires": _p(0.6, 0.3, 1.0, "g", "placeholder", "kabel motor, baterai, kamera"),
    "m_screws": _p(0.4, 0.2, 0.6, "g", "placeholder", "4 sekrup FC"),
    # Motor brushed
    "kv": _p(19000, 15000, 23000, "rpm/V", "placeholder", "listing coreless 0716 untuk whoop"),
    "r_motor": _p(1.0, 0.6, 1.6, "ohm", "placeholder", "hambatan lilitan"),
    "i0": _p(0.08, 0.04, 0.15, "A", "placeholder", "arus tanpa beban (gesekan)"),
    "j_rotor": _p(2.2e-8, 1.1e-8, 4.4e-8, "kg m2", "placeholder", "rotor 0.5 g r 2.5 mm + prop 31 mm"),
    "r_fet": _p(0.04, 0.03, 0.06, "ohm", "datasheet", "AO3400A Rds(on) pada Vgs ~3.3 V"),
    "r_wire_motor": _p(0.03, 0.02, 0.06, "ohm", "placeholder", "kabel motor + pad"),
    # Prop
    "ct": _p(0.12, 0.084, 0.156, "-", "placeholder", "koefisien dorong prop kecil (T = ct rho n2 D4)"),
    "cq": _p(0.012, 0.008, 0.016, "-", "placeholder", "koefisien torsi prop kecil (Q = cq rho n2 D5)"),
    "duct_factor": _p(1.0, 0.9, 1.2, "-", "placeholder", "pengaruh duct pada dorong"),
    # Baterai dan listrik
    "capacity_mah": _p(300, 300, 300, "mAh", "model", "README: 1S 300 mAh"),
    "r_int": _p(0.15, 0.08, 0.30, "ohm", "placeholder", "hambatan dalam LiPo kecil"),
    "r_path": _p(0.07, 0.05, 0.10, "ohm", "placeholder", "Q5 DMG2305UX + kabel J1"),
    "i_elec": _p(0.15, 0.10, 0.25, "A", "placeholder", "ESP32-S3 WiFi + LED + IMU"),
    "usable_fraction": _p(0.8, 0.7, 0.9, "-", "model", "kapasitas terpakai sebelum cutoff"),
    # Aerodinamika
    "k_rotor_drag": _p(0.1, 0.05, 0.2, "s/m", "placeholder", "drag rotor: F = -k T v_horizontal"),
    "cda_xy": _p(1.5e-3, 1e-3, 3e-3, "m2", "placeholder", "Cd*A samping"),
    "cda_z": _p(5e-3, 3e-3, 8e-3, "m2", "placeholder", "Cd*A atas (duct)"),
    "rho": _p(1.2, 1.15, 1.225, "kg/m3", "model", "udara"),
    # IMU
    "gyro_noise": _p(0.005, 0.005, 0.005, "deg/s/rtHz", "datasheet", "PS-MPU-6000A"),
    "acc_noise": _p(400e-6, 400e-6, 400e-6, "g/rtHz", "datasheet", "PS-MPU-6000A"),
    "gyro_bias": _p(3.0, 0.0, 20.0, "deg/s", "placeholder", "datasheet: toleransi awal +-20"),
    "mpu_thick_mm": _p(0.9, 0.9, 0.9, "mm", "datasheet", "QFN-24 4x4x0.9"),
}

_ORIGINAL = dict(PARAMS)
DATA = Path(__file__).resolve().parent / "data"
_fit_checked = False


def load_motor_fit(path: Path | None = None) -> bool:
    """Pakai hasil fit_motor.py (data/motor_fit.json) kalau ada; status jadi "ukur".

    Kalau file tidak ada, PARAMS dikembalikan ke nilai awal. Mengembalikan True kalau dipakai.
    """
    global _fit_checked
    _fit_checked = True
    path = Path(path) if path else DATA / "motor_fit.json"
    PARAMS.clear()
    PARAMS.update(_ORIGINAL)
    if not path.exists():
        return False
    data = json.loads(path.read_text(encoding="utf-8"))
    for k, v in data["params"].items():
        PARAMS[k] = replace(PARAMS[k], value=float(v), status="ukur",
                            sumber=f"fit_motor.py dari {data.get('sumber', path.name)} (rms {data.get('rms_gram', float('nan')):.2f} g)")
    return True


def get(name: str, overrides: dict | None = None) -> float:
    """Nilai parameter; `overrides` (dict nama -> nilai) menang kalau ada."""
    if not _fit_checked:
        load_motor_fit()
    if overrides and name in overrides:
        return float(overrides[name])
    return PARAMS[name].value


def placeholders() -> list[tuple[str, Param]]:
    return [(k, p) for k, p in PARAMS.items() if p.status == "placeholder"]
