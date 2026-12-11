"""Trim hover: dorong, kecepatan, duty, dan arus tiap motor saat melayang diam."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np

import params
from firmware.motors import ratio_to_duty
from motor import current, steady_state, voltage_for_omega
from physics import G, PlantConfig

# Duty maksimum yang bisa diminta firmware tanpa kompensasi: MAX_THRUST 60000 -> (60000 >> 8) / 256.
DUTY_MAX_FW = ratio_to_duty(60000, 4.0, False)


@dataclass
class Trim:
    thrust_n: np.ndarray
    omega: np.ndarray
    duty: np.ndarray
    current: np.ndarray
    i_total: float          # arus baterai dari motor: sum(duty * i_motor), tanpa elektronik
    v_bus: float
    feasible: bool


def _arm(cfg: PlantConfig) -> np.ndarray:
    return cfg.layout.pos_body_m - np.asarray(cfg.mp.com_m)


def hover_trim(cfg: PlantConfig, v_ocv: float) -> Trim:
    """Dorong per motor agar gaya dan ketiga torsi seimbang, lalu duty pada tegangan v_ocv."""
    arm = _arm(cfg)
    spin = np.array(cfg.layout.spin, dtype=float)
    ms = cfg.motors
    A = np.array([
        np.ones(4),
        arm[:, 1],                       # torsi roll = sum(y * T)
        -arm[:, 0],                      # torsi pitch = -sum(x * T)
        [spin[k] * ms[k].kq / ms[k].kt for k in range(4)],
    ])
    b = np.array([cfg.mp.mass_kg * G, 0.0, 0.0, -sum(spin[k] * ms[k].ke * ms[k].i0 for k in range(4))])
    T = np.linalg.solve(A, b)
    feasible = bool(np.all(T > 0))
    T_pos = np.maximum(T, 0.0)
    omega = np.array([np.sqrt(T_pos[k] / ms[k].kt) for k in range(4)])
    v_mot = np.array([voltage_for_omega(omega[k], ms[k]) for k in range(4)])
    cur = np.array([current(omega[k], v_mot[k], ms[k]) for k in range(4)])
    r = cfg.battery.r_int + cfg.battery.r_path
    v_bus = v_ocv
    for _ in range(50):
        duty = np.minimum(v_mot / v_bus, 1.0)
        v_bus = max(1e-6, v_ocv - (float(np.dot(duty, cur)) + cfg.i_elec) * r)
    duty = v_mot / v_bus
    feasible = feasible and bool(np.all(duty <= DUTY_MAX_FW))
    return Trim(T, omega, duty, cur, float(np.dot(duty, cur)), float(v_bus), feasible)


def max_thrust(cfg: PlantConfig, v_ocv: float) -> tuple[float, float]:
    """Dorong total (N) dan v_bus saat semua motor duty 100%, termasuk sag baterai."""
    r = cfg.battery.r_int + cfg.battery.r_path
    v_bus = v_ocv
    for _ in range(50):
        res = [steady_state(v_bus, p) for p in cfg.motors]
        i_tot = sum(s[2] for s in res) + cfg.i_elec
        v_bus = 0.5 * v_bus + 0.5 * max(0.0, v_ocv - i_tot * r)
    res = [steady_state(v_bus, p) for p in cfg.motors]
    return float(sum(s[1] for s in res)), float(v_bus)


def flight_time_min(cfg: PlantConfig, trim: Trim, prm: Callable[[str], float] = params.get) -> float:
    """Perkiraan waktu hover (menit) dari kapasitas terpakai dan arus hover + elektronik."""
    cap_ah = prm("capacity_mah") / 1000.0 * prm("usable_fraction")
    return cap_ah / (trim.i_total + prm("i_elec")) * 60.0
