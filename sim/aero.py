"""Aerodinamika sederhana dan angin."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


def ground_effect_factor(h_m: float, r_m: float) -> float:
    """Cheeseman-Bennett: T_IGE/T = 1 / (1 - (r/(4h))^2), h dibatasi >= r/2."""
    h = max(h_m, r_m / 2.0)
    return 1.0 / (1.0 - (r_m / (4.0 * h)) ** 2)


def rotor_drag(v_air_body: np.ndarray, thrust_total: float, k: float) -> np.ndarray:
    """Drag rotor (blade flapping/induced): sebanding dengan dorong dan kecepatan horizontal badan."""
    return np.array([-k * thrust_total * v_air_body[0], -k * thrust_total * v_air_body[1], 0.0])


def body_drag(v_air_body: np.ndarray, rho: float, cda_xy: float, cda_z: float) -> np.ndarray:
    vx, vy, vz = v_air_body
    q = 0.5 * rho
    return np.array([-q * cda_xy * vx * abs(vx), -q * cda_xy * vy * abs(vy), -q * cda_z * vz * abs(vz)])


@dataclass(frozen=True)
class Gust:
    t0: float
    duration: float
    amplitude: tuple   # m/s, kerangka dunia


@dataclass
class Wind:
    constant: tuple = (0.0, 0.0, 0.0)
    gusts: tuple = ()
    turb_sigma: float = 0.0
    turb_tau: float = 0.5
    seed: int = 0
    _turb: np.ndarray | None = field(default=None, init=False, repr=False)

    _DT = 1e-3
    _T_LEN = 120.0

    def __post_init__(self):
        if self.turb_sigma > 0.0:
            n = int(self._T_LEN / self._DT) + 1
            rng = np.random.default_rng(self.seed)
            a = math.exp(-self._DT / self.turb_tau)
            b = self.turb_sigma * math.sqrt(1.0 - a * a)
            noise = rng.standard_normal((n, 3))
            x = np.zeros((n, 3))
            x[0] = self.turb_sigma * noise[0]
            for k in range(1, n):
                x[k] = a * x[k - 1] + b * noise[k]
            self._turb = x

    def velocity(self, t: float) -> np.ndarray:
        v = np.array(self.constant, dtype=float)
        for g in self.gusts:
            if g.t0 <= t <= g.t0 + g.duration:
                v = v + np.asarray(g.amplitude, dtype=float) * 0.5 * (1.0 - math.cos(2.0 * math.pi * (t - g.t0) / g.duration))
        if self._turb is not None:
            k = min(int(t / self._DT), len(self._turb) - 2)
            f = t / self._DT - k
            v = v + (1.0 - f) * self._turb[k] + f * self._turb[k + 1]
        return v
