"""Model baterai LiPo 1S: OCV(SoC) + hambatan dalam + hambatan jalur (Q5, kabel J1)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np

import params

OCV_TABLE = [(0.00, 3.00), (0.05, 3.45), (0.10, 3.68), (0.20, 3.74), (0.30, 3.77), (0.40, 3.79),
             (0.50, 3.82), (0.60, 3.87), (0.70, 3.92), (0.80, 3.98), (0.90, 4.06), (1.00, 4.20)]
_SOC = np.array([s for s, _ in OCV_TABLE])
_V = np.array([v for _, v in OCV_TABLE])


@dataclass
class Battery:
    capacity_mah: float
    r_int: float
    r_path: float
    fixed_ocv: float | None = None   # kalau diisi: tegangan tanpa beban tetap, SoC tidak berkurang

    def ocv(self, soc: float) -> float:
        if self.fixed_ocv is not None:
            return self.fixed_ocv
        return float(np.interp(soc, _SOC, _V))

    def terminal_voltage(self, soc: float, i_total: float) -> float:
        """Tegangan VBAT di papan (>= 0)."""
        return max(0.0, self.ocv(soc) - i_total * (self.r_int + self.r_path))

    def dsoc_dt(self, i_total: float) -> float:
        if self.fixed_ocv is not None:
            return 0.0
        return -i_total / (self.capacity_mah * 3.6)


def battery_from(prm: Callable[[str], float] = params.get, fixed_ocv: float | None = None) -> Battery:
    return Battery(prm("capacity_mah"), prm("r_int"), prm("r_path"), fixed_ocv)


def soc_for_ocv(v: float) -> float:
    return float(np.interp(v, _V, _SOC))
