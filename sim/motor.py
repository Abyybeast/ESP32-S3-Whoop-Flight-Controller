"""Model motor brushed coreless + prop (model rata-rata PWM).

- Tegangan motor = duty * V_bus (dihitung di plant).
- Arus: i = max(0, (v - ke*w) / r_total). Tidak ada regen: saat PWM mati arus mengalir
  lewat dioda flyback dan tidak membalik.
- Torsi: ke*i (Kt = ke, satuan SI) melawan kq*w^2 (prop) dan ke*i0 (gesekan).
- Dorong: kt*w^2 (sudah termasuk faktor duct dan thrust_scale).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

import params


@dataclass(frozen=True)
class MotorParams:
    ke: float        # V*s/rad (= Kt, N*m/A)
    r_total: float   # ohm: lilitan + MOSFET + kabel
    i0: float        # A, arus gesekan
    j: float         # kg*m^2, rotor + prop
    kt: float        # N*s^2: T = kt*w^2
    kq: float        # N*m*s^2: Q = kq*w^2


def motor_params_from(prm: Callable[[str], float] = params.get, prop_d_m: float = 0.031,
                      thrust_scale: float = 1.0, j_scale: float = 1.0) -> MotorParams:
    four_pi2 = 4.0 * math.pi ** 2
    rho = prm("rho")
    return MotorParams(
        ke=60.0 / (2.0 * math.pi * prm("kv")),
        r_total=prm("r_motor") + prm("r_fet") + prm("r_wire_motor"),
        i0=prm("i0"),
        j=prm("j_rotor") * j_scale,
        kt=prm("ct") * rho * prop_d_m ** 4 / four_pi2 * prm("duct_factor") * thrust_scale,
        kq=prm("cq") * rho * prop_d_m ** 5 / four_pi2,
    )


def current(omega: float, v: float, p: MotorParams) -> float:
    return max(0.0, (v - p.ke * omega) / p.r_total)


def domega_dt(omega: float, v: float, p: MotorParams) -> float:
    i = current(omega, v, p)
    torque = p.ke * i - p.kq * omega * omega - (p.ke * p.i0 if omega > 0.0 else 0.0)
    if omega <= 0.0 and torque < 0.0:
        return 0.0
    return torque / p.j


def thrust(omega: float, p: MotorParams) -> float:
    return p.kt * omega * omega


def steady_state(v: float, p: MotorParams) -> tuple[float, float, float]:
    """(omega rad/s, dorong N, arus A) tunak pada tegangan motor v."""
    a = p.kq
    b = p.ke * p.ke / p.r_total
    c = p.ke * (p.i0 - v / p.r_total)
    if c >= 0.0:
        return 0.0, 0.0, current(0.0, v, p)
    if a == 0.0:
        w = -c / b
    else:
        w = (-b + math.sqrt(b * b - 4.0 * a * c)) / (2.0 * a)
    return w, thrust(w, p), current(w, v, p)


def voltage_for_omega(omega: float, p: MotorParams) -> float:
    """Tegangan motor yang dibutuhkan untuk berputar tunak pada omega."""
    if omega <= 0.0:
        return 0.0
    i = (p.kq * omega * omega + p.ke * p.i0) / p.ke
    return p.ke * omega + p.r_total * i
