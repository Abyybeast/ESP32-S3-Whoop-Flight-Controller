"""Terjemahan power_distribution_stock.c (mixer QUAD_FORMATION_X, config.h baris 47).

Rujukan: components/core/crazyflie/modules/src/power_distribution_stock.c, powerDistribution (baris 86).
r = (int16_t)(roll/2.0f), p = (int16_t)(pitch/2.0f); hasil di-clamp ke uint16 (limitUint16),
lalu dibatasi bawah oleh idleThrust (DEFAULT_IDLE_THRUST = 0).
"""
from __future__ import annotations

from firmware.fw_types import Control


def _trunc(x: float) -> int:
    return int(x)              # cast C ke integer: memotong ke arah nol


def _limit_uint16(x: float) -> int:
    v = _trunc(x)              # konversi float -> int32_t
    return 0 if v < 0 else 65535 if v > 65535 else v


def power_distribution(control: Control, idle_thrust: int = 0) -> tuple[int, int, int, int]:
    r = _trunc(control.roll / 2.0)
    p = _trunc(control.pitch / 2.0)
    t, y = control.thrust, control.yaw
    m = (
        _limit_uint16(t - r + p + y),
        _limit_uint16(t - r - p - y),
        _limit_uint16(t + r - p + y),
        _limit_uint16(t + r + p - y),
    )
    return tuple(max(v, idle_thrust) for v in m)
