"""Terjemahan pid.c (ESP-Drone / Crazyflie).

Rujukan: components/core/crazyflie/modules/src/pid.c (pidInit 33, pidUpdate 56,
pidSetIntegralLimit 104, pidReset 109, pidSetError 117, pidSetDesired 122).
DEFAULT_PID_INTEGRATION_LIMIT 5000, DEFAULT_PID_OUTPUT_LIMIT 0 (pid.h).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from firmware.filter_lpf2p import Lpf2p

DEFAULT_PID_INTEGRATION_LIMIT = 5000.0
DEFAULT_PID_OUTPUT_LIMIT = 0.0


@dataclass
class PidObject:
    desired: float = 0.0
    error: float = 0.0
    prev_error: float = 0.0
    integ: float = 0.0
    deriv: float = 0.0
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    out_p: float = 0.0
    out_i: float = 0.0
    out_d: float = 0.0
    i_limit: float = DEFAULT_PID_INTEGRATION_LIMIT
    output_limit: float = DEFAULT_PID_OUTPUT_LIMIT
    dt: float = 0.0
    enable_d_filter: bool = False
    d_filter: Lpf2p | None = None


def pid_init(pid: PidObject, desired: float, kp: float, ki: float, kd: float, dt: float,
             sampling_rate: float, cutoff_freq: float, enable_d_filter: bool) -> None:
    pid.error = 0.0
    pid.prev_error = 0.0
    pid.integ = 0.0
    pid.deriv = 0.0
    pid.desired = desired
    pid.kp, pid.ki, pid.kd = kp, ki, kd
    pid.i_limit = DEFAULT_PID_INTEGRATION_LIMIT
    pid.output_limit = DEFAULT_PID_OUTPUT_LIMIT
    pid.dt = dt
    pid.enable_d_filter = bool(enable_d_filter)
    if pid.enable_d_filter:
        pid.d_filter = Lpf2p(sampling_rate, cutoff_freq)


def _constrain(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def pid_update(pid: PidObject, measured: float, update_error: bool) -> float:
    output = 0.0
    if update_error:
        pid.error = pid.desired - measured
    pid.out_p = pid.kp * pid.error
    output += pid.out_p
    deriv = (pid.error - pid.prev_error) / pid.dt
    pid.deriv = pid.d_filter.apply(deriv) if pid.enable_d_filter else deriv
    if math.isnan(pid.deriv):
        pid.deriv = 0.0
    pid.out_d = pid.kd * pid.deriv
    output += pid.out_d
    pid.integ += pid.error * pid.dt
    if pid.i_limit != 0:
        pid.integ = _constrain(pid.integ, -pid.i_limit, pid.i_limit)
    pid.out_i = pid.ki * pid.integ
    output += pid.out_i
    if pid.output_limit != 0:
        output = _constrain(output, -pid.output_limit, pid.output_limit)
    pid.prev_error = pid.error
    return output


def pid_set_integral_limit(pid: PidObject, limit: float) -> None:
    pid.i_limit = limit


def pid_reset(pid: PidObject) -> None:
    pid.error = 0.0
    pid.prev_error = 0.0
    pid.integ = 0.0
    pid.deriv = 0.0


def pid_set_error(pid: PidObject, error: float) -> None:
    pid.error = error


def pid_set_desired(pid: PidObject, desired: float) -> None:
    pid.desired = desired
