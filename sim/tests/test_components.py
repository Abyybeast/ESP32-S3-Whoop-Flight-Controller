from dataclasses import replace

import numpy as np

from aero import Gust, Wind, ground_effect_factor
from battery import Battery, soc_for_ocv
from motor import current, domega_dt, motor_params_from, steady_state, voltage_for_omega


def simulate_step_t63(p, v, dt=1e-4, t_end=0.5):
    """Euler: waktu mencapai 63% kecepatan akhir dari diam pada tegangan v."""
    w_final = steady_state(v, p)[0]
    w, t = 0.0, 0.0
    while t < t_end:
        w += domega_dt(w, v, p) * dt
        t += dt
        if w >= 0.632 * w_final:
            return t
    return float("inf")


def test_no_load_speed():
    p = replace(motor_params_from(), kq=0.0, i0=0.0)
    assert abs(steady_state(3.7, p)[0] - 3.7 / p.ke) / (3.7 / p.ke) < 1e-6


def test_steady_state_balance_and_sanity():
    p = motor_params_from()
    w, T, i = steady_state(3.7, p)
    assert abs(p.ke * i - p.kq * w ** 2 - p.ke * p.i0) < 1e-9
    assert 3.0 < T / 9.81 * 1000 < 30.0 and 0.2 < i < 3.0           # gram, A: sekadar masuk akal


def test_voltage_for_omega_inverts():
    p = motor_params_from()
    w = steady_state(3.0, p)[0]
    assert abs(voltage_for_omega(w, p) - 3.0) < 1e-6


def test_motor_time_constant_range():         # 0 -> 3.7 V, 63% kecepatan akhir
    p = motor_params_from()
    t63 = simulate_step_t63(p, 3.7)
    assert 0.010 < t63 < 0.150


def test_current_never_negative():
    p = motor_params_from()
    assert current(5000.0, 0.0, p) == 0.0


def test_battery():
    b = Battery(300, 0.15, 0.07)
    assert b.ocv(1.0) == 4.2 and abs(b.ocv(0.5) - 3.82) < 1e-9
    assert abs(b.terminal_voltage(0.5, 2.0) - (3.82 - 2.0 * 0.22)) < 1e-9 and b.terminal_voltage(0.0, 100) == 0.0
    assert abs(b.dsoc_dt(0.3) * 3600 + 1.0) < 1e-9 and Battery(300, .15, .07, fixed_ocv=3.7).dsoc_dt(2) == 0
    assert abs(soc_for_ocv(3.82) - 0.5) < 1e-9


def test_ground_effect():
    assert abs(ground_effect_factor(1e3, 0.0155) - 1) < 1e-6
    assert abs(ground_effect_factor(0.0155, 0.0155) - 1 / (1 - 1 / 16)) < 1e-9


def test_gust_shape_and_turbulence():
    w = Wind(gusts=(Gust(1.0, 0.5, (3, 0, 0)),))
    assert np.allclose(w.velocity(1.25), [3, 0, 0]) and np.allclose(w.velocity(0.9), 0) and np.allclose(w.velocity(1.6), 0)
    a, b = Wind(turb_sigma=1, seed=3), Wind(turb_sigma=1, seed=3)
    assert np.allclose(a.velocity(2.0), b.velocity(2.0)) and np.allclose(Wind().velocity(2.0), 0)
