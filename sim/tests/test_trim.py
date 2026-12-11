from dataclasses import replace

import numpy as np
import pytest

from battery import Battery
from tests.test_physics import make_cfg
from trim import flight_time_min, hover_trim, max_thrust


@pytest.fixture
def cfg_sym():
    c = make_cfg()
    c.battery = Battery(300, 0.15, 0.07)
    return c


@pytest.fixture
def cfg_fwd():
    c = make_cfg(com=(0.002, 0.0, 0.0))
    c.battery = Battery(300, 0.15, 0.07)
    return c


@pytest.fixture
def cfg_heavy_200g():
    c = make_cfg(mass=0.2)
    c.battery = Battery(300, 0.15, 0.07)
    return c


def test_trim_symmetric(cfg_sym):
    tr = hover_trim(cfg_sym, 3.7)
    assert np.allclose(tr.thrust_n, cfg_sym.mp.mass_kg * 9.81 / 4) and tr.feasible


def test_trim_com_forward(cfg_fwd):                 # titik berat digeser +x badan 2 mm
    tr = hover_trim(cfg_fwd, 3.7)
    assert tr.thrust_n[[0, 3]].min() > tr.thrust_n[[1, 2]].max()
    assert abs(tr.thrust_n.sum() - cfg_fwd.mp.mass_kg * 9.81) < 1e-9


def test_trim_infeasible_when_heavy(cfg_heavy_200g):
    assert not hover_trim(cfg_heavy_200g, 3.7).feasible


def test_flight_time_formula(cfg_sym):
    tr_any = hover_trim(cfg_sym, 3.7)
    prm = {"capacity_mah": 300, "usable_fraction": 0.8, "i_elec": 0.15}.get
    assert abs(flight_time_min(cfg_sym, replace(tr_any, i_total=2.85), prm) - 4.8) < 1e-9


def test_max_thrust_exceeds_hover(cfg_sym):
    T, v_bus = max_thrust(cfg_sym, 3.7)
    assert T > cfg_sym.mp.mass_kg * 9.81 and v_bus < 3.7


def test_trim_battery_current_duty_weighted(cfg_sym):
    tr = hover_trim(cfg_sym, 4.2)
    assert abs(tr.i_total - float(np.sum(tr.duty * tr.current))) < 1e-9


def test_trim_infeasible_above_max_thrust(cfg_sym):
    from trim import DUTY_MAX_FW
    assert abs(DUTY_MAX_FW - 234 / 256) < 1e-12          # MAX_THRUST 60000 -> (60000 >> 8) / 256
    tr = hover_trim(cfg_sym, 3.0)
    assert (not tr.feasible) == bool(np.max(tr.duty) > DUTY_MAX_FW)
