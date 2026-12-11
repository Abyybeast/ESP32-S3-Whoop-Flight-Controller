import math

import numpy as np
import pytest

from aero import Wind
from battery import Battery
from export_geom import load_geom
from mass_props import MassProps
from motor import motor_params_from, voltage_for_omega
from physics import OMEGA, POS, QUAT, VEL, Plant, PlantConfig, layout_from


def make_cfg(mass=0.030, com=(0.0, 0.0, 0.0), r_int=0.0, r_path=0.0):
    mp = MassProps(mass, np.array(com, dtype=float), np.diag([1.5e-5, 1.5e-5, 2.8e-5]))
    return PlantConfig(mp=mp, motors=[motor_params_from()] * 4, layout=layout_from(load_geom()),
                       battery=Battery(300, r_int, r_path, fixed_ocv=3.7),
                       aero={"k_rotor_drag": 0.0, "cda_xy": 0.0, "cda_z": 0.0, "rho": 1.2},
                       wind=Wind(), z_min_m=-0.0092, prop_r_m=0.0155)


@pytest.fixture
def plant():
    return Plant(make_cfg())


@pytest.fixture
def w_h(plant):
    p = plant.cfg.motors[0]
    return math.sqrt(plant.cfg.mp.mass_kg * 9.81 / 4 / p.kt)


@pytest.fixture
def x_hover(plant, w_h):
    return plant.initial_state(pos=(0, 0, 1.0), motor_omega=[w_h] * 4)


@pytest.fixture
def duty_hover(plant, w_h):
    return np.full(4, voltage_for_omega(w_h, plant.cfg.motors[0]) / 3.7)


def test_hover_equilibrium(plant, x_hover, duty_hover):
    x, info = plant.step(0.0, x_hover, duty_hover)
    assert np.linalg.norm(info.acc_world) < 1e-3 and np.linalg.norm(info.omega_dot) < 1e-3


def test_freefall(plant):
    x0 = plant.initial_state(pos=(0, 0, 1.0))
    _, info = plant.step(0.0, x0, np.zeros(4))
    assert abs(info.acc_world[2] + 9.81) < 1e-6


def test_sign_conventions(plant, x_hover, duty_hover):
    d = duty_hover.copy(); d[[2, 3]] += 0.05            # M3+M4 kiri lebih kuat
    x1, _ = plant.step(0, x_hover, d)
    assert plant.step(0, x1, d)[1].omega_dot[0] > 0
    d = duty_hover.copy(); d[[0, 3]] += 0.05            # M1+M4 depan lebih kuat -> hidung naik
    x1, _ = plant.step(0, x_hover, d)
    assert plant.step(0, x1, d)[1].omega_dot[1] < 0
    d = duty_hover.copy(); d[[1, 3]] += 0.05            # M2+M4 (CW) lebih cepat -> yaw CCW
    assert plant.step(0, x_hover, d)[1].omega_dot[2] > 0


def test_quaternion_norm(plant, x_hover, duty_hover):
    x = plant.apply_impulse(x_hover, (200, 100, 300))
    for k in range(1000):
        x, _ = plant.step(k * 1e-3, x, duty_hover)
    assert abs(np.linalg.norm(x[QUAT]) - 1) < 1e-9


def test_ground_rest(plant):
    x = plant.initial_state(pos=(0, 0, plant.rest_height()))
    for k in range(1000):
        x, info = plant.step(k * 1e-3, x, np.zeros(4))
    assert info.on_ground and abs(x[POS][2] - plant.rest_height()) < 1e-6 and np.allclose(x[VEL], 0)


def test_rotor_drag_at_hub_gives_torque_in_wind():
    cfg = make_cfg()
    cfg.aero = {"k_rotor_drag": 0.1, "cda_xy": 0.0, "cda_z": 0.0, "rho": 1.2}
    cfg.wind = Wind(constant=(3.0, 0.0, 0.0))            # udara bergerak ke +x (depan)
    p = Plant(cfg)
    w = math.sqrt(cfg.mp.mass_kg * 9.81 / 4 / cfg.motors[0].kt)
    x = p.initial_state(pos=(0, 0, 1.0), motor_omega=[w] * 4)
    d = np.full(4, voltage_for_omega(w, cfg.motors[0]) / 3.7)
    _, info = p.step(0.0, x, d)
    assert info.omega_dot[1] > 0                         # puncak terdorong ke depan -> hidung turun (+wy)


def test_battery_current_is_duty_weighted():
    # sakelar low-side + dioda flyback: baterai hanya menyuplai saat FET menyala -> I_bat = sum(duty * i_motor)
    cfg = make_cfg(r_int=0.2, r_path=0.0)
    cfg.i_elec = 0.15
    p = Plant(cfg)
    w = math.sqrt(cfg.mp.mass_kg * 9.81 / 4 / cfg.motors[0].kt)
    x = p.initial_state(pos=(0, 0, 1.0), motor_omega=[w] * 4)
    d = np.full(4, voltage_for_omega(w, cfg.motors[0]) / 3.7)
    _, info = p.step(0.0, x, d)
    assert abs(info.i_batt - (float(np.sum(d * info.current)) + 0.15)) < 1e-9
    assert info.i_batt < float(np.sum(info.current))
