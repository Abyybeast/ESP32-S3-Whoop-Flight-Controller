"""Plant benda kaku 6 derajat kebebasan: motor brushed, baterai, aero, angin, tanah.

State (np.ndarray, NX = 18):
  POS 0:3   posisi titik berat, dunia (m, z atas)
  VEL 3:6   kecepatan titik berat, dunia (m/s)
  QUAT 6:10 kuaternion badan->dunia (w, x, y, z)
  OMEGA 10:13 kecepatan sudut, badan (rad/s)
  MOT 13:17 kecepatan rotor M1..M4 (rad/s)
  SOC 17    state of charge baterai (0..1)

Badan: x depan, y kiri, z atas. Spin +1 = CCW dilihat dari atas.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from aero import Wind, body_drag, ground_effect_factor, rotor_drag
from battery import Battery
from geom_frames import model_to_body
from mass_props import MassProps
from motor import MotorParams

POS, VEL, QUAT, OMEGA, MOT = slice(0, 3), slice(3, 6), slice(6, 10), slice(10, 13), slice(13, 17)
SOC = 17
NX = 18
G = 9.81


def cross3(a, b) -> np.ndarray:
    """Perkalian silang 3D skalar (jauh lebih cepat dari versi numpy umum untuk vektor 3 elemen)."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


@dataclass
class MotorLayout:
    pos_body_m: np.ndarray            # (4, 3) titik dorong M1..M4, relatif pusat board
    spin: tuple = (+1, -1, +1, -1)


def layout_from(geom: dict, spin=(+1, -1, +1, -1)) -> MotorLayout:
    mo, z = geom["mo"], geom["prop_z"]
    model = np.array([[mo, mo, z], [mo, -mo, z], [-mo, -mo, z], [-mo, mo, z]])   # M1 depan-kanan ... M4 depan-kiri
    return MotorLayout(pos_body_m=model_to_body(model) / 1000.0, spin=tuple(spin))


@dataclass
class PlantConfig:
    mp: MassProps
    motors: list
    layout: MotorLayout
    battery: Battery
    aero: dict
    wind: Wind
    z_min_m: float
    prop_r_m: float
    i_elec: float = 0.0               # arus elektronik (ESP32, IMU, LED), ikut menarik baterai


@dataclass
class StepInfo:
    thrust: np.ndarray
    current: np.ndarray
    v_bus: float
    acc_world: np.ndarray
    omega_dot: np.ndarray
    on_ground: bool = False
    i_batt: float = 0.0               # arus dari baterai: sum(duty * i_motor) + i_elec


def quat_to_rot(q) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


class Plant:
    def __init__(self, cfg: PlantConfig):
        self.cfg = cfg
        self.m = cfg.mp.mass_kg
        self.J = np.asarray(cfg.mp.inertia_kgm2, dtype=float)
        self.J_inv = np.linalg.inv(self.J)
        self.com = np.asarray(cfg.mp.com_m, dtype=float)
        self.arm = cfg.layout.pos_body_m - self.com          # lengan motor relatif titik berat
        self.spin = np.array(cfg.layout.spin, dtype=float)
        self.motors: list[MotorParams] = list(cfg.motors)
        self._last_i = cfg.i_elec

    def rest_height(self) -> float:
        """Tinggi titik berat saat drone diam di tanah (titik terendah menyentuh z = 0)."""
        return float(self.com[2] - self.cfg.z_min_m)

    def initial_state(self, pos=(0.0, 0.0, 0.0), soc=1.0, motor_omega=None) -> np.ndarray:
        x = np.zeros(NX)
        x[POS] = pos
        x[QUAT] = (1.0, 0.0, 0.0, 0.0)
        if motor_omega is not None:
            x[MOT] = motor_omega
        x[SOC] = soc
        return x

    def apply_impulse(self, x: np.ndarray, d_omega_body_dps) -> np.ndarray:
        x = x.copy()
        x[OMEGA] += np.radians(d_omega_body_dps)
        return x

    def _derivs(self, t, x, duty, v_bus):
        R = quat_to_rot(x[QUAT])
        omega = x[OMEGA]
        thrusts = np.empty(4)
        currents = np.empty(4)
        dmot = np.empty(4)
        yaw_react = 0.0
        h_rot = 0.0
        for k in range(4):
            p = self.motors[k]
            w = x[13 + k]
            if w < 0.0:
                w = 0.0
            v = duty[k] * v_bus
            i = (v - p.ke * w) / p.r_total
            if i < 0.0:
                i = 0.0
            tq = p.ke * i - p.kq * w * w - (p.ke * p.i0 if w > 0.0 else 0.0)
            dmot[k] = 0.0 if (w <= 0.0 and tq < 0.0) else tq / p.j
            h_prop = x[2] + R[2] @ self.arm[k]
            thrusts[k] = p.kt * w * w * ground_effect_factor(h_prop, self.cfg.prop_r_m)
            currents[k] = i
            yaw_react -= self.spin[k] * p.ke * i
            h_rot += self.spin[k] * p.j * w
        T = thrusts.sum()
        aero = self.cfg.aero
        v_air_b = R.T @ (x[VEL] - self.cfg.wind.velocity(t))
        f_b = np.array([0.0, 0.0, T])
        tau = np.zeros(3)
        if aero.get("k_rotor_drag", 0.0):
            # Drag rotor bekerja di hub tiap rotor (bidang prop), jadi juga memberi torsi.
            for k in range(4):
                fk = rotor_drag(v_air_b, thrusts[k], aero["k_rotor_drag"])
                f_b += fk
                tau += cross3(self.arm[k], fk)
        if aero.get("cda_xy", 0.0) or aero.get("cda_z", 0.0):
            f_b += body_drag(v_air_b, aero["rho"], aero["cda_xy"], aero["cda_z"])
        acc = R @ f_b / self.m
        acc[2] -= G
        for k in range(4):
            ax, ay, _ = self.arm[k]
            tau[0] += ay * thrusts[k]
            tau[1] -= ax * thrusts[k]
        tau[2] += yaw_react
        tau -= np.array([omega[1] * h_rot, -omega[0] * h_rot, 0.0])   # giroskopik rotor: w x (0, 0, h)
        omega_dot = self.J_inv @ (tau - cross3(omega, self.J @ omega))
        qw, qx, qy, qz = x[QUAT]
        wx, wy, wz = omega
        dq = 0.5 * np.array([-qx * wx - qy * wy - qz * wz, qw * wx + qy * wz - qz * wy,
                             qw * wy - qx * wz + qz * wx, qw * wz + qx * wy - qy * wx])
        # Sakelar low-side + dioda flyback: baterai hanya menyuplai saat FET menyala.
        i_total = float(np.dot(duty, currents)) + self.cfg.i_elec
        dx = np.empty(NX)
        dx[POS] = x[VEL]
        dx[VEL] = acc
        dx[QUAT] = dq
        dx[OMEGA] = omega_dot
        dx[MOT] = dmot
        dx[SOC] = self.cfg.battery.dsoc_dt(i_total)
        return dx, thrusts, currents, acc, omega_dot

    def step(self, t: float, x: np.ndarray, duty, dt: float = 1e-3) -> tuple[np.ndarray, StepInfo]:
        duty = np.clip(np.asarray(duty, dtype=float), 0.0, 1.0)
        v_bus = self.cfg.battery.terminal_voltage(x[SOC], self._last_i)
        k1, thr, cur, acc, wdot = self._derivs(t, x, duty, v_bus)
        k2 = self._derivs(t + dt / 2, x + dt / 2 * k1, duty, v_bus)[0]
        k3 = self._derivs(t + dt / 2, x + dt / 2 * k2, duty, v_bus)[0]
        k4 = self._derivs(t + dt, x + dt * k3, duty, v_bus)[0]
        xn = x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        xn[QUAT] /= np.linalg.norm(xn[QUAT])
        np.maximum(xn[MOT], 0.0, out=xn[MOT])
        on_ground = False
        rest = self.rest_height()
        if xn[2] <= rest:
            xn[2] = rest
            xn[VEL] = 0.0
            xn[OMEGA] = 0.0
            on_ground = True
            if x[2] <= rest + 1e-12:
                acc = np.zeros(3)
        i_batt = float(np.dot(duty, cur)) + self.cfg.i_elec
        self._last_i = i_batt
        return xn, StepInfo(thr, cur, v_bus, acc, wdot, on_ground, i_batt)
