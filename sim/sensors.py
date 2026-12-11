"""Model MPU-6050 di posisi dan orientasi U3 yang sebenarnya (sisi bawah PCB).

Keluaran = nilai REGISTER chip (int16), sama seperti yang dibaca firmware lewat I2C:
- gaya spesifik di U3: R^T (a_dunia + g z) + w' x r + w x (w x r), r = posisi U3 - titik berat
- rotasi ke kerangka chip (kolom axes_body = sumbu chip di kerangka badan)
- skala 32768/2000 LSB per derajat/s (+-2000) dan 2048 LSB/g (+-16 g)
- DLPF 42 Hz (Butterworth orde 2 pada 1 kHz, seperti DLPF_CFG=3 untuk target S2-Drone)
- noise density * sqrt(1.57 * 42 Hz), bias gyro tetap berarah acak (seed)
- getaran opsional: sinus di frekuensi putar rata-rata rotor, amplitudo vibration_g
- kuantisasi dan clamp int16
"""
from __future__ import annotations

import math
from typing import Callable

import numpy as np

import params
from firmware.filter_lpf2p import Lpf2p
from physics import MOT, OMEGA, QUAT, StepInfo, cross3, quat_to_rot

G = 9.81
GYRO_LSB_PER_DPS = 32768.0 / 2000.0
ACC_LSB_PER_G = 32768.0 / 16.0
DLPF_HZ = 42.0


def _int16(v: float) -> int:
    r = int(round(v))
    return -32768 if r < -32768 else 32767 if r > 32767 else r


class Mpu6050Model:
    def __init__(self, axes_body: np.ndarray, pos_body_m: np.ndarray, prm: Callable[[str], float] = params.get,
                 noise: bool = True, seed: int = 0, vibration_g: float = 0.0):
        self.CT = np.asarray(axes_body, dtype=float).T      # badan -> chip
        self.pos = np.asarray(pos_body_m, dtype=float)
        self.noise = noise
        self.rng = np.random.default_rng(seed)
        bw = math.sqrt(1.57 * DLPF_HZ)
        self.sigma_g = prm("gyro_noise") * bw               # derajat/s
        self.sigma_a = prm("acc_noise") * bw                # g
        d = self.rng.standard_normal(3)
        self.bias_g = prm("gyro_bias") * d / np.linalg.norm(d)
        self.vibration_g = vibration_g
        self.vib_phase = 0.0
        self.lpf_g = [Lpf2p(1000.0, DLPF_HZ) for _ in range(3)]
        self.lpf_a = [Lpf2p(1000.0, DLPF_HZ) for _ in range(3)]
        self.started = False

    def sample(self, x: np.ndarray, info: StepInfo, com_m: np.ndarray) -> tuple[tuple, tuple]:
        R = quat_to_rot(x[QUAT])
        w = x[OMEGA]
        r = self.pos - np.asarray(com_m)
        acc_w = np.asarray(info.acc_world, dtype=float).copy()
        acc_w[2] += G
        f_body = R.T @ acc_w + cross3(info.omega_dot, r) + cross3(w, cross3(w, r))
        gyro_chip = self.CT @ np.degrees(w) + self.bias_g
        acc_chip = self.CT @ (f_body / G)
        if self.vibration_g > 0.0:
            f_rot = float(np.mean(x[MOT])) / (2.0 * math.pi)
            self.vib_phase += 2.0 * math.pi * f_rot * 1e-3
            acc_chip = acc_chip + self.vibration_g * math.sin(self.vib_phase) * np.array([0.3, 0.3, 1.0])
        if self.noise:
            gyro_chip = gyro_chip + self.sigma_g * self.rng.standard_normal(3)
            acc_chip = acc_chip + self.sigma_a * self.rng.standard_normal(3)
        if not self.started:            # chip sudah berjalan sebelum simulasi: isi filter ke nilai awal
            for i in range(3):
                self.lpf_g[i].reset(gyro_chip[i])
                self.lpf_a[i].reset(acc_chip[i])
            self.started = True
        g = tuple(_int16(self.lpf_g[i].apply(gyro_chip[i]) * GYRO_LSB_PER_DPS) for i in range(3))
        a = tuple(_int16(self.lpf_a[i].apply(acc_chip[i]) * ACC_LSB_PER_G) for i in range(3))
        return g, a
