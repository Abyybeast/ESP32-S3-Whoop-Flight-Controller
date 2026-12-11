"""Tipe data bersama antara terjemahan firmware dan simulator.

Nama file `fw_types` (bukan `types`) supaya tidak menabrak modul standar Python.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from itertools import permutations, product


@dataclass
class Axis3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class Attitude:
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


@dataclass
class Mode:
    """Mode setpoint per sumbu: "disable" | "abs" | "velocity" (stabilizer_types.h stab_mode_t)."""
    x: str = "disable"
    y: str = "disable"
    z: str = "disable"
    roll: str = "abs"
    pitch: str = "abs"
    yaw: str = "velocity"


@dataclass
class Setpoint:
    attitude: Attitude = field(default_factory=Attitude)        # derajat
    attitude_rate: Attitude = field(default_factory=Attitude)   # derajat/s
    thrust: float = 0.0                                         # 0..65535
    mode: Mode = field(default_factory=Mode)


@dataclass
class SensorData:
    gyro: Axis3 = field(default_factory=Axis3)    # derajat/s
    acc: Axis3 = field(default_factory=Axis3)     # g


@dataclass
class State:
    attitude: Attitude = field(default_factory=Attitude)   # derajat, konvensi sensfusion6


@dataclass
class Control:
    roll: int = 0
    pitch: int = 0
    yaw: int = 0
    thrust: float = 0.0


@dataclass(frozen=True)
class AxisRemap:
    """Pemetaan REGISTER chip MPU-6050 (x, y, z) -> sumbu firmware: out[i] = sign[i] * v[perm[i]].

    Menggantikan sensors_mpu6050_hm5883L_ms5611.c langkah 2.1 + 2.4 sekaligus. Untuk target
    selain ESPLANE_V1, C menukar register x<->y saat membaca buffer (langkah 2.1:
    gyroRaw.y = reg X, gyroRaw.x = reg Y) lalu menegasikan x (langkah 2.4), jadi bawaannya
    out = (-regY, +regX, +regZ) = AxisRemap((1, 0, 2), (-1, 1, 1)).
    """

    perm: tuple[int, int, int]
    sign: tuple[int, int, int]

    def apply(self, v) -> tuple:
        return tuple(self.sign[i] * v[self.perm[i]] for i in range(3))


AxisRemap.FIRMWARE_DEFAULT = AxisRemap((1, 0, 2), (-1, 1, 1))


def all_remaps() -> list[AxisRemap]:
    """Ke-48 remap sumbu bertanda (6 permutasi x 8 kombinasi tanda)."""
    return [AxisRemap(p, s) for p in permutations(range(3)) for s in product((1, -1), repeat=3)]
