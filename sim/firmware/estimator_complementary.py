"""Terjemahan estimator_complementary.c (bagian sikap).

Rujukan: components/core/crazyflie/modules/src/estimator_complementary.c, estimatorComplementary
(baris 70): sensfusion6UpdateQ pada ATTITUDE_UPDATE_RATE = RATE_250_HZ dengan dt 1/250,
lalu sensfusion6GetEulerRPY ke state->attitude. Estimasi posisi/kecepatan tidak diterjemahkan
(tidak dipakai di mode sudut).
"""
from __future__ import annotations

from firmware.defines import require
from firmware.fw_types import SensorData, State
from firmware.sensfusion6 import Sensfusion6


class EstimatorComplementary:
    def __init__(self, defs: dict):
        d = require(defs, ["RATE_MAIN_LOOP", "ATTITUDE_UPDATE_RATE"])
        self.main_rate = int(d["RATE_MAIN_LOOP"])
        self.update_rate = int(d["ATTITUDE_UPDATE_RATE"])
        self.dt = 1.0 / self.update_rate
        self.fusion = Sensfusion6(defs)
        self.update_count = 0

    def step(self, state: State, sensors: SensorData, tick: int) -> None:
        if tick % (self.main_rate // self.update_rate) == 0:
            g, a = sensors.gyro, sensors.acc
            self.fusion.update_q(g.x, g.y, g.z, a.x, a.y, a.z, self.dt)
            r, p, y = self.fusion.get_euler_rpy()
            state.attitude.roll, state.attitude.pitch, state.attitude.yaw = r, p, y
            self.update_count += 1
