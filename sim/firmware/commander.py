"""Terjemahan commander.c: penyimpanan setpoint, prioritas, dan watchdog.

Rujukan: components/core/crazyflie/modules/src/commander.c commanderSetSetpoint (baris 73),
commanderGetSetpoint (baris 104); commander.h: COMMANDER_WDT_TIMEOUT_STABILIZE M2T(500),
COMMANDER_WDT_TIMEOUT_SHUTDOWN M2T(2000), COMMANDER_PRIORITY_DISABLE 0, ..._CRTP 1.
- Paket baru -> setpoint disimpan dengan stempel waktu, prioritas jadi CRTP.
- Umur > STABILIZE: drone diratakan (roll/pitch abs 0, yaw rate 0, thrust tetap) dan prioritas
  jadi DISABLE (paket rpyt berikutnya mengunci thrust).
- Umur > SHUTDOWN: nullSetpoint (semua nol, semua mode disable).
Waktu dalam milidetik = tik loop 1 kHz.
"""
from __future__ import annotations

import copy
import re

from firmware.fw_types import Attitude, Mode, Setpoint

_M2T = re.compile(r"M2T\(\s*(\d+)\s*\)")


def null_setpoint() -> Setpoint:
    return Setpoint(attitude=Attitude(), attitude_rate=Attitude(), thrust=0.0,
                    mode=Mode(x="disable", y="disable", z="disable", roll="disable", pitch="disable", yaw="disable"))


def _ms(defs: dict, name: str, default: int) -> int:
    v = defs.get(name)
    if isinstance(v, float):
        return int(v)
    if isinstance(v, str):
        m = _M2T.search(v)
        if m:
            return int(m.group(1))
    return default


class Commander:
    def __init__(self, defs: dict):
        self.stabilize_ms = _ms(defs, "COMMANDER_WDT_TIMEOUT_STABILIZE", 500)
        self.shutdown_ms = _ms(defs, "COMMANDER_WDT_TIMEOUT_SHUTDOWN", 2000)
        self.priority_disabled = True          # commanderInit: prioritas DISABLE
        self._sp = null_setpoint()
        self._ts = 0

    def umur_ms(self, now_ms: int) -> int:
        """Umur setpoint terakhir (ms sejak paket terakhir)."""
        return now_ms - self._ts

    def set_setpoint(self, sp: Setpoint, now_ms: int) -> None:
        """commanderSetSetpoint dengan COMMANDER_PRIORITY_CRTP (>= prioritas aktif, selalu diterima)."""
        self._sp = sp
        self._ts = now_ms
        self.priority_disabled = False

    def get_setpoint(self, now_ms: int) -> Setpoint:
        age = now_ms - self._ts
        if age > self.shutdown_ms:
            return null_setpoint()
        if age > self.stabilize_ms:
            self.priority_disabled = True
            sp = copy.deepcopy(self._sp)
            sp.mode.x = sp.mode.y = "disable"
            sp.mode.roll = sp.mode.pitch = "abs"
            sp.mode.yaw = "velocity"
            sp.attitude.roll = sp.attitude.pitch = 0.0
            sp.attitude_rate.yaw = 0.0
            return sp                           # "Keep Z as it is"
        return self._sp
