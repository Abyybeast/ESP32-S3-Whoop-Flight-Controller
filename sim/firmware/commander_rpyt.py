"""Terjemahan crtp_commander_rpyt.c: paket roll/pitch/yaw/thrust aplikasi HP -> setpoint.

Rujukan: components/core/crazyflie/modules/src/crtp_commander_rpyt.c,
crtpCommanderRpytDecodeSetpoint (baris 162). Hanya mode default yang diterjemahkan:
altHold/posHold/posSet = false, yawMode = XMODE (tanpa rotasi), stabilizationModeYaw = RATE.
`rate_mode_rp=True` setara stabilizationModeRoll/Pitch = RATE (parameter flightmode).
Prioritas commander dianggap aktif (thrustLocked hanya dibuka oleh paket thrust 0).
"""
from __future__ import annotations

from firmware.defines import require
from firmware.fw_types import Attitude, Mode, Setpoint


class CommanderRpyt:
    def __init__(self, defs: dict, rate_mode_rp: bool = False):
        d = require(defs, ["MIN_THRUST", "MAX_THRUST"])
        self.min_thrust = d["MIN_THRUST"]
        self.max_thrust = d["MAX_THRUST"]
        self.rate_mode_rp = rate_mode_rp
        self.thrust_locked = True

    def decode(self, roll_deg: float, pitch_deg: float, yaw_rate_dps: float, thrust_raw: int,
               priority_disabled: bool = False) -> Setpoint:
        raw = int(thrust_raw) & 0xFFFF                    # uint16_t di paket
        if priority_disabled:                             # commanderGetActivePriority() == DISABLE (baris 166)
            self.thrust_locked = True
        if raw == 0:
            self.thrust_locked = False
        if self.thrust_locked or raw < self.min_thrust:
            thrust = 0.0
        else:
            thrust = float(min(raw, self.max_thrust))
        sp = Setpoint(attitude=Attitude(), attitude_rate=Attitude(), thrust=thrust,
                      mode=Mode(x="disable", y="disable", z="disable"))
        if self.rate_mode_rp:
            sp.mode.roll = sp.mode.pitch = "velocity"
            sp.attitude_rate.roll, sp.attitude_rate.pitch = float(roll_deg), float(pitch_deg)
        else:
            sp.mode.roll = sp.mode.pitch = "abs"
            sp.attitude.roll, sp.attitude.pitch = float(roll_deg), float(pitch_deg)
        sp.attitude_rate.yaw = -float(yaw_rate_dps)       # "legacy rate input is inverted"
        sp.mode.yaw = "velocity"
        return sp
