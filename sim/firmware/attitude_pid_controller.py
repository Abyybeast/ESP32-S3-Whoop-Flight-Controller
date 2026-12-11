"""Terjemahan attitude_pid_controller.c.

Rujukan: components/core/crazyflie/modules/src/attitude_pid_controller.c
(saturateSignedInt16 41, attitudeControllerInit 65, CorrectRatePID 101,
CorrectAttitudePID 115, Reset* 138-156, GetActuatorOutput 158).
Gain dari pid.h (cabang CONFIG_TARGET_ESP32_S2_DRONE_V1_2), dibaca lewat defines.
"""
from __future__ import annotations

from firmware.defines import require
from firmware.pid import PidObject, pid_init, pid_reset, pid_set_desired, pid_set_error, pid_set_integral_limit, pid_update

INT16_MAX = 32767


def saturate_signed_int16(x: float) -> int:
    """(int16_t) setelah saturasi ke +-INT16_MAX; pemotongan ke arah nol seperti cast C."""
    if x > INT16_MAX:
        return INT16_MAX
    if x < -INT16_MAX:
        return -INT16_MAX
    return int(x)


_AXES = ("ROLL", "PITCH", "YAW")


class AttitudeController:
    def __init__(self, defs: dict, update_dt: float):
        names = []
        for ax in _AXES:
            for loop in ("_RATE", ""):
                names += [f"PID_{ax}{loop}_KP", f"PID_{ax}{loop}_KI", f"PID_{ax}{loop}_KD",
                          f"PID_{ax}{loop}_INTEGRATION_LIMIT"]
        names += ["ATTITUDE_RATE", "ATTITUDE_RATE_LPF_CUTOFF_FREQ", "ATTITUDE_RATE_LPF_ENABLE",
                  "ATTITUDE_LPF_CUTOFF_FREQ", "ATTITUDE_LPF_ENABLE"]
        d = require(defs, names)
        rate = d["ATTITUDE_RATE"]
        self.pid_roll_rate, self.pid_pitch_rate, self.pid_yaw_rate = PidObject(), PidObject(), PidObject()
        self.pid_roll, self.pid_pitch, self.pid_yaw = PidObject(), PidObject(), PidObject()
        rate_pids = (self.pid_roll_rate, self.pid_pitch_rate, self.pid_yaw_rate)
        att_pids = (self.pid_roll, self.pid_pitch, self.pid_yaw)
        for ax, pid in zip(_AXES, rate_pids):
            pid_init(pid, 0.0, d[f"PID_{ax}_RATE_KP"], d[f"PID_{ax}_RATE_KI"], d[f"PID_{ax}_RATE_KD"], update_dt,
                     rate, d["ATTITUDE_RATE_LPF_CUTOFF_FREQ"], bool(d["ATTITUDE_RATE_LPF_ENABLE"]))
            pid_set_integral_limit(pid, d[f"PID_{ax}_RATE_INTEGRATION_LIMIT"])
        for ax, pid in zip(_AXES, att_pids):
            pid_init(pid, 0.0, d[f"PID_{ax}_KP"], d[f"PID_{ax}_KI"], d[f"PID_{ax}_KD"], update_dt,
                     rate, d["ATTITUDE_LPF_CUTOFF_FREQ"], bool(d["ATTITUDE_LPF_ENABLE"]))
            pid_set_integral_limit(pid, d[f"PID_{ax}_INTEGRATION_LIMIT"])
        self.roll_output = self.pitch_output = self.yaw_output = 0

    def correct_rate_pid(self, roll_rate_actual, pitch_rate_actual, yaw_rate_actual,
                         roll_rate_desired, pitch_rate_desired, yaw_rate_desired) -> None:
        pid_set_desired(self.pid_roll_rate, roll_rate_desired)
        self.roll_output = saturate_signed_int16(pid_update(self.pid_roll_rate, roll_rate_actual, True))
        pid_set_desired(self.pid_pitch_rate, pitch_rate_desired)
        self.pitch_output = saturate_signed_int16(pid_update(self.pid_pitch_rate, pitch_rate_actual, True))
        pid_set_desired(self.pid_yaw_rate, yaw_rate_desired)
        self.yaw_output = saturate_signed_int16(pid_update(self.pid_yaw_rate, yaw_rate_actual, True))

    def correct_attitude_pid(self, roll_actual, pitch_actual, yaw_actual,
                             roll_desired, pitch_desired, yaw_desired) -> tuple[float, float, float]:
        pid_set_desired(self.pid_roll, roll_desired)
        roll_rate = pid_update(self.pid_roll, roll_actual, True)
        pid_set_desired(self.pid_pitch, pitch_desired)
        pitch_rate = pid_update(self.pid_pitch, pitch_actual, True)
        yaw_error = yaw_desired - yaw_actual
        if yaw_error > 180.0:
            yaw_error -= 360.0
        elif yaw_error < -180.0:
            yaw_error += 360.0
        pid_set_error(self.pid_yaw, yaw_error)
        yaw_rate = pid_update(self.pid_yaw, yaw_actual, False)
        return roll_rate, pitch_rate, yaw_rate

    def reset_roll_attitude(self) -> None:
        pid_reset(self.pid_roll)

    def reset_pitch_attitude(self) -> None:
        pid_reset(self.pid_pitch)

    def reset_all(self) -> None:
        for pid in (self.pid_roll, self.pid_pitch, self.pid_yaw,
                    self.pid_roll_rate, self.pid_pitch_rate, self.pid_yaw_rate):
            pid_reset(pid)

    def get_actuator_output(self) -> tuple[int, int, int]:
        return self.roll_output, self.pitch_output, self.yaw_output
