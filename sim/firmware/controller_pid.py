"""Terjemahan controller_pid.c (pengendali kaskade sudut -> rate).

Rujukan: components/core/crazyflie/modules/src/controller_pid.c, controllerPid (baris 62).
- Loop sudut dan rate berjalan pada ATTITUDE_RATE (500 Hz), dipilih dengan RATE_DO_EXECUTE.
- Loop rate memakai (gyro.x, -gyro.y, gyro.z); keluaran yaw dinegasikan (control.yaw = -yaw).
- tiltCompensationEnabled = false (baris 17).
- positionController TIDAK diterjemahkan: dengan mode x/y/z disable (mode sudut dari
  aplikasi) actuatorThrust = setpoint.thrust dan sudut yang diinginkan = setpoint.attitude.
"""
from __future__ import annotations

from firmware.attitude_pid_controller import AttitudeController
from firmware.defines import require
from firmware.fw_types import Attitude, Control, SensorData, Setpoint, State


def cap_angle(angle: float) -> float:
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


class ControllerPid:
    def __init__(self, defs: dict):
        d = require(defs, ["RATE_MAIN_LOOP", "ATTITUDE_RATE"])
        self.main_rate = int(d["RATE_MAIN_LOOP"])
        self.attitude_rate = int(d["ATTITUDE_RATE"])
        self.dt = 1.0 / self.attitude_rate                 # ATTITUDE_UPDATE_DT
        self.att = AttitudeController(defs, self.dt)
        self.attitude_desired = Attitude()
        self.rate_desired = Attitude()
        self.actuator_thrust = 0.0
        self.tilt_compensation = False

    def _do(self, rate_hz: int, tick: int) -> bool:
        return tick % (self.main_rate // rate_hz) == 0

    def step(self, control: Control, setpoint: Setpoint, sensors: SensorData, state: State, tick: int) -> None:
        if self._do(self.attitude_rate, tick):
            if setpoint.mode.yaw == "velocity":
                self.attitude_desired.yaw += setpoint.attitude_rate.yaw * self.dt
            else:
                self.attitude_desired.yaw = setpoint.attitude.yaw
            self.attitude_desired.yaw = cap_angle(self.attitude_desired.yaw)

        if self._do(self.attitude_rate, tick):
            if setpoint.mode.z == "disable":
                self.actuator_thrust = setpoint.thrust
            if setpoint.mode.x == "disable" or setpoint.mode.y == "disable":
                self.attitude_desired.roll = setpoint.attitude.roll
                self.attitude_desired.pitch = setpoint.attitude.pitch
            a = state.attitude
            rr, pr, yr = self.att.correct_attitude_pid(a.roll, a.pitch, a.yaw, self.attitude_desired.roll,
                                                        self.attitude_desired.pitch, self.attitude_desired.yaw)
            self.rate_desired.roll, self.rate_desired.pitch, self.rate_desired.yaw = rr, pr, yr
            if setpoint.mode.roll == "velocity":
                self.rate_desired.roll = setpoint.attitude_rate.roll
                self.att.reset_roll_attitude()
            if setpoint.mode.pitch == "velocity":
                self.rate_desired.pitch = setpoint.attitude_rate.pitch
                self.att.reset_pitch_attitude()
            g = sensors.gyro
            self.att.correct_rate_pid(g.x, -g.y, g.z, self.rate_desired.roll, self.rate_desired.pitch,
                                      self.rate_desired.yaw)
            control.roll, control.pitch, control.yaw = self.att.get_actuator_output()
            control.yaw = -control.yaw

        control.thrust = self.actuator_thrust             # tanpa tilt compensation
        if control.thrust == 0:
            control.thrust = 0
            control.roll = control.pitch = control.yaw = 0
            self.att.reset_all()
            self.attitude_desired.yaw = state.attitude.yaw     # "Reset the calculated YAW angle for rate control"
