"""Terjemahan sensfusion6.c (cabang MAHONY_QUATERNION_IMU, karena MADWICK dikomentari).

Rujukan: components/core/crazyflie/modules/src/sensfusion6.c: sensfusion6UpdateQ,
sensfusion6UpdateQImpl (Mahony), sensfusion6GetEulerRPY, GetAccZWithoutGravity,
GetInvThrustCompensationForTilt, estimatedGravityDirection. TWO_KP_DEF = 0.8, TWO_KI_DEF = 0.002.
Kuaternion = badan -> dunia; grav = arah "atas" dunia dalam kerangka badan.
"""
from __future__ import annotations

import math

from firmware.defines import require


def euler_from_quat(q) -> tuple[float, float, float]:
    """(roll, pitch, yaw) derajat dengan rumus yang sama persis dengan sensfusion6GetEulerRPY."""
    qw, qx, qy, qz = q
    gx = 2.0 * (qx * qz - qw * qy)
    gy = 2.0 * (qw * qx + qy * qz)
    gz = qw * qw - qx * qx - qy * qy + qz * qz
    gx = max(-1.0, min(1.0, gx))
    yaw = math.degrees(math.atan2(2.0 * (qw * qz + qx * qy), qw * qw + qx * qx - qy * qy - qz * qz))
    pitch = math.degrees(math.asin(gx))          # "Pitch seems to be inverted" (komentar C)
    roll = math.degrees(math.atan2(gy, gz))
    return roll, pitch, yaw


class Sensfusion6:
    def __init__(self, defs: dict):
        d = require(defs, ["TWO_KP_DEF", "TWO_KI_DEF"])
        self.two_kp = d["TWO_KP_DEF"]
        self.two_ki = d["TWO_KI_DEF"]
        self.ifb = [0.0, 0.0, 0.0]
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.grav = (0.0, 0.0, 1.0)
        self.base_z_acc = 1.0
        self.is_calibrated = False

    def update_q(self, gx, gy, gz, ax, ay, az, dt) -> None:
        self._update_impl(gx, gy, gz, ax, ay, az, dt)
        qw, qx, qy, qz = self.q
        self.grav = (2 * (qx * qz - qw * qy), 2 * (qw * qx + qy * qz), qw * qw - qx * qx - qy * qy + qz * qz)
        if not self.is_calibrated:
            self.base_z_acc = self._acc_z(ax, ay, az)
            self.is_calibrated = True

    def _update_impl(self, gx, gy, gz, ax, ay, az, dt) -> None:
        gx, gy, gz = math.radians(gx), math.radians(gy), math.radians(gz)
        qw, qx, qy, qz = self.q
        if not (ax == 0.0 and ay == 0.0 and az == 0.0):
            rn = 1.0 / math.sqrt(ax * ax + ay * ay + az * az)
            ax, ay, az = ax * rn, ay * rn, az * rn
            hvx = qx * qz - qw * qy
            hvy = qw * qx + qy * qz
            hvz = qw * qw - 0.5 + qz * qz
            hex_ = ay * hvz - az * hvy
            hey = az * hvx - ax * hvz
            hez = ax * hvy - ay * hvx
            if self.two_ki > 0.0:
                self.ifb[0] += self.two_ki * hex_ * dt
                self.ifb[1] += self.two_ki * hey * dt
                self.ifb[2] += self.two_ki * hez * dt
                gx += self.ifb[0]
                gy += self.ifb[1]
                gz += self.ifb[2]
            else:
                self.ifb = [0.0, 0.0, 0.0]
            gx += self.two_kp * hex_
            gy += self.two_kp * hey
            gz += self.two_kp * hez
        gx *= 0.5 * dt
        gy *= 0.5 * dt
        gz *= 0.5 * dt
        qa, qb, qc = qw, qx, qy
        qw += -qb * gx - qc * gy - qz * gz
        qx += qa * gx + qc * gz - qz * gy
        qy += qa * gy - qb * gz + qz * gx
        qz += qa * gz + qb * gy - qc * gx
        rn = 1.0 / math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        self.q = [qw * rn, qx * rn, qy * rn, qz * rn]

    def _acc_z(self, ax, ay, az) -> float:
        return ax * self.grav[0] + ay * self.grav[1] + az * self.grav[2]

    def get_euler_rpy(self) -> tuple[float, float, float]:
        return euler_from_quat(self.q)

    def get_inv_thrust_compensation_for_tilt(self) -> float:
        return self.grav[2]

    def get_acc_z_without_gravity(self, ax, ay, az) -> float:
        return self._acc_z(ax, ay, az) - self.base_z_acc
