"""Terjemahan pemrosesan akselerometer/gyro dari sensors_mpu6050_hm5883L_ms5611.c.

Rujukan: processAccGyroMeasurements (baris 340), processGyroBias (808, versi buffer karena
GYRO_BIAS_LIGHT_WEIGHT tidak didefinisikan), sensorsFindBiasValue (905),
sensorsCalculateVarianceAndMean (840), processAccScale (743), sensorsAccAlignToGravity (983).

Masukan `feed` adalah nilai REGISTER chip (x, y, z). Remap sumbu (AxisRemap) menggantikan
langkah 2.1 (tukar x<->y) dan 2.4 (negasi x) di C; FIRMWARE_DEFAULT mereproduksi C.
Keluaran None sampai bias gyro ditemukan, karena stabilizer.c menunggu
sensorsAreCalibrated() sebelum menjalankan loop.
"""
from __future__ import annotations

import math

from firmware.defines import require
from firmware.filter_lpf2p import Lpf2p
from firmware.fw_types import Axis3, AxisRemap, SensorData

GYRO_MIN_BIAS_TIMEOUT_MS = 1000     # M2T(1 * 1000); tik dihitung per sampel 1 kHz
SAMPLE_RATE = 1000                  # lpf2pInit(&gyroLpf[i], 1000, ...)


class SensorsProcessor:
    def __init__(self, defs: dict, remap: AxisRemap = AxisRemap.FIRMWARE_DEFAULT,
                 pitch_calib_deg: float = 0.0, roll_calib_deg: float = 0.0):
        d = require(defs, ["SENSORS_DEG_PER_LSB_CFG", "SENSORS_G_PER_LSB_CFG", "SENSORS_NBR_OF_BIAS_SAMPLES",
                           "GYRO_VARIANCE_BASE", "SENSORS_ACC_SCALE_SAMPLES", "GYRO_LPF_CUTOFF_FREQ",
                           "ACCEL_LPF_CUTOFF_FREQ"])
        self.deg_per_lsb = d["SENSORS_DEG_PER_LSB_CFG"]
        self.g_per_lsb = d["SENSORS_G_PER_LSB_CFG"]
        self.n_bias = int(d["SENSORS_NBR_OF_BIAS_SAMPLES"])
        self.var_threshold = d["GYRO_VARIANCE_BASE"]
        self.n_acc_scale = int(d["SENSORS_ACC_SCALE_SAMPLES"])
        self.remap = remap
        self.gyro_lpf = [Lpf2p(SAMPLE_RATE, d["GYRO_LPF_CUTOFF_FREQ"]) for _ in range(3)]
        self.acc_lpf = [Lpf2p(SAMPLE_RATE, d["ACCEL_LPF_CUTOFF_FREQ"]) for _ in range(3)]
        self.cos_pitch, self.sin_pitch = math.cos(math.radians(pitch_calib_deg)), math.sin(math.radians(pitch_calib_deg))
        self.cos_roll, self.sin_roll = math.cos(math.radians(roll_calib_deg)), math.sin(math.radians(roll_calib_deg))
        self.buffer = [(0, 0, 0)] * self.n_bias
        self.head = 0
        self.buffer_filled = False
        self.bias = (0.0, 0.0, 0.0)
        self.bias_found = False
        self.variance_sample_time = 0
        self.tick = 0
        self.acc_scale = 1.0
        self.acc_scale_sum = 0.0
        self.acc_scale_count = 0
        self.acc_scale_found = False

    def _process_gyro_bias(self, g) -> bool:
        self.buffer[self.head] = g
        self.head += 1
        if self.head >= self.n_bias:
            self.head = 0
            self.buffer_filled = True
        if not self.bias_found and self.buffer_filled:
            n = self.n_bias
            sums = [sum(b[i] for b in self.buffer) for i in range(3)]
            sqs = [sum(b[i] * b[i] for b in self.buffer) for i in range(3)]
            var = [sqs[i] - (sums[i] * sums[i]) // n for i in range(3)]     # int64 seperti C (N * varians)
            if all(v < self.var_threshold for v in var) and \
                    self.variance_sample_time + GYRO_MIN_BIAS_TIMEOUT_MS < self.tick:
                self.variance_sample_time = self.tick
                self.bias = tuple(s / n for s in sums)
                self.bias_found = True
        return self.bias_found

    def _process_acc_scale(self, a) -> None:
        if not self.acc_scale_found:
            self.acc_scale_sum += math.sqrt(sum((v * self.g_per_lsb) ** 2 for v in a))
            self.acc_scale_count += 1
            if self.acc_scale_count == self.n_acc_scale:
                self.acc_scale = self.acc_scale_sum / self.n_acc_scale
                self.acc_scale_found = True

    def _align_to_gravity(self, x, y, z):
        rx, ry, rz = x, y * self.cos_roll - z * self.sin_roll, y * self.sin_roll + z * self.cos_roll
        return (rx * self.cos_pitch - rz * self.sin_pitch, ry, -rx * self.sin_pitch + rz * self.cos_pitch)

    def feed(self, gyro_raw, acc_raw) -> SensorData | None:
        self.tick += 1
        g = tuple(int(v) for v in gyro_raw)
        a = tuple(int(v) for v in acc_raw)
        found = self._process_gyro_bias(g)
        if found:
            self._process_acc_scale(a)
        gb = self.remap.apply(tuple(g[i] - self.bias[i] for i in range(3)))
        gyro = [self.gyro_lpf[i].apply(gb[i] * self.deg_per_lsb) for i in range(3)]
        ar = self.remap.apply(a)
        acc_scaled = [v * self.g_per_lsb / self.acc_scale for v in ar]
        al = self._align_to_gravity(*acc_scaled)
        acc = [self.acc_lpf[i].apply(al[i]) for i in range(3)]
        if not found:
            return None
        return SensorData(gyro=Axis3(*gyro), acc=Axis3(*acc))
