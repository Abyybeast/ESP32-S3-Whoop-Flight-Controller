"""Terjemahan pembacaan tegangan baterai dari pm_esplane.c.

Rujukan: components/core/crazyflie/hal/src/pm_esplane.c pmTask (baris 314): setiap 100 ms
(vTaskDelay(M2T(100))) satu bacaan ADC (adc_esp32.c analogReadVoltage, rata-rata multisampel
sesaat) disimpan lewat pmSetBatteryVoltage; pmGetBatteryVoltage() (baris 189) mengembalikan nilai
tahanan itu. Tidak ada filter waktu lain. Tik = 1 ms (loop 1 kHz).
"""
from __future__ import annotations

PM_PERIOD_TICKS = 100


class PowerMonitor:
    def __init__(self, period_ticks: int = PM_PERIOD_TICKS):
        self.period = period_ticks
        self.count = 0
        self.voltage = 0.0
        self.sampled = False

    def feed(self, v_bus: float) -> float:
        """Panggil sekali per tik 1 ms dengan tegangan VBAT sesaat; kembalikan nilai yang dilihat firmware."""
        if not self.sampled or self.count >= self.period:
            self.voltage = float(v_bus)
            self.sampled = True
            self.count = 0
        self.count += 1
        return self.voltage
