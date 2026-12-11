"""Terjemahan bagian rasio -> PWM dari motors.c / motors.h.

Rujukan: components/drivers/general/motors/motors.c motorsSetRatio (baris 234),
motorsConv16ToBits (baris 93); motors.h: MOTORS_PWM_BITS = LEDC_TIMER_8_BIT, LEDC 15 kHz.
- Tanpa kompensasi (default; ENABLE_THRUST_BAT_COMPENSATED dikomentari di motors.h baris 46):
  duty = (ratio >> 8) / 256.
- Dengan kompensasi: ithrust ditafsirkan sebagai gram (65536 <-> 40 g), diubah ke volt dengan
  kurva motor Crazyflie -0.0006239 t^2 + 0.088 t, lalu dibagi tegangan baterai.
"""
from __future__ import annotations

UINT16_MAX = 65535
MOTORS_PWM_BITS = 8


def ratio_to_duty(ithrust: int, v_bat: float, bat_comp: bool) -> float:
    ratio = int(ithrust)
    if bat_comp:
        thrust_g = ithrust / 65536.0 * 40.0
        volts = -0.0006239 * thrust_g * thrust_g + 0.088 * thrust_g
        if v_bat <= 0.1:
            return 0.0                                  # motorsForceStopAll
        pct = min(volts / v_bat, 1.0)
        ratio = int(pct * UINT16_MAX)
    bits = (ratio >> (16 - MOTORS_PWM_BITS)) & ((1 << MOTORS_PWM_BITS) - 1)
    return bits / float(1 << MOTORS_PWM_BITS)
