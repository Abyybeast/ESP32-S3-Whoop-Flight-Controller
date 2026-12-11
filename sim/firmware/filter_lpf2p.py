"""Terjemahan lpf2p dari filter.c (Butterworth orde 2).

Rujukan: components/core/crazyflie/utils/src/filter.c, lpf2pInit/lpf2pSetCutoffFreq/lpf2pApply.
Nama file `filter_lpf2p` supaya tidak bentrok dengan nama bawaan `filter`.
"""
from __future__ import annotations

import math


class Lpf2p:
    def __init__(self, sample_freq: float, cutoff_freq: float):
        self.set_cutoff_freq(sample_freq, cutoff_freq)

    def set_cutoff_freq(self, sample_freq: float, cutoff_freq: float) -> None:
        """filter.c lpf2pSetCutoffFreq."""
        fr = sample_freq / cutoff_freq
        ohm = math.tan(math.pi / fr)
        c = 1.0 + 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm
        self.b0 = ohm * ohm / c
        self.b1 = 2.0 * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (ohm * ohm - 1.0) / c
        self.a2 = (1.0 - 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm) / c
        self.d1 = 0.0
        self.d2 = 0.0

    def apply(self, sample: float) -> float:
        """filter.c lpf2pApply."""
        d0 = sample - self.d1 * self.a1 - self.d2 * self.a2
        if not math.isfinite(d0):
            d0 = sample
        out = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
        self.d2 = self.d1
        self.d1 = d0
        return out

    def reset(self, v: float = 0.0) -> float:
        """filter.c lpf2pReset: isi delay supaya keluaran tunak = v."""
        dval = v / (self.b0 + self.b1 + self.b2)
        self.d1 = dval
        self.d2 = dval
        return self.apply(v)
