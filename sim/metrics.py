"""Ukuran respons waktu untuk cek. Semua waktu dalam detik relatif t0."""
from __future__ import annotations

import numpy as np

SAT_HIGH = 255 / 256


def overshoot(t, y, t0, target) -> float:
    """Lewatan puncak setelah t0, sebagai pecahan |target| (0 kalau tidak melewati)."""
    m = t >= t0
    s = np.sign(target) or 1.0
    peak = float(np.max(y[m] * s))
    return max(0.0, (peak - abs(target)) / abs(target))


def _last_out_time(t, out_mask, t0) -> float:
    m = t >= t0
    tt, oo = t[m], out_mask[m]
    if not oo.any():
        return 0.0
    idx = int(np.nonzero(oo)[0][-1])
    if idx == len(tt) - 1:
        return float("inf")
    return float(tt[idx + 1] - t0)


def settling_time(t, y, t0, target, band) -> float:
    """Waktu sampai y tetap di dalam pita band*|target| di sekitar target (inf kalau tidak menetap)."""
    return _last_out_time(t, np.abs(y - target) > band * abs(target), t0)


def recovery_time(t, roll, pitch, t0, tol_deg) -> float:
    """Waktu sampai |roll| dan |pitch| tetap di bawah tol_deg (inf kalau tidak pulih)."""
    return _last_out_time(t, np.maximum(np.abs(roll), np.abs(pitch)) > tol_deg, t0)


def saturation_time(t, duty, t0) -> float:
    """Total waktu setelah t0 dengan ada motor jenuh (duty 0 atau >= 255/256)."""
    m = t >= t0
    d = duty[m]
    sat = np.any((d <= 0.0) | (d >= SAT_HIGH), axis=1)
    dt = float(t[1] - t[0]) if len(t) > 1 else 0.0
    return float(sat.sum()) * dt


def decay_ratio(t, y, t0, dt) -> float:
    """|y| maks di sekitar t0+dt dibagi |y| maks tepat setelah t0."""
    a = np.abs(y)
    y0 = float(np.max(a[(t >= t0) & (t <= t0 + 0.02)]))
    w = (t >= t0 + dt) & (t <= t0 + dt + 0.05)
    y1 = float(np.max(a[w])) if w.any() else float(a[-1])
    return y1 / y0 if y0 > 0 else 0.0
