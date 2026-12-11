"""Respons frekuensi loop terbuka dan margin kestabilan (DESAIN.md bagian 8.5).

Cara linearisasi: sinyal multisine kecil diinjeksikan di masukan mixer (control.roll/pitch/yaw)
selama simulasi tak-linear lengkap berjalan. Dengan U = masukan plant (kontrol + injeksi) dan
C = keluaran pengendali sebelum injeksi, loop terbuka L(jw) = -C/U pada tiap frekuensi.
Teknik ini tidak butuh vektor state firmware. Verifikasi: uji pada sistem linear yang diketahui
(tests/test_linear.py) dan perbandingan GM dengan skala gain divergen (check_sapuan_gain).
"""
from __future__ import annotations

import math
from dataclasses import replace

import control
import numpy as np

from simulate import Scenario, SimConfig, analytic_remap, run
from firmware.stabilizer import FirmwareConfig

AXES = {"roll": 0, "pitch": 1, "yaw": 2}


def multisine(freqs_hz, amp: float, seed: int = 0):
    """Jumlah sinus berfase Schroeder; `amp` = amplitudo TIAP komponen."""
    f = np.asarray(freqs_hz, dtype=float)
    K = len(f)
    k = np.arange(1, K + 1)
    phase = -math.pi * k * (k - 1) / K + seed

    def sig(t):
        t = np.asarray(t, dtype=float)
        return amp * np.sum(np.sin(2 * math.pi * f[:, None] * np.atleast_1d(t)[None, :] + phase[:, None]), axis=0) \
            if t.ndim else float(amp * np.sum(np.sin(2 * math.pi * f * t + phase)))
    return sig


def estimate_loop(u_plant: np.ndarray, c: np.ndarray, fs: float, freqs_hz) -> np.ndarray:
    """L = -C/U lewat DFT satu-bin per frekuensi."""
    n = np.arange(len(u_plant))
    out = []
    for f in freqs_hz:
        e = np.exp(-2j * math.pi * f * n / fs)
        out.append(-np.dot(c, e) / np.dot(u_plant, e))
    return np.array(out)


def default_freqs(window_s: float, n: int = 24, f_lo: float = 0.5, f_hi: float = 150.0) -> np.ndarray:
    df = 1.0 / window_s
    f = np.round(np.logspace(math.log10(f_lo), math.log10(f_hi), n) / df) * df
    return np.unique(f[f > 0])


def loop_frd(cfg: SimConfig, axis: str, mode: str, duration_s: float = 8.0, settle_s: float = 1.0,
             amp: float = 400.0, freqs_hz=None) -> control.FrequencyResponseData:
    """Ukur L(jw) satu sumbu. mode "sudut" (kaskade sudut+rate) atau "rate" (roll/pitch mode rate)."""
    idx = AXES[axis]
    fw = cfg.fw or FirmwareConfig(remap=analytic_remap())
    fw = replace(fw, rate_mode_rp=(mode == "rate"))
    c2 = replace(cfg, fw=fw)
    freqs = np.asarray(freqs_hz) if freqs_hz is not None else default_freqs(duration_s - settle_s)
    sig = multisine(freqs, amp)

    def inject(t):
        v = [0.0, 0.0, 0.0]
        if t >= 0.2:
            v[idx] = sig(t)
        return tuple(v)

    sc = Scenario(f"frd_{axis}_{mode}_{duration_s}", duration_s, lambda t, o: (0.0, 0.0, 0.0, None), inject=inject)
    r = run(sc, c2)
    if r.diverged:
        raise RuntimeError(f"simulasi respons frekuensi divergen: {r.reason}")
    m = r.t >= settle_s
    L = estimate_loop(r.control_applied[m, idx], r.control[m, idx], 1000.0, freqs)
    return control.frd(L, 2 * math.pi * freqs)


def margins(frd) -> dict:
    gm, pm, _sm, wpc, wgc, _wms = control.stability_margins(frd)
    gm_db = 20 * math.log10(gm) if gm and np.isfinite(gm) and gm > 0 else float("inf")
    return {"gm_db": float(gm_db), "pm_deg": float(pm), "wc_hz": float(wgc) / (2 * math.pi),
            "w180_hz": float(wpc) / (2 * math.pi)}
