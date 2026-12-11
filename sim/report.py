"""Penulis laporan Markdown (sim/hasil/laporan.md)."""
from __future__ import annotations

import datetime as _dt
from pathlib import Path

import params
from firmware.defines import DEFAULT_TARGET

COMMIT = "9d5a4f85199ea056f40472b2248e10dcb6988b5c"
GAIN_NAMES = [f"PID_{ax}{loop}_{k}" for ax in ("ROLL", "PITCH", "YAW") for loop in ("_RATE", "") for k in ("KP", "KI", "KD")]


def _fmt(v) -> str:
    if isinstance(v, float):
        return f"{v:.4g}"
    return str(v)


def write_report(results, ctx) -> Path:
    path = Path(ctx.out_dir) / "laporan.md"
    L = ["# Laporan simulasi kestabilan terbang", "",
         f"Dibuat {_dt.datetime.now():%Y-%m-%d %H:%M} oleh `sim/run_checks.py`" + (" (mode --cepat)" if ctx.fast else "") + ".", ""]
    L += ["## Firmware", "",
          f"- ESP-Drone commit `{COMMIT}` (`{COMMIT[:7]}`), target `{DEFAULT_TARGET}`.",
          "- Gain PID yang dipakai (dibaca dari `ref/esp-drone/pid.h`):", "", "```"]
    defs = ctx.defs
    L += [f"{n} = {defs[n]:g}" for n in GAIN_NAMES if isinstance(defs.get(n), float)]
    L += ["```", ""]
    try:
        scale, tw = ctx.dyn_scale, ctx.base_tw
    except Exception:  # noqa: BLE001
        scale, tw = 1.0, float("nan")
    if scale != 1.0:
        L += [f"> **Penting:** dengan motor placeholder, T/W pada 3.7 V hanya {tw:.2f}. Cek dinamis memakai dorong "
              f"diskalakan **x{scale:.2f}** (seolah motor memenuhi T/W {2.0:g}), supaya kestabilan pengendali tetap "
              "bisa dinilai. Kekurangan daya dilaporkan oleh `check_hover`.", ""]
    L += ["## Ringkasan", "", "| Cek | Status | Ringkasan |", "|---|---|---|"]
    for r in results:
        L.append(f"| `{r.nama}` | **{r.status}** | {r.ringkasan} |")
    L.append("")
    for r in results:
        L += [f"## {r.nama} — {r.status}", "", r.ringkasan, ""]
        if r.angka:
            L += ["| Besaran | Nilai |", "|---|---|"] + [f"| {k} | {_fmt(v)} |" for k, v in r.angka.items()] + [""]
        for g in r.grafik:
            L += [f"![{Path(g).stem}]({Path(g).name})", ""]
        if r.catatan:
            L += [f"- {c}" for c in r.catatan[:40]] + [""]
    ph = params.placeholders()
    fit = any(p.status == "ukur" for p in params.PARAMS.values())
    L += ["## Parameter belum pasti", "",
          f"Hasil di atas bergantung pada {len(ph)} parameter placeholder berikut. "
          f"Data ukur motor (`data/motor_fit.json`) dipakai: **{'ya' if fit else 'tidak'}**.", "",
          "| Nama | Nilai | Rentang | Satuan | Sumber |", "|---|---|---|---|---|"]
    L += [f"| `{n}` | {p.value:g} | {p.lo:g}–{p.hi:g} | {p.satuan} | {p.sumber} |" for n, p in ph]
    L.append("")
    L += ["## Cara mengukur motor (mengganti placeholder)", "",
          "1. Pasang satu motor + prop **terbalik** di atas timbangan dapur (dorong menekan timbangan), jauh dari dinding.",
          "2. Naikkan duty bertahap (misalnya 0.3, 0.5, 0.7, 0.9, 1.0) pada beberapa tegangan baterai (penuh, setengah, hampir habis).",
          "3. Catat `tegangan,duty,gram` (dan `arus` kalau ada amperemeter) ke `data/ukur_motor.csv`; contoh format di "
          "`data/contoh_ukur_motor.csv`.",
          "4. Jalankan `D:\\Anaconda\\python.exe fit_motor.py data\\ukur_motor.csv`, lalu `run_checks.py` lagi. "
          "Parameter motor berubah status menjadi `ukur`.", ""]
    L += getattr(ctx, "report_extra", [])
    path.write_text("\n".join(L), encoding="utf-8")
    return path
