"""Kalibrasi parameter motor/prop dari hasil timbangan.

CSV (baris '#' diabaikan), kolom wajib: tegangan, duty, gram; opsional: arus.
- tegangan: tegangan baterai saat diukur (V), duty: 0..1, gram: dorong satu motor+prop.
- arus: arus dari baterai (amperemeter di kabel baterai/suplai, bukan di kabel motor). Dengan
  sakelar low-side + dioda flyback, arus suplai = duty x arus motor; model membandingkannya begitu.
- Tanpa kolom arus: yang dicocokkan kv, r_motor, ct; cq tetap placeholder (dorong saja
  tidak bisa memisahkan skala kv/ct/cq).
- Dengan kolom arus: cq ikut dicocokkan.

Pakai (dari D:\\drone\\sim):
    D:\\Anaconda\\python.exe fit_motor.py data\\ukur_motor.csv
Hasil: data/motor_fit.json, otomatis dipakai run_checks.py (status parameter "ukur").
"""
from __future__ import annotations

import csv
import json
import sys
from functools import partial
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

import params
from motor import motor_params_from, steady_state

DATA = Path(__file__).resolve().parent / "data"
REQUIRED = ("tegangan", "duty", "gram")
CURRENT_WEIGHT_G_PER_A = 10.0


def read_rows(csv_path) -> list[dict]:
    lines = [ln for ln in Path(csv_path).read_text(encoding="utf-8").splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    reader = csv.DictReader(lines)
    cols = [c.strip() for c in (reader.fieldnames or [])]
    missing = [c for c in REQUIRED if c not in cols]
    if missing:
        raise ValueError(f"kolom wajib tidak ada di {csv_path}: {', '.join(missing)} (kolom: {', '.join(cols)})")
    rows = []
    for r in reader:
        r = {k.strip(): v for k, v in r.items()}
        rows.append({k: float(r[k]) for k in cols if r.get(k, "").strip() != ""})
    if not rows:
        raise ValueError(f"{csv_path} tidak berisi data")
    return rows


def fit(csv_path) -> dict:
    rows = read_rows(csv_path)
    has_i = all("arus" in r for r in rows)
    names = ["kv", "r_motor", "ct"] + (["cq"] if has_i else [])
    x0 = np.array([params.get(n) for n in names])
    v = np.array([r["tegangan"] * r["duty"] for r in rows])
    g_meas = np.array([r["gram"] for r in rows])
    i_meas = np.array([r["arus"] for r in rows]) if has_i else None

    duty = np.array([r["duty"] for r in rows])

    def model(scale):
        ov = {n: x0[k] * scale[k] for k, n in enumerate(names)}
        p = motor_params_from(partial(params.get, overrides=ov))
        res = [steady_state(vi, p) for vi in v]
        # arus suplai = duty * arus motor (amperemeter di kabel baterai)
        return np.array([s[1] for s in res]) / 9.81 * 1000.0, duty * np.array([s[2] for s in res])

    def resid(scale):
        g, i = model(scale)
        r = g - g_meas
        if has_i:
            r = np.concatenate([r, (i - i_meas) * CURRENT_WEIGHT_G_PER_A])
        return r

    sol = least_squares(resid, np.ones(len(names)), bounds=(0.2, 5.0), x_scale=1.0)
    g, _ = model(sol.x)
    return {"params": {n: float(x0[k] * sol.x[k]) for k, n in enumerate(names)},
            "rms_gram": float(np.sqrt(np.mean((g - g_meas) ** 2))), "n": len(rows)}


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    csv_path = Path(argv[0]) if argv else DATA / "ukur_motor.csv"
    r = fit(csv_path)
    r["sumber"] = csv_path.name
    out = DATA / "motor_fit.json"
    out.write_text(json.dumps(r, indent=1), encoding="utf-8")
    print(json.dumps(r, indent=1))
    print("ditulis:", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
