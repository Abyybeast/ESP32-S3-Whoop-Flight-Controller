import csv
import json

import numpy as np
import pytest

import params
from fit_motor import fit
from motor import motor_params_from, steady_state
from params import get


def synth_rows(p, volts, duties, with_current):
    rows = []
    for v in volts:
        for d in duties:
            w, T, i = steady_state(d * v, p)
            row = {"tegangan": v, "duty": d, "gram": T / 9.81 * 1000}
            if with_current:
                row["arus"] = d * i          # amperemeter di kabel baterai: arus suplai = duty * arus motor
            rows.append(row)
    return rows


def write_csv(tmp_path, rows):
    path = tmp_path / "ukur.csv"
    with open(path, "w", newline="", encoding="utf-8") as f:
        f.write("# contoh komentar\n")
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return path


def write_fit_json(path, values):
    path.write_text(json.dumps({"params": values, "rms_gram": 0.1, "n": 9, "sumber": "uji"}), encoding="utf-8")


def test_fit_recovers_synthetic(tmp_path):
    p = motor_params_from()
    rows = synth_rows(p, volts=[3.6, 3.9, 4.2], duties=np.linspace(0.2, 1, 9), with_current=True)
    f = fit(write_csv(tmp_path, rows))["params"]
    assert abs(f["kv"] / get("kv") - 1) < 0.05 and abs(f["ct"] / get("ct") - 1) < 0.05 and abs(f["cq"] / get("cq") - 1) < 0.05


def test_fit_without_current_runs(tmp_path):
    rows = synth_rows(motor_params_from(), volts=[3.7, 4.2], duties=np.linspace(0.3, 1, 6), with_current=False)
    r = fit(write_csv(tmp_path, rows))
    assert "cq" not in r["params"] and r["rms_gram"] < 0.5 and r["n"] == 12


def test_fit_missing_column(tmp_path):
    (tmp_path / "x.csv").write_text("tegangan,duty\n3.7,0.5\n", encoding="utf-8")
    with pytest.raises(ValueError, match="gram"):
        fit(tmp_path / "x.csv")


def test_motor_fit_marks_status(tmp_path):
    write_fit_json(tmp_path / "motor_fit.json", {"kv": 17000.0})
    try:
        assert params.load_motor_fit(tmp_path / "motor_fit.json")
        assert params.PARAMS["kv"].status == "ukur" and params.get("kv") == 17000.0
    finally:
        params.load_motor_fit(tmp_path / "tidak_ada.json")
        assert params.PARAMS["kv"].status == "placeholder"
