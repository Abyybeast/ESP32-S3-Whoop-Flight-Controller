"""Ekspor semua data turunan yang dibutuhkan drone_model.js ke web/data/drone_data.json.

Isi: tabel parameter (nilai, rentang, satuan, sumber, status) dari params.py; bagian-bagian massa per gram
parameter (supaya massa bisa diubah di halaman dan digabung ulang di JS); tata letak motor; posisi, sumbu, dan
remap IMU dari PCB; defines firmware ESP-Drone yang dipakai; ruangan latihan; dan mesh 3D untuk tampilan.
Jalankan ulang kalau PCB, model 3D, params.py, atau header firmware berubah (build.py memanggilnya).
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))

import params  # noqa: E402
from export_geom import load_geom  # noqa: E402
from firmware.defines import DEFAULT_TARGET, load_espdrone_defines  # noqa: E402
from firmware.fw_types import AxisRemap  # noqa: E402
from geom_frames import _T_MODEL_TO_BODY, chip_axes_body, chip_axes_model, load_pcb, model_to_body  # noqa: E402
from live.dunia import Ruang, ruang_ke_dict  # noqa: E402
from live.mesh import mesh_payload  # noqa: E402
from mass_props import Z_MIN_MODEL_MM, build_parts, drone_mass_props  # noqa: E402
from physics import layout_from  # noqa: E402
from simulate import analytic_remap  # noqa: E402

OUT = Path(__file__).resolve().parent / "data" / "drone_data.json"

# Urutan bagian di mass_props.build_parts dan parameter massa yang menggerakkan masing-masing.
PART_TAGS = ["m_frame", "m_tray", "m_fc", "m_battery", "m_wires"] + ["m_motor", "m_prop"] * 4 + ["m_screws"] * 4
CAM_TAGS = ["m_cam_mount", "m_camera"]
DEFINE_KEYS = [
    "SENSORS_DEG_PER_LSB_CFG", "SENSORS_G_PER_LSB_CFG", "SENSORS_NBR_OF_BIAS_SAMPLES", "GYRO_VARIANCE_BASE",
    "SENSORS_ACC_SCALE_SAMPLES", "GYRO_LPF_CUTOFF_FREQ", "ACCEL_LPF_CUTOFF_FREQ", "RATE_MAIN_LOOP",
    "ATTITUDE_UPDATE_RATE", "TWO_KP_DEF", "TWO_KI_DEF", "MIN_THRUST", "MAX_THRUST", "ATTITUDE_RATE",
    "ATTITUDE_RATE_LPF_CUTOFF_FREQ", "ATTITUDE_RATE_LPF_ENABLE", "ATTITUDE_LPF_CUTOFF_FREQ", "ATTITUDE_LPF_ENABLE",
] + [f"PID_{ax}{loop}_{k}" for ax in ("ROLL", "PITCH", "YAW") for loop in ("_RATE", "")
     for k in ("KP", "KI", "KD", "INTEGRATION_LIMIT")]


def _l(a) -> list:
    return np.asarray(a, dtype=float).tolist()


def mass_parts(geom: dict, pcb: dict, with_camera: bool) -> list[dict]:
    """Bagian massa dengan parameter 1 g: massa, com (mm model) dan I (g mm², terhadap com sendiri) per gram."""
    unit = lambda k: 1.0 if k.startswith("m_") else params.get(k)   # noqa: E731
    parts = build_parts(geom, pcb, unit, with_camera)
    tags = PART_TAGS + (CAM_TAGS if with_camera else [])
    assert len(parts) == len(tags), (len(parts), len(tags))
    return [{"param": t, "factor": float(m), "com_mm": _l(c), "I_gmm2": _l(I)} for (m, c, I), t in zip(parts, tags)]


def _combine_check(parts: list[dict], with_camera: bool, geom: dict, pcb: dict) -> None:
    """Gabungkan ulang dengan massa bawaan dan cocokkan dengan drone_mass_props (yang dipakai simulasi)."""
    ps = [(params.get(p["param"]) * p["factor"], np.array(p["com_mm"]), np.array(p["I_gmm2"]) * params.get(p["param"]))
          for p in parts]
    m = sum(p[0] for p in ps)
    com = sum(p[0] * p[1] for p in ps) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in ps:
        d = ci - com
        I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    ref = drone_mass_props(geom, pcb, with_camera=with_camera)
    T = _T_MODEL_TO_BODY
    assert abs(m / 1000 - ref.mass_kg) < 1e-12
    assert np.allclose(model_to_body(com) / 1000, ref.com_m, atol=1e-12)
    assert np.allclose(T @ I @ T.T * 1e-9, ref.inertia_kgm2, rtol=1e-10, atol=1e-15)


def export() -> dict:
    geom, pcb = load_geom(), load_pcb()
    defs = load_espdrone_defines(DEFAULT_TARGET)
    u3 = pcb["U3"]
    half = params.get("mpu_thick_mm") / 2.0
    z = geom["fc_z"] - half if u3["side"] == "B" else geom["fc_z"] + 1.0 + half
    pcb_remap = analytic_remap()
    data = {
        "sumber": {"target": DEFAULT_TARGET, "firmware": "ESP-Drone 9d5a4f8 (sim/ref/esp-drone)"},
        "params": [{"id": k, "value": p.value, "lo": p.lo, "hi": p.hi, "unit": p.satuan, "status": p.status,
                    "note": p.sumber} for k, p in params.PARAMS.items()],
        "mass_parts": {"camera": mass_parts(geom, pcb, True), "no_camera": mass_parts(geom, pcb, False)},
        "T_model_to_body": _l(_T_MODEL_TO_BODY),
        "layout": {"pos_body_m": _l(layout_from(geom).pos_body_m), "spin": [1, -1, 1, -1]},
        "prop_d_m": geom["prop_d"] / 1000.0,
        "z_min_m": Z_MIN_MODEL_MM / 1000.0,
        "imu": {"axes_body": _l(chip_axes_body(chip_axes_model(u3["pads_model"]))),
                "pos_body_m": _l(model_to_body([u3["pos_model_mm"][0], u3["pos_model_mm"][1], z]) / 1000.0),
                "side": u3["side"],
                "remap_pcb": {"perm": list(pcb_remap.perm), "sign": list(pcb_remap.sign)},
                "remap_stock": {"perm": list(AxisRemap.FIRMWARE_DEFAULT.perm), "sign": list(AxisRemap.FIRMWARE_DEFAULT.sign)}},
        "defines": {k: float(defs[k]) for k in DEFINE_KEYS},
        "wdt_ms": {"stabilize": 500, "shutdown": 2000},
        "room": ruang_ke_dict(Ruang()),
        "mesh": mesh_payload(True),
    }
    for cam in (True, False):
        _combine_check(data["mass_parts"]["camera" if cam else "no_camera"], cam, geom, pcb)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
    return data


if __name__ == "__main__":
    d = export()
    print(f"{OUT}: {OUT.stat().st_size / 1024:.0f} KB, {len(d['params'])} parameter, "
          f"{len(d['mass_parts']['camera'])} bagian massa, remap PCB {d['imu']['remap_pcb']}")
