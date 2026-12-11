"""Data mesh untuk tampilan 3D (viewer live dan replay), semua dalam kerangka BADAN, meter.

Titik acuan = pusat board (0, 0, 0) model, sama dengan simulator; viewer menaruh grup drone di
posisi titik berat dunia lalu menggeser isinya sebesar -com_body_m.
STL di-konversi dengan assembled_meshes (posisi rakit) lalu model_to_body. Tray dicerminkan
sehingga winding-nya terbalik: viewer memakai material DoubleSide.
"""
from __future__ import annotations

import base64
import math

import numpy as np

from export_geom import load_geom
from geom_frames import _T_MODEL_TO_BODY, load_pcb, model_to_body
from mass_props import FC_SIZE_MM, _rot_x, assembled_meshes, drone_mass_props
from physics import layout_from

WARNA = {"frame": "#3a3f47", "tray": "#5a6270", "cam_mount": "#c86b2a", "fc": "#1f6f3f", "baterai": "#2a4f9e",
         "kamera": "#151515"}
FOV_FPV_DEG = 120


def _b64(tris_mm: np.ndarray) -> str:
    v = model_to_body(tris_mm.reshape(-1, 3)) / 1000.0
    return base64.b64encode(np.ascontiguousarray(v, dtype="<f4").tobytes()).decode("ascii")


def _quat_dari_rot(M: np.ndarray) -> list:
    """Matriks rotasi -> kuaternion (w, x, y, z)."""
    t = M[0, 0] + M[1, 1] + M[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (M[2, 1] - M[1, 2]) / s, (M[0, 2] - M[2, 0]) / s, (M[1, 0] - M[0, 1]) / s)
    else:
        i = int(np.argmax([M[0, 0], M[1, 1], M[2, 2]]))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1.0 + M[i, i] - M[j, j] - M[k, k]) * 2
        v = [0.0, 0.0, 0.0]
        v[i] = 0.25 * s
        v[j] = (M[j, i] + M[i, j]) / s
        v[k] = (M[k, i] + M[i, k]) / s
        q = ((M[k, j] - M[j, k]) / s, *v)
    return [float(x) for x in q]


def _kotak(nama, pusat_model_mm, ukuran_model_mm, rot_model=None) -> dict:
    """Kotak model (sumbu model) -> kotak badan: ukuran (sy, sx, sz), rotasi T R T^T."""
    sx, sy, sz = ukuran_model_mm
    T = _T_MODEL_TO_BODY
    R = np.eye(3) if rot_model is None else rot_model
    return {"nama": nama, "pusat": [float(v) for v in model_to_body(pusat_model_mm) / 1000.0],
            "ukuran": [sy / 1000.0, sx / 1000.0, sz / 1000.0], "quat": _quat_dari_rot(T @ R @ T.T),
            "warna": WARNA[nama]}


def mesh_payload(with_camera: bool = True) -> dict:
    g, pcb = load_geom(), load_pcb()
    m = assembled_meshes(g)
    meshes = [{"nama": n, "warna": WARNA[n], "posisi_b64": _b64(m[n])} for n in ("frame", "tray")]
    kotak = [_kotak("fc", (0.0, 0.0, g["fc_z"] + 0.5), FC_SIZE_MM),
             _kotak("baterai", (0.0, g["batt_y"], (g["batt_top"] + g["batt_bot"]) / 2), g["batt"])]
    R = _rot_x(g["cam_tilt"])
    cam0 = np.array([g["cam_x"], g["cam_y"], g["cam_z"]])
    if with_camera:
        meshes.append({"nama": "cam_mount", "warna": WARNA["cam_mount"], "posisi_b64": _b64(m["cam_mount"])})
        pusat = cam0 + R @ np.array([0.0, -g["cam_d"] / 2, g["cam_h"] / 2])
        kotak.append(_kotak("kamera", pusat, (g["cam_w"], g["cam_d"], g["cam_h"]), R))
    lensa = cam0 + R @ np.array([0.0, g["cam_lens_l"], 0.55 * g["cam_h"]])
    lay = layout_from(g)
    motor = [{"pos": [float(v) for v in lay.pos_body_m[i]], "spin": int(lay.spin[i]), "prop_d_m": g["prop_d"] / 1000.0,
              "motor_d_m": g["motor_d"] / 1000.0, "motor_len_m": g["motor_len"] / 1000.0,
              "motor_atas_z_m": g["motor_top"] / 1000.0} for i in range(4)]
    mp = drone_mass_props(g, pcb, with_camera=with_camera)
    return {"com_body_m": [float(v) for v in mp.com_m], "massa_kg": float(mp.mass_kg), "meshes": meshes, "kotak": kotak,
            "motor": motor,
            "kamera_fpv": {"pos": [float(v) for v in model_to_body(lensa) / 1000.0], "tilt_deg": g["cam_tilt"],
                           "fov_deg": FOV_FPV_DEG}}
