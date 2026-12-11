"""Massa, titik berat, dan tensor inersia drone dari STL + massa tergumpal.

Bagian internal memakai kerangka model (mm, g, g*mm^2); hasil akhir `MassProps`
dalam kerangka badan dan SI. Titik acuan = pusat board (0, 0, 0) model.
Sebuah "bagian" adalah tuple (massa_g, com_mm, I_gmm2) dengan I terhadap com-nya sendiri.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import numpy as np

import params
from geom_frames import _T_MODEL_TO_BODY, model_to_body

STL_DIR = Path(__file__).resolve().parents[1] / "3d" / "stl"
Z_MIN_MODEL_MM = -9.2          # dasar tray (titik terendah drone)
HOLES_MM = [(12.75, 12.75), (-12.75, 12.75), (-12.75, -12.75), (12.75, -12.75)]
FC_SIZE_MM = (29.0, 29.0, 1.0)


@dataclass
class MassProps:
    mass_kg: float
    com_m: np.ndarray          # kerangka badan, relatif pusat board
    inertia_kgm2: np.ndarray   # 3x3 terhadap com, kerangka badan


def load_stl(path) -> np.ndarray:
    """Baca STL ASCII atau biner -> array (n, 3, 3) mm."""
    data = Path(path).read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:1000]:
        verts = [list(map(float, line.split()[1:4]))
                 for line in data.decode(errors="ignore").splitlines() if line.strip().startswith("vertex")]
        return np.array(verts, dtype=float).reshape(-1, 3, 3)
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return rec["v"].astype(float).reshape(-1, 3, 3)


def mesh_props(tris: np.ndarray, mass_g: float) -> tuple[np.ndarray, np.ndarray]:
    """Titik berat (mm) dan inersia terhadap titik berat (g*mm^2) mesh tertutup, kerapatan seragam.

    Integral tetrahedron bertanda terhadap titik asal; tidak bergantung arah winding.
    """
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    vol = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    s = a + b + c
    first = (vol[:, None] * s / 4.0).sum(0)
    outer = (np.einsum("ni,nj->nij", a, a) + np.einsum("ni,nj->nij", b, b) + np.einsum("ni,nj->nij", c, c)
             + np.einsum("ni,nj->nij", s, s))
    second = (vol[:, None, None] * outer / 20.0).sum(0)      # integral x x^T dV
    V = vol.sum()
    if V < 0:
        V, first, second = -V, -first, -second
    rho = mass_g / V
    com = first / V
    C = rho * second
    I_origin = np.trace(C) * np.eye(3) - C
    I_com = I_origin - mass_g * (np.dot(com, com) * np.eye(3) - np.outer(com, com))
    return com, I_com


def box_props(size, center, mass_g, rot: np.ndarray | None = None):
    x, y, z = size
    I = mass_g / 12.0 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])
    if rot is not None:
        I = rot @ I @ rot.T
    return (float(mass_g), np.asarray(center, dtype=float), I)


def cylinder_props(d, h, center, mass_g):
    """Silinder bersumbu z model."""
    r = d / 2.0
    ixx = mass_g * (3 * r * r + h * h) / 12.0
    return (float(mass_g), np.asarray(center, dtype=float), np.diag([ixx, ixx, mass_g * r * r / 2.0]))


def point_props(center, mass_g):
    return (float(mass_g), np.asarray(center, dtype=float), np.zeros((3, 3)))


def combine(parts) -> tuple[float, np.ndarray, np.ndarray]:
    """Gabungkan bagian (massa_g, com_mm, I_gmm2) dengan teorema sumbu sejajar."""
    m = sum(p[0] for p in parts)
    com = sum(p[0] * p[1] for p in parts) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in parts:
        d = ci - com
        I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, com, I


def assembled_meshes(geom: dict) -> dict[str, np.ndarray]:
    """STL di posisi rakit (mm model). tray.stl dan cam_mount.stl diekspor di posisi cetak."""
    frame = load_stl(STL_DIR / "frame.stl")
    tray = load_stl(STL_DIR / "tray.stl").copy()
    tray[..., 2] *= -1.0                        # part "tray" = mirror([0,0,1]) tray()
    cam = load_stl(STL_DIR / "cam_mount.stl").copy()
    cam[..., 2] += geom["fc_top"]               # part "cam_mount" = translate([0,0,-fc_top]) cam_mount()
    return {"frame": frame, "tray": tray, "cam_mount": cam}


def _rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def build_parts(geom: dict, pcb: dict, prm: Callable[[str], float] = params.get, with_camera=True) -> list:
    meshes = assembled_meshes(geom)
    g = geom
    parts = [
        (prm("m_frame"), *mesh_props(meshes["frame"], prm("m_frame"))),
        (prm("m_tray"), *mesh_props(meshes["tray"], prm("m_tray"))),
        box_props(FC_SIZE_MM, (0, 0, g["fc_z"] + 0.5), prm("m_fc")),
        box_props(g["batt"], (0, g["batt_y"], (g["batt_top"] + g["batt_bot"]) / 2), prm("m_battery")),
        point_props((0, 0, g["fc_z"]), prm("m_wires")),
    ]
    for sx in (1, -1):
        for sy in (1, -1):
            x, y = sx * g["mo"], sy * g["mo"]
            parts.append(cylinder_props(g["motor_d"], g["motor_len"], (x, y, g["motor_top"] - g["motor_len"] / 2),
                                        prm("m_motor")))
            parts.append(cylinder_props(g["prop_d"], 1.0, (x, y, g["prop_z"]), prm("m_prop")))
    for hx, hy in HOLES_MM:
        parts.append(point_props((hx, hy, g["fc_top"]), prm("m_screws") / 4))
    if with_camera:
        parts.append((prm("m_cam_mount"), *mesh_props(meshes["cam_mount"], prm("m_cam_mount"))))
        # Kotak kamera di kerangka lokal cam_frame(): x [-w/2, w/2], y [-cam_d, 0], z [0, cam_h].
        R = _rot_x(g["cam_tilt"])
        local_c = np.array([0.0, -g["cam_d"] / 2, g["cam_h"] / 2])
        center = np.array([g["cam_x"], g["cam_y"], g["cam_z"]]) + R @ local_c
        parts.append(box_props((g["cam_w"], g["cam_d"], g["cam_h"]), center, prm("m_camera"), rot=R))
    return parts


def drone_mass_props(geom: dict, pcb: dict, prm: Callable[[str], float] = params.get,
                     with_camera: bool = True) -> MassProps:
    m_g, com_mm, I_gmm2 = combine(build_parts(geom, pcb, prm, with_camera))
    T = _T_MODEL_TO_BODY
    return MassProps(mass_kg=m_g / 1000.0, com_m=model_to_body(com_mm) / 1000.0,
                     inertia_kgm2=T @ I_gmm2 @ T.T * 1e-9)
