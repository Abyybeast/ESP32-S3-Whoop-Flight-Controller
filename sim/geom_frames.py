"""Kerangka acuan dan data geometri PCB.

Kerangka:
- KiCad: x kanan, y ke bawah gambar (= belakang drone), pusat board (100, 100) mm.
- Model 3D: X kanan, Y depan, Z atas, mm, pusat board (0, 0).
- Badan (firmware/Crazyflie): x depan, y kiri, z atas.

Semua konversi wajib lewat fungsi di sini.
"""
from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np

from firmware.fw_types import AxisRemap

DATA = Path(__file__).resolve().parent / "data"
PCB_FILE = Path(__file__).resolve().parents[1] / "drone_fc.kicad_pcb"
KICAD_PY = Path(r"D:\KiCad\bin\python.exe")
EXPORT_PCB = Path(__file__).resolve().parent / "export_pcb.py"
PCB_FIX_CMD = r"D:\KiCad\bin\python.exe export_pcb.py   (dari D:\drone\sim)"


def file_sha256(paths) -> str:
    """SHA-256 gabungan isi file (urutan sesuai daftar)."""
    h = hashlib.sha256()
    for p in paths:
        h.update(Path(p).read_bytes())
    return h.hexdigest()


def pcb_sha256() -> str:
    return file_sha256([PCB_FILE])


def _regenerate_pcb() -> None:
    """Jalankan export_pcb.py dengan Python KiCad (board hanya dibaca)."""
    if not KICAD_PY.exists():
        raise SystemExit(f"Python KiCad tidak ditemukan di {KICAD_PY}. Buat ulang data PCB dengan: {PCB_FIX_CMD}")
    proc = subprocess.run([str(KICAD_PY), str(EXPORT_PCB)], capture_output=True, text=True, timeout=300)
    if proc.returncode != 0:
        raise SystemExit(f"export_pcb.py gagal (kode {proc.returncode}):\n{proc.stderr[-1500:]}\n"
                         f"Jalankan manual: {PCB_FIX_CMD}")


# Matriks model -> badan: badan = (Y, -X, Z).
_T_MODEL_TO_BODY = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def kicad_to_model(x_mm: float, y_mm: float) -> tuple[float, float]:
    """Titik KiCad (mm) -> titik model (mm)."""
    return (float(x_mm) - 100.0, 100.0 - float(y_mm))


def model_to_body(v) -> np.ndarray:
    """Titik atau vektor model -> badan: (Y, -X, Z). Mendukung array (..., 3). Satuan tidak diubah."""
    v = np.asarray(v, dtype=float)
    return np.stack([v[..., 1], -v[..., 0], v[..., 2]], axis=-1)


def _mean(pads: dict, numbers) -> np.ndarray:
    return np.mean([pads[str(n)] for n in numbers], axis=0)


def chip_axes_model(pads: dict) -> np.ndarray:
    """Sumbu chip MPU-6050 di kerangka model, dari posisi pad QFN-24 (model, mm).

    ASUMSI (belum dicek ulang ke PDF; PS-MPU-6000A, gambar "Orientation of Axes of Sensitivity
    and Polarity of Rotation"): dilihat dari atas dengan titik pin 1 di kiri-atas,
    +X ke kanan (ke arah pin 13-18), +Y ke atas (ke arah pin 19-24), +Z keluar dari muka atas.
    Model sensor dan remap analitik sama-sama memakai asumsi ini, jadi simulasi tidak bisa
    mengujinya; uji meja (README, Firmware langkah 3) yang memastikan.
    Pin 1-6 di sisi kiri, 7-12 bawah, 13-18 kanan, 19-24 atas.

    Kembalian: matriks 3x3, kolom = sumbu X, Y, Z chip (vektor satuan, kerangka model).
    Zc = Xc x Yc, jadi pencerminan footprint di sisi bawah otomatis membalik Zc.
    """
    xc = _mean(pads, range(13, 19)) - _mean(pads, range(1, 7))
    yc = _mean(pads, range(19, 25)) - _mean(pads, range(7, 13))
    xc3 = np.array([xc[0], xc[1], 0.0]) / np.linalg.norm(xc)
    yc3 = np.array([yc[0], yc[1], 0.0]) / np.linalg.norm(yc)
    return np.column_stack([xc3, yc3, np.cross(xc3, yc3)])


def chip_axes_body(axes_model: np.ndarray) -> np.ndarray:
    """Sumbu chip (kolom) dari kerangka model ke kerangka badan."""
    return _T_MODEL_TO_BODY @ np.asarray(axes_model, dtype=float)


def remap_from_axes(axes_body: np.ndarray) -> AxisRemap:
    """Remap yang mengubah pembacaan chip menjadi sumbu badan: badan_i = sign_i * chip[perm_i].

    Hanya untuk orientasi sejajar sumbu (rotasi kelipatan 90 derajat).
    """
    m = np.asarray(axes_body, dtype=float)
    perm, sign = [], []
    for i in range(3):
        j = int(np.argmax(np.abs(m[i])))
        if abs(abs(m[i, j]) - 1.0) > 1e-6:
            raise ValueError(f"sumbu chip tidak sejajar sumbu badan: baris {i} = {m[i]}")
        perm.append(j)
        sign.append(int(np.sign(m[i, j])))
    if sorted(perm) != [0, 1, 2]:
        raise ValueError(f"sumbu chip tidak membentuk permutasi: {perm}")
    return AxisRemap(tuple(perm), tuple(sign))


def load_pcb() -> dict:
    """Baca data/pcb_imu.json (hasil export_pcb.py). DATA dibaca saat dipanggil."""
    path = Path(DATA) / "pcb_imu.json"
    if not path.exists():
        raise SystemExit(
            f"{path} tidak ada. Buat dulu dari D:\\drone\\sim dengan:\n"
            "  D:\\KiCad\\bin\\python.exe sim\\export_pcb.py   (atau: D:\\KiCad\\bin\\python.exe export_pcb.py)"
        )
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("source_sha256") != pcb_sha256():
        print(f"[peringatan] {path.name} dibuat dari drone_fc.kicad_pcb versi lain (atau tanpa hash); dibuat ulang ...")
        _regenerate_pcb()
        data = json.loads(path.read_text(encoding="utf-8"))
        if data.get("source_sha256") != pcb_sha256():
            raise SystemExit(f"{path} masih tidak cocok dengan drone_fc.kicad_pcb. Buat ulang dengan: {PCB_FIX_CMD}")
    for ref in data.values():
        if not isinstance(ref, dict):
            continue
        if "pads_model" in ref:
            ref["pads_model"] = {k: tuple(v) for k, v in ref["pads_model"].items()}
    return data
