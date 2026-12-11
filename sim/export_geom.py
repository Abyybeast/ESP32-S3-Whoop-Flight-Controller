"""Ekspor besaran geometri dari model OpenSCAD ke data/geom.json.

File di D:\\drone\\3d tidak diubah: drone.scad, fc_pcb.scad, dan pcb_data.scad disalin ke
folder sementara, salinan drone.scad diberi satu baris `echo(SIMGEOM=[...])`, lalu
OpenSCAD dijalankan dengan part="none" (tanpa geometri) dan ekspor .echo.
OpenSCAD 2021 bisa keluar dengan kode 1 untuk objek kosong; yang diperiksa isi file .echo.
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCAD_DIR = HERE.parent / "3d"
DATA = HERE / "data"
OPENSCAD = Path(r"D:\OpenSCAD\openscad.com")
SCAD_FILES = ("drone.scad", "fc_pcb.scad", "pcb_data.scad")
FIX_CMD = r"D:\Anaconda\python.exe export_geom.py   (dari D:\drone\sim)"

GEOM_KEYS = ["fc_z", "fc_top", "plate_t", "prop_z", "prop_d", "duct_h", "motor_top", "motor_len", "motor_d", "mo",
             "batt", "batt_top", "batt_bot", "batt_y", "tray_t", "cam_x", "cam_y", "cam_z", "cam_tilt", "cam_w",
             "cam_h", "cam_d", "cam_lens_d", "cam_lens_l"]

_ECHO_RE = re.compile(r"ECHO:\s*SIMGEOM\s*=\s*(\[.*\])\s*$", re.M)


def parse_echo(text: str) -> dict:
    """Ambil baris `ECHO: SIMGEOM = [...]` menjadi dict menurut GEOM_KEYS."""
    m = _ECHO_RE.search(text)
    if not m:
        raise ValueError("baris 'ECHO: SIMGEOM = [...]' tidak ditemukan di keluaran OpenSCAD")
    values = json.loads(m.group(1).replace("undef", "null"))
    if len(values) != len(GEOM_KEYS):
        raise ValueError(f"SIMGEOM berisi {len(values)} nilai, diharapkan {len(GEOM_KEYS)}")
    missing = [k for k, v in zip(GEOM_KEYS, values) if v is None]
    if missing:
        raise ValueError("variabel OpenSCAD tidak terdefinisi (undef): " + ", ".join(missing))
    return dict(zip(GEOM_KEYS, values))


def export_geom(out: Path | None = None, scad_dir: Path = SCAD_DIR, openscad: Path = OPENSCAD) -> dict:
    """Jalankan OpenSCAD pada salinan model, tulis dan kembalikan geom.json."""
    out = Path(out) if out else DATA / "geom.json"
    if not Path(openscad).exists():
        raise FileNotFoundError(f"OpenSCAD tidak ditemukan di {openscad}. Pasang OpenSCAD 2021.01 di D:\\OpenSCAD, "
                                f"lalu jalankan ulang: {FIX_CMD}")
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        for name in ("drone.scad", "fc_pcb.scad", "pcb_data.scad"):
            shutil.copy2(scad_dir / name, tmp / name)
        # Echo ditaruh di AWAL salinan: rantai `if (part == ...)` di akhir drone.scad ditutup
        # assert untuk part tak dikenal, jadi baris di akhir file tidak pernah tereksekusi.
        # Variabel tingkat atas OpenSCAD berlaku di seluruh file, jadi nilainya tetap terbaca.
        src = (tmp / "drone.scad").read_text(encoding="utf-8")
        (tmp / "drone.scad").write_text("echo(SIMGEOM=[" + ", ".join(GEOM_KEYS) + "]);\n" + src, encoding="utf-8")
        echo = tmp / "out.echo"
        proc = subprocess.run([str(openscad), "-o", str(echo), "-D", 'part="none"', str(tmp / "drone.scad")],
                              capture_output=True, text=True, timeout=300)
        text = echo.read_text(encoding="utf-8", errors="replace") if echo.exists() else ""
        if "SIMGEOM" not in text:
            text += "\n" + proc.stdout + "\n" + proc.stderr
        try:
            geom = parse_echo(text)
        except ValueError as e:
            raise ValueError(f"{e}\n--- keluaran OpenSCAD (kode {proc.returncode}) ---\n{proc.stderr[-2000:]}\n"
                             f"Perbaiki model di 3d/, lalu jalankan ulang: {FIX_CMD}") from e
    geom["_sumber_sha256"] = scad_sha256(scad_dir)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(geom, indent=1), encoding="utf-8")
    return geom


def scad_sha256(scad_dir: Path = SCAD_DIR) -> str:
    from geom_frames import file_sha256
    return file_sha256([Path(scad_dir) / n for n in SCAD_FILES])


def load_geom() -> dict:
    """Baca data/geom.json; buat ulang lewat OpenSCAD kalau belum ada atau model 3D sudah berubah."""
    path = DATA / "geom.json"
    if path.exists():
        geom = json.loads(path.read_text(encoding="utf-8"))
        if geom.get("_sumber_sha256") == scad_sha256():
            return geom
        print("[peringatan] geom.json dibuat dari model 3D versi lain (atau tanpa hash); dibuat ulang lewat OpenSCAD ...")
    return export_geom(path)


if __name__ == "__main__":
    g = export_geom()
    print(json.dumps(g, indent=1))
