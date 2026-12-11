"""Ekspor posisi/orientasi U3 (MPU-6050), U1, dan pad J1-J5 dari PCB ke data/pcb_imu.json.

Jalankan dengan Python KiCad (bukan Anaconda), dari D:\\drone\\sim:
    D:\\KiCad\\bin\\python.exe export_pcb.py

Board hanya dibaca (LoadBoard), tidak pernah disimpan.
Rumus kicad_to_model disalin dari geom_frames.py karena Python KiCad tidak memakai
paket Anaconda.
"""
import hashlib
import json
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "..", "drone_fc.kicad_pcb")
OUT = os.path.join(HERE, "data", "pcb_imu.json")


def kicad_to_model(x_mm, y_mm):
    return (round(x_mm - 100.0, 6), round(100.0 - y_mm, 6))


def pos_mm(item):
    p = item.GetPosition()
    return kicad_to_model(pcbnew.ToMM(p.x), pcbnew.ToMM(p.y))


def main():
    board = pcbnew.LoadBoard(PCB)
    fps = {fp.GetReference(): fp for fp in board.GetFootprints()}
    out = {}
    for ref in ("U3", "U1"):
        fp = fps[ref]
        pads = {}
        for pad in fp.Pads():
            num = pad.GetNumber()
            if num == "":          # pad paste tanpa nomor
                continue
            pads[num] = pos_mm(pad)
        out[ref] = {
            "pos_model_mm": pos_mm(fp),
            "side": "B" if fp.IsFlipped() else "F",
            "rot_deg": fp.GetOrientationDegrees(),
            "footprint": fp.GetFPIDAsString(),
            "pads_model": pads,
        }
    for ref in ("J1", "J2", "J3", "J4", "J5"):
        fp = fps[ref]
        pads = {pad.GetNumber(): pos_mm(pad) for pad in fp.Pads() if pad.GetNumber() in ("1", "2")}
        out[ref] = {"pos_model_mm": pos_mm(fp), "pad1": pads["1"], "pad2": pads["2"]}
    with open(PCB, "rb") as f:
        out["source_sha256"] = hashlib.sha256(f.read()).hexdigest()   # dicek oleh geom_frames.load_pcb
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    print("ditulis:", OUT, "| U3", out["U3"]["pos_model_mm"], "sisi", out["U3"]["side"])


if __name__ == "__main__":
    sys.exit(main())
