"""Tulis BOM_drone_fc.csv dari design.py, termasuk kolom LCSC.
Bagian dengan bom=False (pad solder J1-J5) tidak ikut.
Pakai (dari folder generator):  D:\\KiCad\\bin\\python.exe gen_bom.py"""
import csv, os, sys
from collections import OrderedDict
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from design import parts, LCSC

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BOM_drone_fc.csv")
g = OrderedDict()
for p in parts:
    if not p.get("bom", True):
        continue
    g.setdefault((p["value"], p["fp"], p["mpn"]), []).append(p["ref"])
missing = []
with open(OUT, "w", newline="", encoding="utf-8") as f:
    w = csv.writer(f)
    w.writerow(["Jumlah", "Referensi", "Nilai", "Footprint", "MPN / Part", "LCSC", "Part LCSC (terverifikasi)"])
    for (v, fp, m), refs in g.items():
        base = fp.split(":")[-1]
        lc, desc = LCSC.get((v, base), ("", ""))
        if not lc:
            missing.append(" ".join(refs))
        w.writerow([len(refs), " ".join(refs), v, base, m, lc, desc])
print(len(g), "baris BOM ->", OUT)
print("tanpa LCSC:", missing or "tidak ada")
