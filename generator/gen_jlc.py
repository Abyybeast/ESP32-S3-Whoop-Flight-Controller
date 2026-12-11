"""Buat file produksi JLCPCB di ../produksi/:
  - CPL_JLCPCB.csv  : posisi komponen (Designator, Val, Package, Mid X, Mid Y, Rotation, Layer)
  - BOM_JLCPCB.csv  : Comment, Designator, Footprint, LCSC Part #   (dari design.py, bom=False dilewati)
  - drone_fc_gerber_jlcpcb.zip : isi folder gerber/ (Gerber + drill), harus sudah diekspor dulu
Lalu cek bahwa designator di CPL dan BOM sama persis.
Pakai (dari folder generator):  D:\\KiCad\\bin\\python.exe gen_jlc.py"""
import csv, os, subprocess, sys, tempfile, zipfile
from collections import OrderedDict
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from design import parts, LCSC

OUT = os.path.join(ROOT, "produksi")
PCB = os.path.join(ROOT, "drone_fc.kicad_pcb")
CLI = r"D:\KiCad\bin\kicad-cli.exe"
os.makedirs(OUT, exist_ok=True)

# --- CPL dari kicad-cli (atribut exclude_from_pos_files dihormati)
tmp = os.path.join(tempfile.gettempdir(), "drone_fc_pos.csv")
subprocess.run([CLI, "pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both",
                "--exclude-dnp", "-o", tmp, PCB], check=True, capture_output=True)
cpl = list(csv.DictReader(open(tmp, encoding="utf-8")))
with open(os.path.join(OUT, "CPL_JLCPCB.csv"), "w", newline="", encoding="utf-8") as f:
    w = csv.writer(f)
    w.writerow(["Designator", "Val", "Package", "Mid X", "Mid Y", "Rotation", "Layer"])
    for r in cpl:
        w.writerow([r["Ref"], r["Val"], r["Package"], r["PosX"], r["PosY"], r["Rot"],
                    "Top" if r["Side"] == "top" else "Bottom"])
cpl_refs = {r["Ref"] for r in cpl}

# --- BOM JLC
g = OrderedDict()
for p in parts:
    if p.get("bom", True):
        g.setdefault((p["value"], p["fp"].split(":")[-1]), []).append(p["ref"])
bom_refs, missing = set(), []
with open(os.path.join(OUT, "BOM_JLCPCB.csv"), "w", newline="", encoding="utf-8") as f:
    w = csv.writer(f)
    w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
    for (v, fp), refs in g.items():
        lc = LCSC.get((v, fp), ("", ""))[0]
        if not lc: missing.append(",".join(refs))
        w.writerow([v, ",".join(refs), fp, lc])
        bom_refs |= set(refs)

# --- zip Gerber + drill
gdir = os.path.join(OUT, "gerber")
files = sorted(fn for fn in os.listdir(gdir) if not fn.endswith(".gbrjob")) if os.path.isdir(gdir) else []
if files:
    with zipfile.ZipFile(os.path.join(OUT, "drone_fc_gerber_jlcpcb.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for fn in files: z.write(os.path.join(gdir, fn), fn)

print("CPL:", len(cpl), "komponen (", sum(r["Side"] == "top" for r in cpl), "atas,", sum(r["Side"] == "bottom" for r in cpl), "bawah )")
print("BOM:", len(g), "baris,", len(bom_refs), "komponen; tanpa LCSC:", missing or "tidak ada")
print("zip:", len(files), "file")
if cpl_refs != bom_refs:
    print("BEDA! hanya di CPL:", sorted(cpl_refs - bom_refs), " hanya di BOM:", sorted(bom_refs - cpl_refs)); sys.exit(1)
print("OK: designator CPL dan BOM sama persis")
