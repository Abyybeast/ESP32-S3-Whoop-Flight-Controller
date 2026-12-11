"""Ekspor geometri PCB (outline, lubang, badan komponen) ke 3d/pcb_data.scad.

Jalankan:  D:\KiCad\bin\python.exe generator\gen_scad.py
Koordinat keluaran (mm): X = x_kicad - 100, Y = -(y_kicad - 100)  -> +Y = DEPAN, +X = kanan.
Badan komponen = bounding box layer Fab; tinggi diambil dari model .wrl KiCad,
kalau model tidak ada dipakai tabel HEIGHT_FALLBACK (nilai datasheet).
"""
import os, re, math, pcbnew

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PCB = os.path.join(ROOT, "drone_fc.kicad_pcb")
OUT = os.path.join(ROOT, "3d", "pcb_data.scad")
MODELS = r"D:\KiCad\share\kicad\3dmodels"
CX, CY = 100.0, 100.0

HEIGHT_FALLBACK = {               # mm, dari datasheet
    "ESP32-S2-MINI-1": 2.4,        # S3-MINI-1 juga 15.4x20.5x2.4
    "JST_PH_B2B-PH-SM4-TB": 6.0,
    "SolderPad_": 0.05,            # pad solder J1-J5 (opsi C), hanya tembaga
    "USB_C_Receptacle_HRO_TYPE-C-31-M-12": 3.16,
    "Texas_DRC0010J": 1.0,
    "InvenSense_QFN-24": 0.95,
}

def X(x): return round(pcbnew.ToMM(x) - CX, 3)
def Y(y): return round(-(pcbnew.ToMM(y) - CY), 3)

# Footprint yang model 3D-nya hanya pengganti kosmetik (fix_3dmodels.py, 2026-11-29): tinggi model pengganti
# lebih rendah dari datasheet (U2 0.92, U3 0.77), jadi untuk cek tabrakan selalu pakai nilai datasheet.
HEIGHT_OVERRIDE = {"Texas_DRC0010J": 1.0, "InvenSense_QFN-24": 0.95}

# Badan asli lebih panjang dari outline Fab: ESP32-S3-MINI-1 = 15.4 x 20.5 mm (datasheet v1.7), sedangkan
# outline Fab footprint ESP32-S2-MINI-1 hanya 20.0 mm. Kekurangan 0.5 mm ada di ujung antena, jadi bbox
# diperpanjang ke arah antena (rotasi 0 = antena ke +Y, sama dengan esp32_body di fc_pcb.scad).
ANTENNA_EXTEND = {"ESP32-S2-MINI-1": 0.5}

def antenna_extend(fp, x0, y0, x1, y1):
    name = fp.GetFPID().GetLibItemName().wx_str()
    for k, e in ANTENNA_EXTEND.items():
        if name.startswith(k):
            a = math.radians(fp.GetOrientationDegrees())
            dx, dy = -math.sin(a), math.cos(a)          # arah antena di koordinat keluaran
            if dy > 0.5:    y1 += e
            elif dy < -0.5: y0 -= e
            elif dx > 0.5:  x1 += e
            else:           x0 -= e
            return round(x0, 3), round(y0, 3), round(x1, 3), round(y1, 3)
    return x0, y0, x1, y1

_wrl_cache = {}
def wrl_height(fp):
    name = fp.GetFPID().GetLibItemName().wx_str()
    for k, v in HEIGHT_OVERRIDE.items():
        if name.startswith(k):
            return v
    for m in fp.Models():
        fn = m.m_Filename.replace("${KICAD9_3DMODEL_DIR}", MODELS).replace("${KICAD8_3DMODEL_DIR}", MODELS)
        fn = os.path.splitext(fn)[0] + ".wrl"
        if fn not in _wrl_cache:
            h = None
            if os.path.exists(fn):
                t = open(fn, encoding="utf-8", errors="ignore").read()
                zs = []
                for mm in re.finditer(r"point\s*\[([^\]]*)\]", t):
                    nums = [float(v) for v in re.split(r"[\s,]+", mm.group(1).strip()) if v]
                    zs += nums[2::3]
                if zs:
                    h = round(max(zs) * 2.54 * m.m_Scale.z + m.m_Offset.z, 2)
            _wrl_cache[fn] = h
        if _wrl_cache[fn]:
            return _wrl_cache[fn]
    name = fp.GetFPID().GetLibItemName().wx_str()
    for k, v in HEIGHT_FALLBACK.items():
        if name.startswith(k):
            return v
    return 1.0

def kind(fp):
    n = fp.GetFPID().GetLibItemName().wx_str()
    ref = fp.GetReference()
    if n.startswith("ESP32"): return "esp32"
    if n.startswith("USB_C"): return "usbc"
    if n.startswith("SolderPad_"): return "pad"
    if n.startswith("JST_PH"): return "jst_ph"
    if "PicoBlade" in n: return "picoblade"
    if n.startswith("PinHeader"): return "header"
    if n.startswith("SW_"): return "button"
    if n.startswith("LED"): return "led_" + fp.GetValue().lower()
    if n.startswith(("C_", "R_")): return "cap" if ref.startswith("C") else "res"
    if n.startswith("L_"): return "inductor"
    return "ic"

def fab_bbox(fp):
    lay = pcbnew.B_Fab if fp.IsFlipped() else pcbnew.F_Fab
    bb = None
    for it in fp.GraphicalItems():
        if it.GetLayer() != lay or isinstance(it, (pcbnew.PCB_TEXT,)):
            continue
        r = it.GetBoundingBox()
        if bb is None: bb = r
        else: bb.Merge(r)
    if bb is None:
        bb = fp.GetBoundingBox(False)
    return bb

b = pcbnew.LoadBoard(PCB)
thick = pcbnew.ToMM(b.GetDesignSettings().GetBoardThickness())

poly = pcbnew.SHAPE_POLY_SET()
b.GetBoardPolygonOutlines(poly)
ol = poly.Outline(0)
outline = [(X(ol.CPoint(i).x), Y(ol.CPoint(i).y)) for i in range(ol.PointCount())]

holes = []
for d in b.GetDrawings():
    if d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_CIRCLE:
        holes.append((X(d.GetCenter().x), Y(d.GetCenter().y), round(2 * pcbnew.ToMM(d.GetRadius()), 3)))

rows = []
pads = []   # pad solder kabel (jenis "pad"): [ref, nomor_pad, sisi, x0, y0, x1, y1]
for fp in sorted(b.GetFootprints(), key=lambda f: f.GetReference()):
    if kind(fp) == "pad":
        for p in sorted(fp.Pads(), key=lambda q: q.GetNumber()):
            pb = p.GetBoundingBox()
            py0, py1 = sorted((Y(pb.GetTop()), Y(pb.GetBottom())))
            pads.append((fp.GetReference(), p.GetNumber(), "B" if fp.IsFlipped() else "F",
                         X(pb.GetLeft()), py0, X(pb.GetRight()), py1))
    bb = fab_bbox(fp)
    x0, x1 = X(bb.GetLeft()), X(bb.GetRight())
    y0, y1 = sorted((Y(bb.GetTop()), Y(bb.GetBottom())))
    x0, y0, x1, y1 = antenna_extend(fp, x0, y0, x1, y1)
    mpins = re.search(r"_1x(\d+)_", fp.GetFPID().GetLibItemName().wx_str())
    rows.append((fp.GetReference(), kind(fp), "B" if fp.IsFlipped() else "F",
                 x0, y0, x1, y1, wrl_height(fp),
                 X(fp.GetPosition().x), Y(fp.GetPosition().y), round(fp.GetOrientationDegrees(), 1),
                 int(mpins.group(1)) if mpins else 0))

with open(OUT, "w", encoding="utf-8") as f:
    f.write("// DIBUAT OTOMATIS oleh generator/gen_scad.py dari drone_fc.kicad_pcb -- jangan diedit manual.\n")
    f.write("// X = kanan, Y = depan (+Y = depan drone), satuan mm, pusat board = (0,0).\n\n")
    f.write("PCB_THICK = %s;\n" % thick)
    f.write("PCB_OUTLINE = [%s];\n" % ", ".join("[%s,%s]" % p for p in outline))
    f.write("PCB_HOLES = [%s];  // [x, y, diameter]\n" % ", ".join("[%s,%s,%s]" % h for h in holes))
    f.write("// [ref, jenis, sisi, x0, y0, x1, y1, tinggi, pos_x, pos_y, rotasi, jumlah_pin]\n")
    f.write("PCB_PARTS = [\n")
    for r in rows:
        f.write('  ["%s","%s","%s",%s,%s,%s,%s,%s,%s,%s,%s,%s],\n' % r)
    f.write("];\n")
    f.write("// pad solder kabel: [ref, nomor_pad, sisi, x0, y0, x1, y1]  (pad 1 = VBAT)\n")
    f.write("PCB_PADS = [\n")
    for r in pads:
        f.write('  ["%s","%s","%s",%s,%s,%s,%s],\n' % r)
    f.write("];\n")

print("ditulis:", OUT, "| komponen:", len(rows), "| titik outline:", len(outline))
for r in rows:
    print("%-4s %-10s %s  x[%7.2f %7.2f] y[%7.2f %7.2f] h=%.2f" % (r[0], r[1], r[2], r[3], r[5], r[4], r[6], r[7]))
