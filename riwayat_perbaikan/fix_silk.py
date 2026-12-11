"""TODO 5: rapikan silkscreen.
- Sembunyikan semua teks referensi di silkscreen (JLC merakit dari BOM/CPL; 1 mm terlalu padat di 29x29 mm).
- Hapus teks board lama yang menabrak ("FRONT ^" di bawah modul U1, "ESP32-S3 WHOOP FC" di dekat J1).
- Tambah label fungsional 0.8 mm di tempat yang benar-benar kosong (dicari otomatis).
Pakai: python silk_fix.py <in.kicad_pcb> <out.kicad_pcb>   (.kicad_pro bernama sama harus ada)"""
import pcbnew, sys, os, math
src, dst = sys.argv[1], sys.argv[2]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro')
b = pcbnew.LoadBoard(src); M = pcbnew.FromMM; mm = pcbnew.ToMM; V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
H, TH = 0.8, 0.15
OLD = {'FRONT ^', 'ESP32-S3 WHOOP FC'}
# label: (teks, sisi, target x, y, radius cari[, rotasi yang boleh]). BOOT tidak muat (tombol bawah = BOOT, lihat README)
LABELS = [('M1', 'B', 109.3, 89.6, 2.5), ('M2', 'B', 109.5, 110.4, 2.5), ('M3', 'B', 90.6, 110.6, 3.0),
          ('M4', 'B', 90.1, 89.6, 2.5), ('BAT', 'B', 100.2, 113.4, 1.5), ('-', 'B', 102.7, 110.0, 1.2),
          ('RST', 'F', 111.5, 89.7, 1.2),           ('FRONT ^', 'F', 91.5, 88.5, 3.0, (0,)), ('WHOOP FC', 'B', 100.0, 100.0, 9.5)]

if any(isinstance(t, pcbnew.PCB_TEXT) and t.GetText() == 'RST' for t in b.GetDrawings()):
    print('Sudah diterapkan. Tidak ada yang diubah.'); sys.exit(0)

# 1. sembunyikan referensi
for fp in b.GetFootprints(): fp.Reference().SetVisible(False)
# 2. hapus teks board lama
old = [t for t in b.GetDrawings() if isinstance(t, pcbnew.PCB_TEXT) and t.GetText() in OLD]
for t in old: b.Remove(t)

def side_layers(s):
    return (pcbnew.F_SilkS, pcbnew.F_Cu, pcbnew.F_CrtYd, pcbnew.F_Mask) if s == 'F' else (pcbnew.B_SilkS, pcbnew.B_Cu, pcbnew.B_CrtYd, pcbnew.B_Mask)
holes = [pcbnew.SHAPE_CIRCLE(pcbnew.VECTOR2I(M(x), M(y)), M(1.6)) for x in (87.25, 112.75) for y in (87.25, 112.75)]   # tiang frame d 3.2
placed = []
def obstacles(s):
    S, C, CY, MK = side_layers(s)
    obs = []
    for fp in b.GetFootprints():
        for p in fp.Pads():
            if p.IsOnLayer(C) or p.IsOnLayer(MK) or p.GetDrillSizeX() > 0:
                obs.append(('shape', p.GetEffectiveShape(C if p.IsOnLayer(C) else pcbnew.F_Cu), 0.2))
        for g in fp.GraphicalItems():
            if g.GetLayer() == S and (not isinstance(g, pcbnew.PCB_TEXT) or g.IsVisible()):
                obs.append(('shape', g.GetEffectiveShape(S), 0.15))
        if fp.IsFlipped() == (s == 'B'):     # badan komponen = kotak grafis layer Fab
            FAB = pcbnew.F_Fab if s == 'F' else pcbnew.B_Fab
            gs = [g for g in fp.GraphicalItems() if g.GetLayer() == FAB and not isinstance(g, pcbnew.PCB_TEXT)]
            if gs:
                bb = gs[0].GetBoundingBox()
                for g in gs[1:]: bb.Merge(g.GetBoundingBox())
                obs.append(('shape', pcbnew.SHAPE_RECT(bb.GetOrigin(), bb.GetWidth(), bb.GetHeight()), 0.1))
            else:
                fp.BuildCourtyardCaches(); cy = fp.GetCourtyard(CY)
                if cy.OutlineCount(): obs.append(('poly', cy, 0.05))
    for t in b.GetTracks():
        if t.GetClass() == 'PCB_VIA': obs.append(('shape', t.GetEffectiveShape(C), 0.1))
    for d in b.GetDrawings():
        if d.GetLayer() == S: obs.append(('shape', d.GetEffectiveShape(S), 0.15))
    return obs
def glyph_box(txt):     # kotak dari poligon huruf sebenarnya (GetBoundingBox() terlalu longgar)
    ps = pcbnew.SHAPE_POLY_SET(); txt.TransformTextToPolySet(ps, 0, M(0.005), pcbnew.ERROR_INSIDE)
    return ps.BBox()
def fits(txt, obs, s):
    bb = glyph_box(txt)
    l, t, r, btm = mm(bb.GetLeft()), mm(bb.GetTop()), mm(bb.GetRight()), mm(bb.GetBottom())
    if l < 85.5 + 0.35 or t < 85.5 + 0.35 or r > 114.5 - 0.35 or btm > 114.5 - 0.35: return False
    rect = pcbnew.SHAPE_RECT(bb.GetOrigin(), bb.GetWidth(), bb.GetHeight())
    for h in holes:
        if rect.Collide(h, M(0.3)): return False
    for kind, o, clr in obs:
        if kind == 'shape':
            if o.Collide(rect, M(clr)): return False
        else:
            if o.Collide(rect, M(clr)): return False
    for ps, pside in placed:
        if pside == s and ps.Collide(rect, M(0.3)): return False
    return True
for text, s, tx, ty, rad, *rots in LABELS:
    rots = rots[0] if rots else (0, 90)
    S = side_layers(s)[0]; obs = obstacles(s)
    t = pcbnew.PCB_TEXT(b); t.SetText(text); t.SetLayer(S)
    t.SetTextSize(pcbnew.VECTOR2I(M(H), M(H))); t.SetTextThickness(M(TH))
    if s == 'B': t.SetMirrored(True)
    best = None; n = int(rad / 0.1)
    for rot in rots:
        t.SetTextAngleDegrees(rot)
        for i in range(-n, n + 1):
            for j in range(-n, n + 1):
                x, y = tx + i * 0.1, ty + j * 0.1
                dd = math.hypot(x - tx, y - ty) + (0.6 if rot else 0)   # utamakan horizontal
                if dd > rad + 0.6 or (best and dd >= best[0]): continue
                t.SetPosition(V(x, y))
                if fits(t, obs, s): best = (dd, x, y, rot)
    if best is None:
        print(f'{text!r:12s} {s}: TIDAK ADA TEMPAT dalam r={rad}'); continue
    _, x, y, rot = best
    t.SetTextAngleDegrees(rot); t.SetPosition(V(x, y)); b.Add(t)
    bb = glyph_box(t); placed.append((pcbnew.SHAPE_RECT(bb.GetOrigin(), bb.GetWidth(), bb.GetHeight()), s))
    print(f'{text!r:12s} {s}: ({x:.2f}, {y:.2f}) rot {rot}  jarak {best[0]:.2f} mm dari target')
pcbnew.SaveBoard(dst, b); print('saved', dst)
