"""J10 (2026-11-29): pad solder daya kamera FPV AIO di sisi atas depan-kiri.
  - Footprint drone:SolderPad_Cam_J10 (pad 1 '+' = VBAT, pad 2 '-' = GND), gaya sama dengan J1-J5.
  - Pad 1 disambung ke via VBAT (92.45, 88.65) yang sudah ada (In2/B.Cu); pad 2 solid ke pour GND F.Cu.
  - Teks "FRONT ^" ditata ulang dan label "CAM" ditambahkan (dicari tempat kosong otomatis).
Skematik harus sudah berisi J10 (design.py + gen_sch.py). Ada guard: berhenti kalau J10 sudah ada di board.
Pakai: python fix_cam.py <in.kicad_pcb> <out.kicad_pcb> <uuid simbol J10>"""
import pcbnew, sys, os, math
src, dst, sym_uuid = sys.argv[1], sys.argv[2], sys.argv[3]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro')
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # root proyek (script ada di riwayat_perbaikan/)
LIB = os.path.join(HERE, 'drone.pretty')
M = pcbnew.FromMM; mm = pcbnew.ToMM; V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
FPNAME = 'SolderPad_Cam_J10'
MOD = '''(footprint "SolderPad_Cam_J10"
	(version 20241229)
	(generator "pcbnew")
	(generator_version "9.0")
	(layer "F.Cu")
	(descr "Pad solder daya kamera FPV AIO 5.8 GHz (VBAT/GND), 2026-11-29. Dibuat oleh fix_cam.py")
	(tags "solder pad wire camera FPV")
	(property "Reference" "J10" (at 0 -1.6 0) (layer "F.SilkS") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))
	(property "Value" "CAM" (at 0 1.6 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))
	(attr smd exclude_from_pos_files exclude_from_bom)
	(fp_rect (start -1.5 -0.9) (end -0.3 0.9) (stroke (width 0.05) (type default)) (fill no) (layer "F.CrtYd"))
	(fp_rect (start 0.3 -0.9) (end 1.5 0.9) (stroke (width 0.05) (type default)) (fill no) (layer "F.CrtYd"))
	(fp_rect (start -1.4 -0.8) (end 1.4 0.8) (stroke (width 0.1) (type default)) (fill no) (layer "F.Fab"))
	(fp_text user "+" (at 1.95 0 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12))))
	(fp_text user "-" (at -1.95 0 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12))))
	(pad "1" smd roundrect (at 0.9 0) (size 1 1.6) (layers "F.Cu" "F.Mask") (roundrect_rratio 0.25))
	(pad "2" smd roundrect (at -0.9 0) (size 1 1.6) (layers "F.Cu" "F.Mask") (roundrect_rratio 0.25))
	(embedded_fonts no)
)
'''
fpfile = os.path.join(LIB, FPNAME + '.kicad_mod')
if not os.path.exists(fpfile):
    open(fpfile, 'w', encoding='utf-8').write(MOD)
b = pcbnew.LoadBoard(src)
if b.FindFootprintByReference('J10'):
    print('Sudah diterapkan (J10 ada). Tidak ada yang diubah.'); sys.exit(0)

# 1. footprint
fp = pcbnew.FootprintLoad(LIB, FPNAME)
fp.SetFPIDAsString('drone:' + FPNAME)
fp.SetReference('J10'); fp.SetValue('CAM'); fp.Reference().SetVisible(False)
for name, val in (('MPN', '- (pad solder, tanpa konektor)'), ('Catatan', "Daya kamera FPV AIO: '+' = VBAT, '-' = GND")):
    f = pcbnew.PCB_FIELD(fp, fp.GetNextFieldId() if hasattr(fp, 'GetNextFieldId') else 0, name)
    f.SetText(val); f.SetVisible(False); f.SetLayer(pcbnew.F_Fab); fp.Add(f)
fp.SetPath(pcbnew.KIID_PATH('/' + sym_uuid)); fp.SetSheetname('/'); fp.SetSheetfile('drone_fc.kicad_sch')
b.Add(fp)
fp.SetPosition(V(91.55, 87.3))
nets = {'1': '/VBAT', '2': '/GND'}
for p in fp.Pads():
    p.SetNet(b.FindNet(nets[p.GetNumber()]))
    if p.GetNumber() == '2': p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
print('J10 pads', [(p.GetNumber(), p.GetNetname(), round(mm(p.GetPosition().x), 2), round(mm(p.GetPosition().y), 2)) for p in fp.Pads()])

# 2. pad 1 -> via VBAT yang sudah ada
via = [t for t in b.GetTracks() if t.GetClass() == 'PCB_VIA' and t.GetNetname() == '/VBAT'
       and abs(mm(t.GetPosition().x) - 92.45) < 0.01 and abs(mm(t.GetPosition().y) - 88.65) < 0.01]
assert len(via) == 1, 'via VBAT (92.45, 88.65) tidak ditemukan'
t = pcbnew.PCB_TRACK(b); t.SetStart(V(92.45, 87.3)); t.SetEnd(V(92.45, 88.65)); t.SetWidth(M(0.5))
t.SetLayer(pcbnew.F_Cu); t.SetNet(b.FindNet('/VBAT')); b.Add(t)

# 3. silkscreen: label CAM + tata ulang FRONT ^
old = [d for d in b.GetDrawings() if isinstance(d, pcbnew.PCB_TEXT) and d.GetText() == 'FRONT ^']
for d in old: b.Remove(d)
H, TH = 0.8, 0.15
def glyph_box(txt):
    ps = pcbnew.SHAPE_POLY_SET(); txt.TransformTextToPolySet(ps, 0, M(0.005), pcbnew.ERROR_INSIDE); return ps.BBox()
def obstacles():
    obs = []
    for f in b.GetFootprints():
        for p in f.Pads():
            if p.IsOnLayer(pcbnew.F_Cu) or p.IsOnLayer(pcbnew.F_Mask) or p.GetDrillSizeX() > 0:
                obs.append((p.GetEffectiveShape(pcbnew.F_Cu), 0.2))
        for g in f.GraphicalItems():
            if g.GetLayer() == pcbnew.F_SilkS and (not isinstance(g, pcbnew.PCB_TEXT) or g.IsVisible()):
                obs.append((g.GetEffectiveShape(pcbnew.F_SilkS), 0.15))
        if not f.IsFlipped():
            gs = [g for g in f.GraphicalItems() if g.GetLayer() == pcbnew.F_Fab and not isinstance(g, pcbnew.PCB_TEXT)]
            if gs and f.GetReference() != 'J10':
                bb = gs[0].GetBoundingBox()
                for g in gs[1:]: bb.Merge(g.GetBoundingBox())
                obs.append((pcbnew.SHAPE_RECT(bb.GetOrigin(), bb.GetWidth(), bb.GetHeight()), 0.1))
    for tr in b.GetTracks():
        if tr.GetClass() == 'PCB_VIA': obs.append((tr.GetEffectiveShape(pcbnew.F_Cu), 0.1))
    for d in b.GetDrawings():
        if d.GetLayer() == pcbnew.F_SilkS: obs.append((d.GetEffectiveShape(pcbnew.F_SilkS), 0.15))
    return obs
holes = [pcbnew.SHAPE_CIRCLE(V(x, y), M(1.6)) for x in (87.25, 112.75) for y in (87.25, 112.75)]
def place(text, tx, ty, rad):
    obs = obstacles()
    t = pcbnew.PCB_TEXT(b); t.SetText(text); t.SetLayer(pcbnew.F_SilkS)
    t.SetTextSize(pcbnew.VECTOR2I(M(H), M(H))); t.SetTextThickness(M(TH))
    best = None; n = int(rad / 0.05)
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            x, y = tx + i * 0.05, ty + j * 0.05; dd = math.hypot(x - tx, y - ty)
            if dd > rad or (best and dd >= best[0]): continue
            t.SetPosition(V(x, y)); bb = glyph_box(t)
            l, tp, r, bt = mm(bb.GetLeft()), mm(bb.GetTop()), mm(bb.GetRight()), mm(bb.GetBottom())
            if l < 85.85 or tp < 85.85 or r > 114.15 or bt > 114.15: continue
            rect = pcbnew.SHAPE_RECT(bb.GetOrigin(), bb.GetWidth(), bb.GetHeight())
            if any(rect.Collide(h, M(0.3)) for h in holes): continue
            if any(o.Collide(rect, M(c)) for o, c in obs): continue
            best = (dd, x, y)
    assert best, 'tidak ada tempat untuk ' + text
    t.SetPosition(V(best[1], best[2])); b.Add(t)
    print(f'{text!r}: ({best[1]:.2f}, {best[2]:.2f})')
place('CAM', 91.55, 88.8, 1.5)
place('FRONT ^', 91.0, 90.4, 3.0)

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(dst, b); print('saved', dst)
