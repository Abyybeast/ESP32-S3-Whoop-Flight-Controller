"""TODO 1: sambungkan REGOUT (U3 pin 10) ke C12.
Pakai: python fix_regout.py <in.kicad_pcb> <out.kicad_pcb>"""
import pcbnew, sys
src, dst = sys.argv[1], sys.argv[2]
b = pcbnew.LoadBoard(src)
M = pcbnew.FromMM; mm = pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
def near(p, x, y, tol=0.002): return abs(mm(p.x)-x) < tol and abs(mm(p.y)-y) < tol
TRACKS = list(b.GetTracks())
TO_REMOVE = []
def find_track(net, layer, a, c):
    out = []
    for t in TRACKS:
        if t.GetClass() == 'PCB_VIA' or t.GetNetname() != net or t.GetLayer() != layer: continue
        s, e = t.GetStart(), t.GetEnd()
        if (near(s, *a) and near(e, *c)) or (near(s, *c) and near(e, *a)): out.append(t)
    assert len(out) == 1, (net, a, c, len(out))
    return out[0]
def add_track(net, layer, pts, w):
    n = b.FindNet(net)
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(V(x1, y1)); t.SetEnd(V(x2, y2))
        t.SetWidth(M(w)); t.SetLayer(layer); t.SetNet(n); b.Add(t)
def add_via(net, x, y, d=0.45, drill=0.2):
    v = pcbnew.PCB_VIA(b); v.SetPosition(V(x, y)); v.SetDrill(M(drill))
    v.SetWidth(pcbnew.F_Cu, M(d)); v.SetNet(b.FindNet(net)); b.Add(v)

# 1. buang potongan REGOUT setengah jadi (semua track REGOUT yang ada)
TO_REMOVE += [t for t in TRACKS if t.GetNetname() == '/REGOUT']

# 2. buang jembatan GND pin9 -> pin11 di atas pin 10
for a, c in [((99.75, 96.55), (99.75, 96.243)), ((99.75, 96.243), (100.047, 95.946)),
             ((100.047, 95.946), (100.75, 95.946))]:
    TO_REMOVE.append(find_track('/GND', pcbnew.B_Cu, a, c))

# 3. buang track GND ke posisi lama C12 (pad 2) yang akan menggantung
for a, c in [((96.6, 98.12), (96.066, 98.654)), ((96.066, 98.654), (96.066, 99.75))]:
    TO_REMOVE.append(find_track('/GND', pcbnew.B_Cu, a, c))

TO_REMOVE.append(find_track('/M2_G', pcbnew.F_Cu, (98.68, 96.009), (104.061, 96.009)))
for t in TO_REMOVE: b.Remove(t)
print('removed', len(TO_REMOVE), 'tracks')

# 4. ganti C12 ke 0201, pindah ke kantong kanan-atas pin 10
old = b.FindFootprintByReference('C12')
lib = r'D:\KiCad\share\kicad\footprints\Capacitor_SMD.pretty'
new = pcbnew.FootprintLoad(lib, 'C_0201_0603Metric')
new.SetFPIDAsString('Capacitor_SMD:C_0201_0603Metric')
new.SetReference(old.GetReference()); new.SetValue(old.GetValue())
for f in old.GetFields():
    if f.GetName() not in ('Reference', 'Value', 'Footprint'):
        nf = new.GetFieldByName(f.GetName()) if new.HasFieldByName(f.GetName()) else None
        if nf is None:
            nf = pcbnew.PCB_FIELD(new, new.GetNextFieldId() if hasattr(new,'GetNextFieldId') else 0, f.GetName())
            new.Add(nf)
        nf.SetText(f.GetText()); nf.SetVisible(False)
new.SetPath(old.GetPath()); new.SetSheetname(old.GetSheetname()); new.SetSheetfile(old.GetSheetfile())
new.SetAttributes(old.GetAttributes())
nets = {p.GetNumber(): p.GetNet() for p in old.Pads()}
b.Remove(old)
b.Add(new)
CX, CY = 101.87, 95.315
new.SetPosition(V(CX, CY))
new.Flip(V(CX, CY), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
new.SetOrientationDegrees(0)
for p in new.Pads():
    if p.GetNumber() in nets: p.SetNet(nets[p.GetNumber()])
pp = {p.GetNumber(): (round(mm(p.GetPosition().x), 3), round(mm(p.GetPosition().y), 3)) for p in new.Pads() if p.GetNumber()}
if pp['1'][0] > pp['2'][0]:          # pad 1 (REGOUT) harus di kiri
    new.SetOrientationDegrees(180)
    pp = {p.GetNumber(): (round(mm(p.GetPosition().x), 3), round(mm(p.GetPosition().y), 3)) for p in new.Pads() if p.GetNumber()}
print('C12 pads', pp, 'flipped', new.IsFlipped(), 'rot', new.GetOrientationDegrees())
p1, p2 = pp['1'], pp['2']

# 5. pin 9 (GND/AD0) -> via -> F.Cu -> pad 61 (GND) U1
VIA9 = (99.75, 95.88)
add_track('/GND', pcbnew.B_Cu, [(99.75, 96.55), VIA9], 0.2)
add_via('/GND', *VIA9)
add_track('/GND', pcbnew.F_Cu, [VIA9, (100.45, 95.65)], 0.2)

# 6. geser ruas M2_G di F.Cu supaya tidak menabrak via pin 9 (ruas lama sudah dihapus di atas)
add_track('/M2_G', pcbnew.F_Cu, [(98.68, 96.009), (99.0, 96.329), (101.32, 96.329),
                                 (101.64, 96.009), (104.061, 96.009)], 0.1)

# 7. REGOUT: pin 10 -> C12 pad 1
add_track('/REGOUT', pcbnew.B_Cu, [(100.25, 96.55), (100.25, 96.0), (100.65, 95.6),
                                   (100.65 + (95.6 - p1[1]), p1[1]), p1], 0.127)
# 8. C12 pad 2 (GND) -> track GND yang menuju Q1 pad 2
add_track('/GND', pcbnew.B_Cu, [p2, (102.25, 95.454)], 0.127)

# 9. isi ulang zona lalu simpan
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(dst, b)
print('saved', dst)
