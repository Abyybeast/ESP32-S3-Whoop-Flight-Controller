"""Filter RC VINA TPS63001 (2026-11-29): R29 100 Ohm 0201 (VSYS -> VINA) + C18 100 nF 0201 (VINA -> GND).
Sesuai aplikasi tipikal TI SLVS520C (Table 1: R3 = 100 Ohm, C3 = 0.1 uF). Sebelumnya U2 pin 8 (VINA) langsung ke
pin 6 (VSYS) lewat loop B.Cu di sebelah kanan pin 7.

Penempatan: celah di sisi bawah antara U2 dan U3. Celah courtyard di situ hanya 1.81 mm
(U2 kanan x 95.495, U3 kiri x 97.305), jadi dua 0201 tegak berdampingan:
  - R29 di (95.95, 98.40): pad 1 VSYS di atas, pad 2 VINA di bawah.
  - C18 di (96.85, 98.40): pad 1 VINA di bawah, pad 2 GND di atas.
  - VSYS (0.3 mm): dari sudut jalur VSYS (93.808, 97.793) lurus ke kanan, lalu turun ke R29 pad 1.
  - VINA (0.2 mm): R29 pad 2 -> C18 pad 1, dan R29 pad 2 -> menyusuri jalur loop lama -> U2 pin 8.
  - GND C18: pad 2 -> via GND 0.45/0.2 di (96.85, 97.45) ke bidang In1 (dan pour B.Cu).
Ruas loop lama pin 6 <-> pin 8 dihapus; pin 6 tetap tersambung ke VSYS lewat jalur diagonalnya.

Skematik harus sudah berisi R29/C18 (design.py + gen_sch.py). Ada guard: berhenti kalau R29 sudah ada.
Pakai: python fix_vina.py <in.kicad_pcb> <out.kicad_pcb> <uuid simbol R29> <uuid simbol C18>"""
import pcbnew, sys, os
src, dst, uuid_r, uuid_c = sys.argv[1:5]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro'), '.kicad_pro harus ada di sebelah board'
M = pcbnew.FromMM; mm = pcbnew.ToMM; V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
FPLIB = r'D:\KiCad\share\kicad\footprints'

b = pcbnew.LoadBoard(src)
if b.FindFootprintByReference('R29'):
    print('Sudah diterapkan (R29 ada). Tidak ada yang diubah.'); sys.exit(0)

# 1. net baru
vina = pcbnew.NETINFO_ITEM(b, '/VINA'); b.Add(vina)
N = lambda n: b.FindNet(n)

# 2. hapus loop lama pin 6 <-> pin 8 (dikumpulkan dulu dari satu GetTracks(), baru Remove)
LOOP = [((94.9, 100.0), (95.216, 100.0)), ((95.216, 100.0), (95.523, 99.694)), ((95.523, 99.694), (95.523, 99.264)),
        ((95.523, 99.264), (95.258, 99.0)), ((95.258, 99.0), (94.9, 99.0))]
def same(p, q): return abs(mm(p.x) - q[0]) < 0.005 and abs(mm(p.y) - q[1]) < 0.005
rm = []
for a, c in LOOP:
    hit = [t for t in b.GetTracks() if t.GetClass() == 'PCB_TRACK' and t.GetNetname() == '/VSYS' and t.GetLayer() == pcbnew.B_Cu
           and ((same(t.GetStart(), a) and same(t.GetEnd(), c)) or (same(t.GetStart(), c) and same(t.GetEnd(), a)))]
    assert len(hit) == 1, ('ruas loop tidak ditemukan', a, c)
    rm += hit
for t in rm: b.Remove(t)
print('dihapus', len(rm), 'ruas loop VSYS')

# 3. U2 pin 8 -> /VINA
u2 = b.FindFootprintByReference('U2')
for p in u2.Pads():
    if p.GetNumber() == '8': p.SetNet(vina)

# 4. footprint R29 dan C18 (sisi bawah, tegak)
def place(ref, lib, name, value, mpn, uuid, x, y, nets, top_pad):
    fp = pcbnew.FootprintLoad(os.path.join(FPLIB, lib + '.pretty'), name)
    fp.SetFPIDAsString(lib + ':' + name)
    fp.SetReference(ref); fp.SetValue(value); fp.Reference().SetVisible(False)
    f = pcbnew.PCB_FIELD(fp, fp.GetNextFieldId() if hasattr(fp, 'GetNextFieldId') else 0, 'MPN')
    f.SetText(mpn); f.SetVisible(False); f.SetLayer(pcbnew.F_Fab); fp.Add(f)
    fp.SetPath(pcbnew.KIID_PATH('/' + uuid)); fp.SetSheetname('/'); fp.SetSheetfile('drone_fc.kicad_sch')
    fp.SetAttributes(pcbnew.FP_SMD)
    b.Add(fp)
    fp.SetPosition(V(x, y))
    fp.Flip(V(x, y), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    for rot in (90, 270):
        fp.SetOrientationDegrees(rot)
        pp = {p.GetNumber(): (round(mm(p.GetPosition().x), 3), round(mm(p.GetPosition().y), 3)) for p in fp.Pads() if p.GetNumber()}
        other = '2' if top_pad == '1' else '1'
        if pp[top_pad][1] < pp[other][1]: break
    else:
        raise SystemExit('orientasi ' + ref + ' tidak ketemu')
    for p in fp.Pads():
        if p.GetNumber() in nets: p.SetNet(N(nets[p.GetNumber()]))     # pad paste tanpa nomor dilewati
    print(ref, 'pads', pp, 'rot', fp.GetOrientationDegrees(), 'flip', fp.IsFlipped())
    return pp
R = place('R29', 'Resistor_SMD', 'R_0201_0603Metric', '100', 'UNI-ROYAL 0201WMF1000TEE', uuid_r,
          95.95, 98.40, {'1': '/VSYS', '2': '/VINA'}, top_pad='1')
C = place('C18', 'Capacitor_SMD', 'C_0201_0603Metric', '100nF', '100nF X5R/X7R', uuid_c,
          96.85, 98.40, {'1': '/VINA', '2': '/GND'}, top_pad='2')

# 5. tembaga baru
def track(net, pts, w):
    for a, c in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(V(*a)); t.SetEnd(V(*c)); t.SetWidth(M(w))
        t.SetLayer(pcbnew.B_Cu); t.SetNet(N(net)); b.Add(t)
def via(net, x, y, d=0.45, drill=0.2):
    v = pcbnew.PCB_VIA(b); v.SetPosition(V(x, y)); v.SetWidth(M(d)); v.SetDrill(M(drill))
    v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetNet(N(net)); b.Add(v)
track('/VSYS', [(93.808, 97.793), (R['1'][0], 97.793), R['1']], 0.3)
track('/VINA', [R['2'], C['1']], 0.2)
track('/VINA', [R['2'], (95.523, R['2'][1] + (R['2'][0] - 95.523)), (95.523, 99.694), (95.216, 100.0), (94.9, 100.0)], 0.2)
track('/GND', [C['2'], (C['2'][0], 97.45)], 0.2)
via('/GND', C['2'][0], 97.45)

# 6. isi ulang zona lalu simpan
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(dst, b)
print('saved', dst)
