"""TODO 4 (2026-11-29): distribusi daya VBAT dan GND.
Hasil analisis DC (generator/power_solve.py): via VBAT di bawah J1 menanggung 2.9 A dan via GND
(105.285, 111.618) 0.45/0.2 menanggung 5.1 A (seluruh arus balik baterai ke In1). Perbaikan:
  - 6 via VBAT 0.6/0.3 paralel (J1 bawah, J5, J3, jalur J2, dekat via 103.9/106.9) + 3 stub
  - 5 via GND 0.6/0.3 (3 di samping pad GND J1, dekat source Q3 dan Q4)
  - 30 track VBAT B.Cu dilebarkan ke 0.6-1.0 mm di tempat yang clearance-nya cukup
Daftar di bawah adalah perubahan eksplisit (dibuat dari board sebelum/sesudah). Ada guard: tidak
mengubah apa pun kalau via pertama sudah ada.
Pakai: python fix_power.py <in.kicad_pcb> <out.kicad_pcb>   (.kicad_pro bernama sama harus ada)"""
import pcbnew, sys, os

# (net, x, y, diameter, drill)
VIAS = [('/GND', 93.313, 104.2, 0.6, 0.3),
 ('/GND', 94.35, 91.937, 0.6, 0.3),
 ('/GND', 102.7, 111.75, 0.6, 0.3),
 ('/GND', 102.75, 112.55, 0.6, 0.3),
 ('/GND', 103.5, 111.8, 0.6, 0.3),
 ('/VBAT', 92.45, 88.65, 0.6, 0.3),
 ('/VBAT', 97.85, 113.3, 0.6, 0.3),
 ('/VBAT', 103.363, 107.274, 0.6, 0.3),
 ('/VBAT', 105.92, 95.4, 0.6, 0.3),
 ('/VBAT', 107.4, 94.0, 0.6, 0.3),
 ('/VBAT', 107.55, 110.8, 0.6, 0.3)]
# (net, layer, x1, y1, x2, y2, lebar)
TRACKS = [('/VBAT', 'B.Cu', 92.45, 88.65, 92.45, 89.35, 0.6),
 ('/VBAT', 'B.Cu', 97.85, 113.3, 98.5, 113.3, 1.0),
 ('/VBAT', 'B.Cu', 103.363, 107.274, 103.129, 107.508, 1.0)]
# (net, layer, x1, y1, x2, y2, lebar_lama, lebar_baru)
WIDEN = [('/VBAT', 'B.Cu', 89.675, 110.65, 89.675, 111.475, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 89.675, 111.475, 91.25, 113.05, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 89.7, 112.85, 90.45, 112.25, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 91.1, 111.8, 91.25, 113.05, 0.5, 0.6),
 ('/VBAT', 'B.Cu', 95.107, 89.35, 95.963, 88.494, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 96.035, 95.747, 96.138, 95.85, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 97.2, 109.5, 98.6, 109.5, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 97.25, 108.75, 98.6, 108.75, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 98.5, 113.3, 99.0, 112.6, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 99.0, 106.75, 97.95, 105.7, 0.5, 0.8),
 ('/VBAT', 'B.Cu', 99.0, 106.879, 99.0, 106.75, 0.5, 0.8),
 ('/VBAT', 'B.Cu', 99.0, 110.0, 99.0, 106.879, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 100.825, 91.264, 100.825, 91.264, 0.5, 0.6),
 ('/VBAT', 'B.Cu', 100.825, 91.264, 101.81, 90.279, 0.5, 0.6),
 ('/VBAT', 'B.Cu', 101.4, 105.824, 101.4, 105.55, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 101.507, 105.824, 101.4, 105.824, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 102.381, 106.698, 101.507, 105.824, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 102.381, 106.761, 102.381, 106.698, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 102.466, 106.846, 102.381, 106.761, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 102.466, 106.846, 103.835, 106.846, 0.5, 0.8),
 ('/VBAT', 'B.Cu', 104.576, 95.924, 104.5, 96.0, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 106.069, 95.924, 104.576, 95.924, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 106.069, 95.924, 106.069, 95.21, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 106.6, 101.31, 107.06, 101.77, 0.5, 0.8),
 ('/VBAT', 'B.Cu', 106.633, 111.013, 106.633, 111.867, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 106.633, 111.867, 105.45, 113.05, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 106.996, 110.65, 106.633, 111.013, 0.5, 1.0),
 ('/VBAT', 'B.Cu', 107.06, 101.77, 107.06, 101.945, 0.5, 0.8),
 ('/VBAT', 'B.Cu', 107.06, 101.945, 107.1, 101.986, 0.5, 0.8),
 ('/VBAT', 'B.Cu', 109.075, 110.65, 106.996, 110.65, 0.5, 1.0)]

src, dst = sys.argv[1], sys.argv[2]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro'), 'butuh .kicad_pro di samping board'
b = pcbnew.LoadBoard(src); M = pcbnew.FromMM; mm = pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
def near(p, x, y, tol=0.002): return abs(mm(p.x) - x) < tol and abs(mm(p.y) - y) < tol
TR = list(b.GetTracks())
n0, x0, y0 = VIAS[0][0], VIAS[0][1], VIAS[0][2]
if any(t.GetClass() == 'PCB_VIA' and t.GetNetname() == n0 and near(t.GetPosition(), x0, y0) for t in TR):
    print('Sudah diterapkan. Tidak ada yang diubah.'); sys.exit(0)
for net, layer, x1, y1, x2, y2, w_old, w_new in WIDEN:
    L = b.GetLayerID(layer)
    hit = [t for t in TR if t.GetClass() != 'PCB_VIA' and t.GetNetname() == net and t.GetLayer() == L
           and near(t.GetStart(), x1, y1) and near(t.GetEnd(), x2, y2)]
    assert len(hit) == 1, ('track tidak ditemukan', net, x1, y1, x2, y2)
    hit[0].SetWidth(M(w_new))
for net, x, y, dia, drill in VIAS:
    v = pcbnew.PCB_VIA(b); v.SetPosition(V(x, y)); v.SetDrill(M(drill)); v.SetWidth(pcbnew.F_Cu, M(dia))
    v.SetNet(b.FindNet(net)); b.Add(v)
for net, layer, x1, y1, x2, y2, w in TRACKS:
    t = pcbnew.PCB_TRACK(b); t.SetStart(V(x1, y1)); t.SetEnd(V(x2, y2)); t.SetWidth(M(w))
    t.SetLayer(b.GetLayerID(layer)); t.SetNet(b.FindNet(net)); b.Add(t)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(dst, b)
print('diterapkan:', len(VIAS), 'via,', len(TRACKS), 'track baru,', len(WIDEN), 'track dilebarkan ->', dst)
