"""TODO 2: switch node TPS63001 pendek. Putar L1 180 deg, rutekan BB_L1/BB_L2 langsung,
pindahkan +3V3 ke C7 ke bawah L1, geser via CC2.
Pakai: python fix_bbl1.py <in.kicad_pcb> <out.kicad_pcb>  (.kicad_pro bernama sama harus ada)"""
import pcbnew, sys, os
src, dst = sys.argv[1], sys.argv[2]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro'), 'butuh .kicad_pro di samping board'
b = pcbnew.LoadBoard(src)
M = pcbnew.FromMM; mm = pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
def near(p, x, y, tol=0.002): return abs(mm(p.x)-x) < tol and abs(mm(p.y)-y) < tol
TRACKS = list(b.GetTracks())
TO_REMOVE = []
def find_track(net, layer, a, c):
    out = [t for t in TRACKS if t.GetClass() != 'PCB_VIA' and t.GetNetname() == net and t.GetLayer() == layer
           and ((near(t.GetStart(), *a) and near(t.GetEnd(), *c)) or (near(t.GetStart(), *c) and near(t.GetEnd(), *a)))]
    assert len(out) == 1, (net, a, c, len(out)); return out[0]
def find_via(net, x, y):
    out = [t for t in TRACKS if t.GetClass() == 'PCB_VIA' and t.GetNetname() == net and near(t.GetPosition(), x, y)]
    assert len(out) == 1, (net, x, y); return out[0]
def add_track(net, layer, pts, w):
    n = b.FindNet(net)
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(V(x1, y1)); t.SetEnd(V(x2, y2))
        t.SetWidth(M(w)); t.SetLayer(layer); t.SetNet(n); b.Add(t)
def add_via(net, x, y, d=0.45, drill=0.2):
    v = pcbnew.PCB_VIA(b); v.SetPosition(V(x, y)); v.SetDrill(M(drill))
    v.SetWidth(pcbnew.F_Cu, M(d)); v.SetNet(b.FindNet(net)); b.Add(v)
B, F, I2 = pcbnew.B_Cu, pcbnew.F_Cu, pcbnew.In2_Cu

# --- hapus: seluruh BB_L1 & BB_L2 lama (track + via)
TO_REMOVE += [t for t in TRACKS if t.GetNetname() in ('/BB_L1', '/BB_L2')]
# --- hapus: +3V3 lama yang lewat di antara pad L1 (pin 1 -> C7)
for a, c in [((92.1, 101.411), (91.218, 101.411)), ((91.218, 101.411), (90.974, 101.655)),
             ((90.974, 101.655), (88.526, 101.655)), ((88.526, 101.655), (87.986, 102.195))]:
    TO_REMOVE.append(find_track('/+3V3', B, a, c))
# --- hapus: GND S1-kiri -> R26 pad 2 yang menghalangi jalur +3V3 baru (R26 tetap tersambung ke S1-kanan + pour)
for a, c in [((87.95, 104.32), (88.942, 104.32)), ((88.942, 104.32), (88.942, 103.959)),
             ((88.942, 103.959), (89.164, 103.738)), ((89.164, 103.738), (89.998, 103.738)),
             ((89.998, 103.738), (90.51, 104.25))]:
    TO_REMOVE.append(find_track('/GND', B, a, c))
# --- hapus: via CC2 + dua track yang menempel (dipindah sedikit ke kanan)
TO_REMOVE += [find_via('/CC2', 91.426, 101.915),
              find_track('/CC2', F, (91.426, 101.915), (91.963, 101.915)),
              find_track('/CC2', I2, (91.426, 101.915), (91.426, 99.244))]
for t in TO_REMOVE: b.Remove(t)
print('removed', len(TO_REMOVE))

# --- putar L1 180 deg di tempat: pad 1 (BB_L1) jadi di atas, dekat pin 4
l1 = b.FindFootprintByReference('L1')
l1.Rotate(l1.GetPosition(), pcbnew.EDA_ANGLE(180.0, pcbnew.DEGREES_T))
pp = {p.GetNumber(): (round(mm(p.GetPosition().x), 3), round(mm(p.GetPosition().y), 3)) for p in l1.Pads()}
print('L1 pads', pp, 'rot', l1.GetOrientationDegrees())
assert pp['1'][1] < pp['2'][1]

# --- BB_L1: U2 pin 4 -> L1 pad 1
add_track('/BB_L1', B, [(92.1, 99.5), (91.55, 99.5)], 0.4)
add_track('/BB_L1', B, [(91.55, 99.5), (90.7, 100.35)], 0.5)
# --- BB_L2: U2 pin 2 -> L1 pad 2 (lewat celah antara pad 1 L1 dan pin 1 U2)
add_track('/BB_L2', B, [(92.1, 100.5), (91.4, 100.5), (91.4, 101.2), (90.85, 101.75), (90.6, 102.25)], 0.4)
# --- via CC2 baru
add_via('/CC2', 91.55, 101.95)
add_track('/CC2', F, [(91.963, 101.915), (91.55, 101.95)], 0.127)
add_track('/CC2', I2, [(91.55, 101.95), (91.55, 99.368), (91.426, 99.244)], 0.127)
# --- +3V3 ke C7 lewat bawah L1
#     memutari lubang pasak NPTH J6 di (91.6, 102.89), lewat di atas pad S1 dan di bawah pad 2 L1
add_track('/+3V3', B, [(92.738, 102.049), (92.4, 102.7)], 0.3)
add_track('/+3V3', B, [(92.4, 102.7), (92.25, 103.555), (91.15, 103.555), (90.95, 103.63),
                       (88.6, 103.63), (88.05, 103.2)], 0.25)

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(dst, b)
print('saved', dst)
