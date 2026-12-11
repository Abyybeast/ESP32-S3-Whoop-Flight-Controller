"""TODO 3: M3_NEG 0.1 mm -> 0.5 mm, dan VBAT untuk J4/D13 lewat pour In2 (buang jalur 0.18 mm di tepi bawah).
Untuk membuka koridor M3_NEG di bawah Q3: cabang pull-up I2C1_SCL (R13) dirutekan ulang ke kanan,
dan lompatan LED_G lewat In2 diganti jalur F.Cu langsung.
Pakai: python fix_m3.py <in.kicad_pcb> <out.kicad_pcb> [--no-vias]  (.kicad_pro bernama sama harus ada)"""
import pcbnew, sys, os
src, dst = sys.argv[1], sys.argv[2]
WITH_VIAS = '--no-vias' not in sys.argv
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
def add_via(net, x, y, d, drill):
    v = pcbnew.PCB_VIA(b); v.SetPosition(V(x, y)); v.SetDrill(M(drill))
    v.SetWidth(pcbnew.F_Cu, M(d)); v.SetNet(b.FindNet(net)); b.Add(v)
B, F, I2 = pcbnew.B_Cu, pcbnew.F_Cu, pcbnew.In2_Cu

# A. I2C1_SCL: cabang R13 -> via (95.843,106.181) -> J8 pin 4  ==> lewat x 97.15, via (97.15,107.25)
for net, L, a, c in [('/I2C1_SCL', B, (98.374, 104.636), (96.618, 104.636)),
                     ('/I2C1_SCL', B, (96.618, 104.636), (95.843, 105.411)),
                     ('/I2C1_SCL', B, (95.843, 105.411), (95.843, 106.181)),
                     ('/I2C1_SCL', F, (95.843, 106.181), (95.843, 107.248)),
                     ('/I2C1_SCL', F, (95.843, 107.248), (98.095, 109.5)),
                     # B. LED_G: lompatan F.Cu -> In2 -> F.Cu
                     ('/LED_G', F, (94.684, 106.521), (95.073, 106.91)),
                     ('/LED_G', I2, (95.073, 106.91), (96.094, 106.91)),
                     ('/LED_G', I2, (96.094, 106.91), (96.7, 106.304)),
                     # C. M3_NEG 0.1 mm
                     ('/M3_NEG', B, (96.088, 104.1), (95.347, 104.84)),
                     ('/M3_NEG', B, (95.347, 104.84), (95.347, 106.403)),
                     ('/M3_NEG', B, (95.347, 106.403), (95.543, 106.599)),
                     ('/M3_NEG', B, (95.543, 106.599), (95.543, 108.561)),
                     ('/M3_NEG', B, (95.543, 108.561), (93.453, 110.65)),
                     ('/M3_NEG', B, (93.453, 110.65), (92.15, 110.65)),
                     # D. VBAT 0.18 mm di tepi bawah (D13 <-> D12)
                     ('/VBAT', B, (92.195, 113.995), (91.25, 113.05)),
                     ('/VBAT', B, (104.505, 113.995), (92.195, 113.995)),
                     ('/VBAT', B, (105.45, 113.05), (104.505, 113.995))]:
    TO_REMOVE.append(find_track(net, L, a, c))
TO_REMOVE += [find_via('/I2C1_SCL', 95.843, 106.181), find_via('/LED_G', 95.073, 106.91), find_via('/LED_G', 96.7, 106.304)]
for t in TO_REMOVE: b.Remove(t)
print('removed', len(TO_REMOVE))

add_track('/I2C1_SCL', B, [(98.374, 104.636), (97.15, 104.636), (97.15, 107.25)], 0.127)
add_via('/I2C1_SCL', 97.15, 107.25, 0.45, 0.2)
add_track('/I2C1_SCL', F, [(97.15, 107.25), (97.15, 107.6), (98.095, 108.545), (98.095, 109.5)], 0.127)
add_track('/LED_G', F, [(94.684, 106.521), (96.7, 106.304)], 0.1)
add_track('/M3_NEG', B, [(96.088, 104.1), (95.5, 104.69), (95.5, 109.6), (94.45, 110.65),
                         (93.453, 110.65), (92.15, 110.65)], 0.5)

if WITH_VIAS:
    # E. via VBAT ke pour In2: dua di dekat D13/J4, dua di dekat J1 pad 1
    # (98.5,113.3) ada di pita In2 bawah (di bawah jalur USB_D_N In2 y 110.26), satu area dengan via J4/D13.
    # Dua via utara dekat J1 menyambung J1 ke bagian pour di atas USB_D_N.
    VIAS = [(91.1, 111.8), (89.7, 112.85), (98.5, 113.3), (97.2, 109.5), (97.25, 108.75)]
    for x, y in VIAS: add_via('/VBAT', x, y, 0.6, 0.3)
    add_track('/VBAT', B, [(91.1, 111.8), (91.25, 113.05)], 0.5)            # ke D13 pad 1
    add_track('/VBAT', B, [(89.7, 112.85), (90.45, 112.25)], 0.5)           # ke diagonal J4 pad 1 - D13 pad 1
    add_track('/VBAT', B, [(97.2, 109.5), (98.6, 109.5)], 0.5)              # ke J1 pad 1
    add_track('/VBAT', B, [(97.25, 108.75), (98.6, 108.75)], 0.5)
    add_track('/VBAT', B, [(98.5, 113.3), (99.0, 112.6)], 0.5)              # ke ujung bawah J1 pad 1

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(dst, b)
print('saved', dst)
