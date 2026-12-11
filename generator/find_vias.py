# Cari posisi via untuk satu net: python find_vias.py <pcb> <NET tanpa /> <targets.json> <out.json>
# targets.json: {"nama": [x, y, radius]}. Hasil per target: [(jarak, x, y)].
"""Cari posisi via untuk satu net: bebas clearance di semua layer, menyentuh tembaga net itu di B.Cu
(track/pad/isian zona) dan di layer dalam tujuan (In2 untuk VBAT, In1 untuk GND).
Pakai: python find_vias.py <pcb> <NET tanpa '/'> <targets.json> <out.json>"""
import pcbnew, sys, os, math, json
src, NET, tf, outf = sys.argv[1], '/' + sys.argv[2], sys.argv[3], sys.argv[4]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro')
b = pcbnew.LoadBoard(src); M = pcbnew.FromMM; mm = pcbnew.ToMM; V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
D, CLR, PADGAP, SPACING = 0.6, 0.16, 0.15, 0.6
INNER = pcbnew.In2_Cu if NET == '/VBAT' else pcbnew.In1_Cu
LAYERS = [pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
others = [t for t in b.GetTracks() if t.GetNetname() != NET]
others += [p for fp in b.GetFootprints() for p in fp.Pads() if p.GetNetname() != NET or not p.GetNetname()]
rules = [z for z in b.Zones() if z.GetIsRuleArea() and z.GetDoNotAllowVias()] + [z for fp in b.GetFootprints() for z in fp.Zones() if z.GetDoNotAllowVias()]
zones = [z for z in b.Zones() if not z.GetIsRuleArea() and z.GetNetname() == NET]
own_tr = {L: [t for t in b.GetTracks() if t.GetNetname() == NET and t.GetClass() != 'PCB_VIA' and t.GetLayer() == L] for L in (pcbnew.B_Cu, INNER)}
own_pads_b = [p for fp in b.GetFootprints() for p in fp.Pads() if p.GetNetname() == NET and p.IsOnLayer(pcbnew.B_Cu)]
smd_pads = [(p, L) for fp in b.GetFootprints() for p in fp.Pads() for L in (pcbnew.F_Cu, pcbnew.B_Cu) if p.IsOnLayer(L) and p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
exist = [(mm(t.GetPosition().x), mm(t.GetPosition().y)) for t in b.GetTracks() if t.GetClass() == 'PCB_VIA']
def touches(L, x, y):
    p = V(x, y)
    if any(z.IsOnLayer(L) and z.HitTestFilledArea(L, p) for z in zones): return True
    if any(t.HitTest(p, 0) for t in own_tr[L]): return True
    if L == pcbnew.B_Cu and any(pd.HitTest(p, pcbnew.B_Cu) for pd in own_pads_b): return True
    return False
def free(x, y):
    if not (85.8 + D/2 < x < 114.2 - D/2 and 85.8 + D/2 < y < 114.2 - D/2): return False
    c = pcbnew.SHAPE_CIRCLE(V(x, y), M(D / 2))
    for it in others:
        for L in LAYERS:
            if it.IsOnLayer(L) and it.GetEffectiveShape(L).Collide(c, M(CLR)): return False
    for z in rules:
        if z.Outline().Collide(V(x, y), M(D / 2 + 0.05)): return False
    if any(p.GetEffectiveShape(L).Collide(c, M(PADGAP)) for p, L in smd_pads): return False   # tidak di/menempel pad SMD
    if any(math.hypot(x - ex, y - ey) < SPACING for ex, ey in exist): return False
    return True
targets = json.load(open(tf)); out = {}
for name, (tx, ty, rad) in targets.items():
    pts = []; n = int(rad / 0.05)
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            x, y = round(tx + i * 0.05, 3), round(ty + j * 0.05, 3)
            dd = math.hypot(x - tx, y - ty)
            if dd > rad: continue
            if not touches(pcbnew.B_Cu, x, y) or not touches(INNER, x, y): continue
            if not free(x, y): continue
            pts.append((round(dd, 3), x, y))
    pts.sort(); out[name] = pts
    print(f'{name:16s} {len(pts):4d} titik; terdekat {[(p[1], p[2]) for p in pts[:4]]}')
json.dump(out, open(outf, 'w'))
