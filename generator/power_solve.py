# Analisis DC satu net (VBAT/GND): drop tegangan, arus per via, kerapatan arus. Lihat docstring.
# python power_solve.py <pcb> [prefix_output] [--quick] [--net=GND]   (.kicad_pro harus di samping board)
"""Analisis DC jaringan tembaga satu net (default /VBAT): drop tegangan & kerapatan arus.
Pakai: python vbat_solve.py <pcb> [out_prefix]
Model: grid 0.05 mm per layer, konduktansi lembar t/rho (outer 35 um, inner 17.5 um),
via = konduktansi antar layer. J1 pad 1 = 0 V (baterai), beban = arus keluar di pad tujuan."""
import pcbnew, sys, math, numpy as np
from PIL import Image, ImageDraw
pcb = sys.argv[1]; out = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith('--') else 'vbat'
NET = '/VBAT'
for a in sys.argv:
    if a.startswith('--net='): NET = '/' + a[6:].split('/')[-1]
b = pcbnew.LoadBoard(pcb); mm = pcbnew.ToMM; M = pcbnew.FromMM
X0, Y0, G = 85.5, 85.5, 0.05
N = int(round(29.0 / G))
RHO = 1.72e-8
LAYERS = {pcbnew.F_Cu: 35e-6, pcbnew.In1_Cu: 17.5e-6, pcbnew.In2_Cu: 17.5e-6, pcbnew.B_Cu: 35e-6}
def px(x, y): return ((x - X0) / G, (y - Y0) / G)
def draw_poly(dr, ps, val_outline=1, holes=True):
    for i in range(ps.OutlineCount()):
        o = ps.Outline(i)
        dr.polygon([px(mm(o.CPoint(k).x), mm(o.CPoint(k).y)) for k in range(o.PointCount())], fill=val_outline)
        if holes:
            for h in range(ps.HoleCount(i)):
                hc = ps.Hole(i, h)
                dr.polygon([px(mm(hc.CPoint(k).x), mm(hc.CPoint(k).y)) for k in range(hc.PointCount())], fill=0)
masks = {}
for L in LAYERS:
    zim = Image.new('L', (N, N), 0); zd = ImageDraw.Draw(zim)
    for z in b.Zones():
        if not z.GetIsRuleArea() and z.GetNetname() == NET and z.IsOnLayer(L):
            draw_poly(zd, z.GetFilledPolysList(L))
    iim = Image.new('L', (N, N), 0); idr = ImageDraw.Draw(iim)
    items = [t for t in b.GetTracks() if t.GetNetname() == NET and t.GetClass() != 'PCB_VIA' and t.GetLayer() == L]
    items += [p for fp in b.GetFootprints() for p in fp.Pads() if p.GetNetname() == NET and p.IsOnLayer(L)]
    for it in items:
        ps = pcbnew.SHAPE_POLY_SET()
        it.TransformShapeToPolygon(ps, L, 0, M(0.005), pcbnew.ERROR_INSIDE)
        draw_poly(idr, ps, holes=False)
    m = (np.array(zim) > 0) | (np.array(iim) > 0)
    masks[L] = m
vias = [t for t in b.GetTracks() if t.GetClass() == 'PCB_VIA' and t.GetNetname() == NET]
for v in vias:   # pad via di layer yang punya tembaga VBAT
    x, y = mm(v.GetPosition().x), mm(v.GetPosition().y); r = mm(v.GetWidth(pcbnew.F_Cu)) / 2
    for L in LAYERS:
        if masks[L].any():
            cx, cy = px(x, y); rr = r / G
            yy, xx = np.ogrid[:N, :N]
            masks[L] |= ((xx - cx) ** 2 + (yy - cy) ** 2) <= rr * rr
used = [L for L in LAYERS if masks[L].sum() > 0 and (NET == '/GND' or L != pcbnew.In1_Cu)]
print('layer:', [(b.GetLayerName(L), int(masks[L].sum())) for L in used])
# indeks node
idx = -np.ones((len(used), N, N), dtype=np.int64); cnt = 0
for k, L in enumerate(used):
    w = np.argwhere(masks[L]); idx[k][masks[L]] = np.arange(cnt, cnt + len(w)); cnt += len(w)
print('node', cnt)
ei, ej, eg = [], [], []
for k, L in enumerate(used):
    gs = LAYERS[L] / RHO
    a = idx[k]
    for sl_a, sl_b in [((slice(None), slice(0, -1)), (slice(None), slice(1, None))), ((slice(0, -1), slice(None)), (slice(1, None), slice(None)))]:
        A, Bm = a[sl_a], a[sl_b]; ok = (A >= 0) & (Bm >= 0)
        ei.append(A[ok]); ej.append(Bm[ok]); eg.append(np.full(ok.sum(), gs))
GVIA = 1 / 0.6e-3   # ~0.6 mOhm per via (barel 0.3 mm, plating ~20 um, sepanjang ~1 mm)
VIA_EDGES = []
for v in vias:
    x, y = mm(v.GetPosition().x), mm(v.GetPosition().y); i, j = int(round((y - Y0) / G)), int(round((x - X0) / G))
    ns = [idx[k][i, j] for k in range(len(used)) if idx[k][i, j] >= 0]
    for a_, b_ in zip(ns, ns[1:]):
        ei.append(np.array([a_])); ej.append(np.array([b_])); eg.append(np.array([GVIA]))
        VIA_EDGES.append(((round(x, 3), round(y, 3)), a_, b_))
ei = np.concatenate(ei); ej = np.concatenate(ej); eg = np.concatenate(eg)
def pad_nodes(ref, num):
    p = [p for p in b.FindFootprintByReference(ref).Pads() if p.GetNumber() == num][0]
    L = pcbnew.B_Cu if p.IsOnLayer(pcbnew.B_Cu) else pcbnew.F_Cu
    k = used.index(L)
    ps = pcbnew.SHAPE_POLY_SET(); p.TransformShapeToPolygon(ps, L, 0, M(0.005), pcbnew.ERROR_INSIDE)
    im = Image.new('L', (N, N), 0); draw_poly(ImageDraw.Draw(im), ps, holes=False)
    sel = (np.array(im) > 0) & (idx[k] >= 0)
    return idx[k][sel]
ground = pad_nodes('J1', '1' if NET == '/VBAT' else '2')
if NET == '/GND':
    LOADS = {f'Q{i} source': ((f'Q{i}', '2'), 1.5) for i in range(1, 5)}
    LOADS['U2 EP'] = (('U2', '11'), 0.5)
else: LOADS = {'J2 (M1)': (('J2', '1'), 1.5), 'J3 (M2)': (('J3', '1'), 1.5), 'J4 (M3)': (('J4', '1'), 1.5),
         'J5 (M4)': (('J5', '1'), 1.5), 'Q5 (VSYS)': (('Q5', '3'), 0.5)}
print('net', NET)
fixed = np.zeros(cnt, bool); fixed[ground] = True
diag = np.bincount(ei, weights=eg, minlength=cnt) + np.bincount(ej, weights=eg, minlength=cnt)
def Aop(v):
    d = eg * (v[ei] - v[ej]); r = np.bincount(ei, weights=d, minlength=cnt) - np.bincount(ej, weights=d, minlength=cnt)
    r[fixed] = v[fixed]; return r
def solve(bvec, it=20000, tol=1e-9):
    x = np.zeros(cnt); r = bvec - Aop(x); Minv = np.where(fixed, 1.0, 1 / np.maximum(diag, 1e-12))
    z = Minv * r; p = z.copy(); rz = r @ z; b0 = math.sqrt(bvec @ bvec)
    for k in range(it):
        Ap = Aop(p); al = rz / (p @ Ap); x += al * p; r -= al * Ap
        if math.sqrt(r @ r) < tol * b0: break
        z = Minv * r; rz2 = r @ z; p = z + (rz2 / rz) * p; rz = rz2
    return x, k
res = {}
lnodes = {name: pad_nodes(*ref) for name, (ref, I) in LOADS.items()}
# 1) resistansi J1 -> tiap beban (sendiri-sendiri, 1 A)
for name, (ref, I) in (LOADS.items() if '--quick' not in sys.argv else []):
    bv = np.zeros(cnt); n = lnodes[name]; bv[n] = -1.0 / len(n); bv[fixed] = 0
    x, k = solve(bv); res[name] = -x[n].mean()
    print(f'R J1->{name:10s} = {res[name]*1e3:6.2f} mOhm   (iter {k})')
# 2) semua beban sekaligus
bv = np.zeros(cnt)
for name, (ref, I) in LOADS.items():
    n = lnodes[name]; bv[n] += -I / len(n)
bv[fixed] = 0
x, k = solve(bv)
print('Semua beban sekaligus (motor 1.5 A, Q5 0.5 A):')
for pos, a_, b_ in sorted(VIA_EDGES, key=lambda e: -abs(GVIA * (x[e[1]] - x[e[2]]))):
    print(f'   arus via {pos}: {abs(GVIA * (x[a_] - x[b_])):.2f} A')
for name in LOADS: print(f'   drop di {name:10s} = {-x[lnodes[name]].mean()*1e3:6.1f} mV')
# kerapatan arus per layer: A per mm lebar
cur = np.zeros(cnt); ii = np.zeros(cnt)
Iedge = eg * (x[ei] - x[ej])
for k, L in enumerate(used):
    jx = np.zeros((N, N)); jy = np.zeros((N, N)); a = idx[k]
    gs = LAYERS[L] / RHO
    H = a[:, :-1]; Hb = a[:, 1:]; ok = (H >= 0) & (Hb >= 0)
    jx[:, :-1][ok] = gs * (x[H[ok]] - x[Hb[ok]])
    Vv = a[:-1, :]; Vb = a[1:, :]; ok2 = (Vv >= 0) & (Vb >= 0)
    jy[:-1, :][ok2] = gs * (x[Vv[ok2]] - x[Vb[ok2]])
    J = np.hypot(jx, jy) / G      # A per mm
    np.save(f'{out}_J_{b.GetLayerName(L)}.npy', J)
    flat = np.argsort(J.ravel())[::-1]
    print(f'{b.GetLayerName(L)}: J maks = {J.max():.2f} A/mm')
    seen = []
    for f in flat[:4000]:
        r_, c_ = divmod(f, N); xm, ym = X0 + c_ * G, Y0 + r_ * G
        if all(math.hypot(xm - a2, ym - b2) > 1.0 for a2, b2, _ in seen):
            seen.append((xm, ym, J[r_, c_]))
        if len(seen) >= 6: break
    for xm, ym, jv in seen: print(f'    titik panas ({xm:.2f}, {ym:.2f})  {jv:.2f} A/mm')
    # heatmap
    img = np.zeros((N, N, 3), np.uint8); img[masks[L]] = (60, 30, 70)
    t = np.clip(J / 4.0, 0, 1); hot = masks[L] & (J > 0.05)
    img[hot, 0] = (80 + 175 * t[hot]).astype(np.uint8); img[hot, 1] = (200 * t[hot] ** 2).astype(np.uint8)
    Image.fromarray(img).resize((N, N)).save(f'{out}_heat_{b.GetLayerName(L)}.png')
