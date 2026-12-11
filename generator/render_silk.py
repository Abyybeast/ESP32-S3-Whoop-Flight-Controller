# Render silkscreen satu sisi (sisi B dilihat dari bawah/dicerminkan): python render_silk.py <pcb> F|B out.png [px_per_mm]
# Render silkscreen satu sisi: python render_silk.py <pcb> F|B out.png [px_per_mm]
import pcbnew, sys
from PIL import Image, ImageDraw
b = pcbnew.LoadBoard(sys.argv[1]); side = sys.argv[2]; out = sys.argv[3]; S = int(sys.argv[4]) if len(sys.argv) > 4 else 30
mm = pcbnew.ToMM; M = pcbnew.FromMM
X0, Y0 = 85.0, 85.0; W = int(30 * S)
SILK, CU, FAB, MASK = (pcbnew.F_SilkS, pcbnew.F_Cu, pcbnew.F_Fab, pcbnew.F_Mask) if side == 'F' else (pcbnew.B_SilkS, pcbnew.B_Cu, pcbnew.B_Fab, pcbnew.B_Mask)
im = Image.new('RGB', (W, W), (25, 60, 35)); d = ImageDraw.Draw(im)
def T(x, y):
    X = (x - X0) * S
    if side == 'B': X = W - X        # dilihat dari bawah: cermin kiri-kanan
    return (X, (y - Y0) * S)
def poly(ps, fill=None, outline=None):
    for i in range(ps.OutlineCount()):
        o = ps.Outline(i); pts = [T(mm(o.CPoint(k).x), mm(o.CPoint(k).y)) for k in range(o.PointCount())]
        if len(pts) > 2: d.polygon(pts, fill=fill, outline=outline)
def item(it, layer, fill=None, outline=None):
    ps = pcbnew.SHAPE_POLY_SET()
    if isinstance(it, pcbnew.PCB_TEXT) or isinstance(it, pcbnew.PCB_FIELD): it.TransformTextToPolySet(ps, 0, M(0.005), pcbnew.ERROR_INSIDE)
    else: it.TransformShapeToPolygon(ps, layer, 0, M(0.005), pcbnew.ERROR_INSIDE)
    poly(ps, fill, outline)
for dr in b.GetDrawings():
    if dr.GetLayer() == pcbnew.Edge_Cuts: item(dr, pcbnew.Edge_Cuts, outline=(255, 255, 0))
for fp in b.GetFootprints():
    for g in fp.GraphicalItems():
        if g.GetLayer() == FAB and not isinstance(g, pcbnew.PCB_TEXT): item(g, FAB, outline=(90, 110, 160))
    for p in fp.Pads():
        if p.IsOnLayer(CU) or p.GetDrillSizeX() > 0: item(p, CU if p.IsOnLayer(CU) else pcbnew.F_Cu, fill=(200, 170, 90))
for t in b.GetTracks():
    if t.GetClass() == 'PCB_VIA':
        x, y = mm(t.GetPosition().x), mm(t.GetPosition().y); r = mm(t.GetWidth(pcbnew.F_Cu)) / 2
        a, c = T(x - r, y - r), T(x + r, y + r); d.ellipse([min(a[0], c[0]), a[1], max(a[0], c[0]), c[1]], outline=(150, 150, 150))
for fp in b.GetFootprints():
    for g in list(fp.GraphicalItems()) + [fp.Reference(), fp.Value()]:
        if g.GetLayer() == SILK and (not isinstance(g, pcbnew.PCB_TEXT) or g.IsVisible()): item(g, SILK, fill=(255, 255, 255))
for dr in b.GetDrawings():
    if dr.GetLayer() == SILK: item(dr, SILK, fill=(120, 220, 255))
im.save(out); print('ok', out)
