# Render satu layer tembaga (termasuk isian zona) ke PNG: python render_layer.py <pcb> <layer> x0 y0 x1 y1 out.png [px_per_mm]
import pcbnew, sys, math
from PIL import Image, ImageDraw, ImageFont
pcbf=sys.argv[1]; layer=sys.argv[2]; X0,Y0,X1,Y1=[float(a) for a in sys.argv[3:7]]; out=sys.argv[7]
S=int(sys.argv[8]) if len(sys.argv)>8 else 80
b=pcbnew.LoadBoard(pcbf); mm=pcbnew.ToMM
L=b.GetLayerID(layer)
W,H=int((X1-X0)*S),int((Y1-Y0)*S)
im=Image.new('RGB',(W,H),(20,20,20)); d=ImageDraw.Draw(im)
def T(x,y): return ((x-X0)*S,(y-Y0)*S)
col={'/GND':(60,140,60),'/REGOUT':(255,60,60),'/+3V3':(230,160,40),'/VBAT':(200,60,200),'/VSYS':(220,120,120),'/VBUS':(120,120,255)}
def c(n): return col.get(n,(70,150,220))
# grid
for gx in range(math.ceil(X0*2),int(X1*2)+1):
    x=gx/2; d.line([T(x,Y0),T(x,Y1)],fill=(45,45,45) if gx%2 else (70,70,70))
for gy in range(math.ceil(Y0*2),int(Y1*2)+1):
    y=gy/2; d.line([T(X0,y),T(X1,y)],fill=(45,45,45) if gy%2 else (70,70,70))
for z in b.Zones():
    if not z.GetIsRuleArea() and z.IsOnLayer(L):
        fp_=z.GetFilledPolysList(L); cc=tuple(int(v*0.45) for v in c(z.GetNetname()))
        for i in range(fp_.OutlineCount()):
            ch=fp_.Outline(i); d.polygon([T(mm(ch.CPoint(k).x),mm(ch.CPoint(k).y)) for k in range(ch.PointCount())],fill=cc)
            for h in range(fp_.HoleCount(i)):
                hc=fp_.Hole(i,h); d.polygon([T(mm(hc.CPoint(k).x),mm(hc.CPoint(k).y)) for k in range(hc.PointCount())],fill=(20,20,20))
for z in list(b.Zones())+[z for fp in b.GetFootprints() for z in fp.Zones()]:
    if z.GetIsRuleArea() and z.IsOnLayer(L):
        o=z.Outline()
        for i in range(o.OutlineCount()):
            ch=o.Outline(i); pts=[T(mm(ch.CPoint(k).x),mm(ch.CPoint(k).y)) for k in range(ch.PointCount())]
            d.polygon(pts,outline=(255,255,0))
            d.line([pts[0],pts[2]],fill=(120,120,0)); d.line([pts[1],pts[3]],fill=(120,120,0))
for t in b.GetTracks():
    if t.GetClass()=='PCB_VIA':
        p=t.GetPosition(); r=mm(t.GetWidth(pcbnew.F_Cu))/2; x,y=mm(p.x),mm(p.y)
        d.ellipse([T(x-r,y-r),T(x+r,y+r)],fill=c(t.GetNetname()),outline=(255,255,255))
        rr=mm(t.GetDrill())/2; d.ellipse([T(x-rr,y-rr),T(x+rr,y+rr)],fill=(0,0,0))
    elif t.GetLayer()==L:
        w=max(1,int(mm(t.GetWidth())*S)); a=T(mm(t.GetStart().x),mm(t.GetStart().y)); e=T(mm(t.GetEnd().x),mm(t.GetEnd().y))
        d.line([a,e],fill=c(t.GetNetname()),width=w)
        for q in (a,e): d.ellipse([q[0]-w/2,q[1]-w/2,q[0]+w/2,q[1]+w/2],fill=c(t.GetNetname()))
for fp in b.GetFootprints():
    for p in fp.Pads():
        if not p.IsOnLayer(L): continue
        sh=p.GetEffectivePolygon(L)
        for i in range(sh.OutlineCount()):
            ch=sh.Outline(i); pts=[T(mm(ch.CPoint(k).x),mm(ch.CPoint(k).y)) for k in range(ch.PointCount())]
            if len(pts)>2: d.polygon(pts,fill=tuple(min(255,v+40) for v in c(p.GetNetname())),outline=(255,255,255))
        q=T(mm(p.GetPosition().x),mm(p.GetPosition().y))
        d.text((q[0]-6,q[1]-5),p.GetNumber(),fill=(0,0,0))
    if (fp.IsFlipped() and layer.startswith('B')) or (not fp.IsFlipped() and layer.startswith('F')):
        bb=fp.GetBoundingBox(False,False); q=T(mm(fp.GetPosition().x),mm(fp.GetPosition().y))
        d.text((q[0]+4,q[1]+4),fp.GetReference(),fill=(255,255,255))
im.save(out); print('ok',W,H)
