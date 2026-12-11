import sys, math, json
sys.path.insert(0,'.')
from pcbparse import parse, sub, one, rot
B0,B1=85.5,114.5
HOLES=[(87.25,87.25),(112.75,87.25),(87.25,112.75),(112.75,112.75)]
def load(path):
    root=parse(open(path,encoding='utf-8').read()); F={}
    for fp in sub(root,'footprint'):
        at=one(fp,'at'); a=float(at[3]) if len(at)>3 else 0.0
        ref=[p[2] for p in sub(fp,'property') if p[1]=='Reference'][0]
        cy=[]
        for g in fp:
            if not isinstance(g,list) or g[0] not in('fp_line','fp_rect','fp_circle','fp_poly','fp_arc'): continue
            L=one(g,'layer')
            if not L or 'CrtYd' not in L[1]: continue
            for k in('start','end','mid'):
                e=one(g,k)
                if e: cy.append((float(e[1]),float(e[2])))
            if g[0]=='fp_circle':
                c=one(g,'center'); e=one(g,'end'); r=math.dist((float(c[1]),float(c[2])),(float(e[1]),float(e[2])))
                cy+= [(float(c[1])-r,float(c[2])-r),(float(c[1])+r,float(c[2])+r)]
        pads=[]
        for p in sub(fp,'pad'):
            pa=one(p,'at'); sz=one(p,'size'); pr=float(pa[3]) if len(pa)>3 else 0.0
            pads.append((float(pa[1]),float(pa[2]),float(sz[1]),float(sz[2]),pr-a,p[2]))
        F[ref]=dict(x=float(at[1]),y=float(at[2]),a=a,side=one(fp,'layer')[1][0],cy=cy,pads=pads,lib=fp[1])
    return F
def geom(f,x,y,a):
    """abs courtyard bbox, pad rects list, tht pad rects"""
    pts=[(x+rot(lx,ly,a)[0],y+rot(lx,ly,a)[1]) for lx,ly in f['cy']]
    cb=(min(p[0] for p in pts),min(p[1] for p in pts),max(p[0] for p in pts),max(p[1] for p in pts)) if pts else None
    pr=[];tr=[]
    for px,py,w,h,pa,typ in f['pads']:
        dx,dy=rot(px,py,a); ang=math.radians(pa+a); cw=abs(w*math.cos(ang))+abs(h*math.sin(ang)); ch=abs(w*math.sin(ang))+abs(h*math.cos(ang))
        r=(x+dx-cw/2,y+dy-ch/2,x+dx+cw/2,y+dy+ch/2); pr.append(r)
        if typ in('thru_hole','np_thru_hole'): tr.append(r)
    return cb,pr,tr
def ov(a,b,g=0.0): return a[0]<b[2]+g and b[0]<a[2]+g and a[1]<b[3]+g and b[1]<a[3]+g
def rect_circle(r,c,rad):
    cx=min(max(c[0],r[0]),r[2]); cy=min(max(c[1],r[1]),r[3]); return math.dist((cx,cy),c)<rad
