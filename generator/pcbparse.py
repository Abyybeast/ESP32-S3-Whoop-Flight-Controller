import re, math
def parse(t):
    tok=re.findall(r'"(?:[^"\\]|\\.)*"|\(|\)|[^\s()]+',t); i=0
    def rd():
        nonlocal i
        x=tok[i]; i+=1
        if x=='(':
            L=[]
            while tok[i]!=')': L.append(rd())
            i+=1; return L
        return x[1:-1] if x.startswith('"') else x
    return rd()
def sub(n,key): return [c for c in n if isinstance(c,list) and c and c[0]==key]
def one(n,key):
    s=sub(n,key); return s[0] if s else None
def rot(lx,ly,a):
    r=math.radians(a); return lx*math.cos(r)+ly*math.sin(r), -lx*math.sin(r)+ly*math.cos(r)
def footprints(path):
    root=parse(open(path,encoding='utf-8').read())
    out={}
    for fp in sub(root,'footprint'):
        at=one(fp,'at'); x,y=float(at[1]),float(at[2]); a=float(at[3]) if len(at)>3 else 0.0
        layer=one(fp,'layer')[1]
        ref=[p[2] for p in sub(fp,'property') if p[1]=='Reference'][0]
        cy=[]
        for g in fp:
            if not isinstance(g,list) or g[0] not in('fp_line','fp_rect','fp_circle','fp_poly','fp_arc'): continue
            L=one(g,'layer')
            if not L or 'CrtYd' not in L[1]: continue
            pts=[]
            for k in('start','end','mid','center'):
                e=one(g,k)
                if e: pts.append((float(e[1]),float(e[2])))
            pp=one(g,'pts')
            if pp: pts+= [(float(q[1]),float(q[2])) for q in pp[1:]]
            for lx,ly in pts:
                dx,dy=rot(lx,ly,a); cy.append((x+dx,y+dy))
        pads=[]
        for p in sub(fp,'pad'):
            pa=one(p,'at'); sz=one(p,'size'); px,py=float(pa[1]),float(pa[2])
            dx,dy=rot(px,py,a)
            net=one(p,'net'); pads.append(dict(num=p[1],type=p[2],x=x+dx,y=y+dy,w=float(sz[1]),h=float(sz[2]),net=net[2] if net and len(net)>2 else (net[1] if net else '')))
        bb=(min(q[0] for q in cy),min(q[1] for q in cy),max(q[0] for q in cy),max(q[1] for q in cy)) if cy else None
        tht=any(p['type'] in('thru_hole','np_thru_hole') for p in pads)
        zones=[]
        for z in sub(fp,'zone'):
            pts=one(one(z,'polygon'),'pts')
            zones.append([(float(q[1]),float(q[2])) for q in pts[1:]])
        out[ref]=dict(x=x,y=y,a=a,layer=layer,bb=bb,pads=pads,tht=tht,zones=zones,lib=fp[1])
    return out
