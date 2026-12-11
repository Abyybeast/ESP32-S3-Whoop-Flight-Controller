import sys,re,math,heapq,json
sys.path.insert(0,'.')
from pcbparse import parse,sub,one,rot
NET=sys.argv[1] if len(sys.argv)>1 else '/REGOUT'
root=parse(open('/mnt/user-data/uploads/Downloads/drone_fc/drone_fc.kicad_pcb',encoding='utf-8').read())
nets={n[1]:n[2] for n in sub(root,'net')}
LAY=['F.Cu','In2.Cu','B.Cu']
W=0.127; CLR=0.15; VIA_D=0.45; VIA_DR=0.2
obs={l:[] for l in LAY}  # (type, geom, half) segments or rects
targets=[]
def padlayers(L):
    out=[]
    for l in L:
        if l=='*.Cu': out+=LAY
        elif l in LAY: out.append(l)
    return out
for fp in sub(root,'footprint'):
    at=one(fp,'at'); x,y=float(at[1]),float(at[2]); a=float(at[3]) if len(at)>3 else 0
    for p in sub(fp,'pad'):
        pa=one(p,'at'); sz=one(p,'size'); px,py=float(pa[1]),float(pa[2]); pr=float(pa[3]) if len(pa)>3 else 0
        dx,dy=rot(px,py,a); cx,cy=x+dx,y+dy; w,h=float(sz[1]),float(sz[2]); ang=math.radians(pr)
        cw=abs(w*math.cos(ang))+abs(h*math.sin(ang)); ch=abs(w*math.sin(ang))+abs(h*math.cos(ang))
        n=one(p,'net'); nn=n[2] if n and len(n)>2 else ''
        L=one(p,'layers'); ls=padlayers(L[1:]) if L else []
        if p[2] in('thru_hole','np_thru_hole'): ls=LAY
        r=(cx-cw/2,cy-ch/2,cx+cw/2,cy+ch/2)
        for l in ls:
            if nn==NET: targets.append((l,cx,cy,r))
            else: obs[l].append(('r',r))
for fp in sub(root,'footprint'):
    at=one(fp,'at'); x0,y0=float(at[1]),float(at[2]); a0=float(at[3]) if len(at)>3 else 0
    for z in sub(fp,'zone'):
        if one(z,'keepout') is None: continue
        pts=one(one(z,'polygon'),'pts'); P=[(float(q[1]),float(q[2])) for q in pts[1:]]
        r=(min(p[0] for p in P),min(p[1] for p in P),max(p[0] for p in P),max(p[1] for p in P))
        lz=one(z,'layers') or one(z,'layer'); ls=lz[1:] if lz else ['*.Cu']
        for l in padlayers(ls): obs[l].append(('r',r))
for s in sub(root,'segment'):
    st=one(s,'start'); en=one(s,'end'); w=float(one(s,'width')[1]); l=one(s,'layer')[1]; n=nets[one(s,'net')[1]]
    if l in obs and n!=NET: obs[l].append(('s',(float(st[1]),float(st[2]),float(en[1]),float(en[2])),w/2))
for v in sub(root,'via'):
    at=one(v,'at'); d=float(one(v,'size')[1]); n=nets[one(v,'net')[1]]
    if n!=NET:
        for l in LAY: obs[l].append(('c',(float(at[1]),float(at[2])),d/2))
def dseg(px,py,x1,y1,x2,y2):
    dx,dy=x2-x1,y2-y1; L=dx*dx+dy*dy
    t=0 if L==0 else max(0,min(1,((px-x1)*dx+(py-y1)*dy)/L))
    return math.hypot(px-x1-t*dx,py-y1-t*dy)
def free(l,x,y,half):
    if not(85.5+0.3+half<=x<=114.5-0.3-half and 85.8+half<=y<=114.5-0.3-half): return False
    for h in [(87.25,87.25),(112.75,87.25),(87.25,112.75),(112.75,112.75)]:
        if math.hypot(x-h[0],y-h[1])<0.8+0.25+half: return False
    for o in obs[l]:
        if o[0]=='r':
            r=o[1]; cx=min(max(x,r[0]),r[2]); cy=min(max(y,r[1]),r[3])
            if math.hypot(x-cx,y-cy)<half+CLR: return False
        elif o[0]=='s':
            if dseg(x,y,*o[1])<half+CLR+o[2]: return False
        else:
            if math.hypot(x-o[1][0],y-o[1][1])<half+CLR+o[2]: return False
    return True
G=0.05
src=[t for t in targets]
print('targets',[(t[0],round(t[1],2),round(t[2],2)) for t in targets])
# connect first pad group to second: A* from target A centre to any cell inside target B
A=targets[0]; Bs=[t for t in targets if math.hypot(t[1]-A[1],t[2]-A[2])>0.5]
def inside(l,x,y): return any(t[0]==l and t[3][0]<=x<=t[3][2] and t[3][1]<=y<=t[3][3] for t in Bs)
def ina(l,x,y): return any(t[0]==l and t[3][0]<=x<=t[3][2] and t[3][1]<=y<=t[3][3] for t in targets if math.hypot(t[1]-A[1],t[2]-A[2])<=0.5)
start=[(LAY.index(t[0]),round(t[1]/G),round(t[2]/G)) for t in targets if math.hypot(t[1]-A[1],t[2]-A[2])<=0.5]
goal=Bs[0]
def h(n): return math.hypot(n[1]*G-goal[1],n[2]*G-goal[2])
pq=[(h(s),0,s,None) for s in start]; prev={}; seen=set(); fc={}
cache={}
def ok(n,half):
    k=(n,half)
    if k not in cache:
        l,i,j=n; x,y=i*G,j*G
        cache[k]= ina(LAY[l],x,y) or inside(LAY[l],x,y) or free(LAY[l],x,y,half)
    return cache[k]
end=None; it=0
while pq:
    f,g,n,p=heapq.heappop(pq)
    if n in seen: continue
    seen.add(n); prev[n]=p; it+=1
    if it>3000000: break
    l,i,j=n
    if inside(LAY[l],i*G,j*G): end=n; break
    for di,dj in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
        m=(l,i+di,j+dj)
        if m in seen or not ok(m,W/2): continue
        heapq.heappush(pq,(g+math.hypot(di,dj)*G+h(m),g+math.hypot(di,dj)*G,m,n))
    for l2 in range(3):
        if l2==l: continue
        m=(l2,i,j)
        if m in seen: continue
        if all(free(LAY[ll],i*G,j*G,VIA_D/2) for ll in range(3)):
            heapq.heappush(pq,(g+1.0+h(m),g+1.0,m,n))
print('found',end is not None,'iters',it)
if end:
    path=[]; n=end
    while n: path.append(n); n=prev[n]
    path=path[::-1]
    # compress
    out=[]; vias=[]
    for k in range(1,len(path)):
        a,b=path[k-1],path[k]
        if a[0]!=b[0]: vias.append((a[1]*G,a[2]*G)); continue
        out.append((LAY[a[0]],a[1]*G,a[2]*G,b[1]*G,b[2]*G))
    # merge collinear
    m=[]
    for s in out:
        if m and m[-1][0]==s[0] and abs((m[-1][3]-m[-1][1])*(s[4]-s[2])-(m[-1][4]-m[-1][2])*(s[3]-s[1]))<1e-9 and abs(m[-1][3]-s[1])<1e-9 and abs(m[-1][4]-s[2])<1e-9:
            m[-1]=(s[0],m[-1][1],m[-1][2],s[3],s[4])
        else: m.append(s)
    # snap first/last point to pad centres
    json.dump({'segs':m,'vias':vias},open(f'route_{NET.strip("/")}.json','w'))
    print(len(m),'segments',vias)
    for s in m: print(s)
