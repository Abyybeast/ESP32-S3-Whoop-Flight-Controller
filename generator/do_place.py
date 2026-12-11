import sys, math, json, itertools
sys.path.insert(0,'.')
from placer import *
F=load('/mnt/user-data/uploads/Downloads/drone_fc/drone_fc.kicad_pcb')
OVERHANG={'J1','J6'}            # connectors whose body may stick out past the edge
# (target courtyard centre x,y, allowed rotations) ; side is already set in the board
T={
 # ---------- TOP ----------
 'SW1':(112.0,92.8,[90,0]),'SW2':(112.0,97.6,[90,0]),
 'R6':(111.0,101.6,[90,0]),'C11':(112.4,101.6,[90,0]),'R7':(113.6,101.6,[90,0]),
 'R15':(90.0,91.2,[0,90]),'R16':(90.0,92.8,[0,90]),
 'U4':(89.4,108.2,[0,90]),'C17':(92.6,107.4,[0,90]),
 'D1':(96.5,103.2,[0,90]),'D2':(99.0,103.2,[0,90]),'D3':(101.5,103.2,[0,90]),
 'R8':(96.5,104.8,[0,90]),'R9':(99.0,104.8,[0,90]),'R10':(101.5,104.8,[0,90]),
 'C9':(104.5,103.2,[0,90]),'C10':(106.8,103.2,[0,90]),
 'J8':(100.0,111.2,[90,-90]),'J9':(110.8,106.2,[0,90]),'J7':(110.8,110.2,[0,90]),
 # ---------- BOTTOM ----------
 'U3':(100.0,98.5,[0]),
 'C12':(96.6,97.6,[90,0]),'C13':(96.6,99.6,[90,0]),'C14':(103.4,97.6,[90,0]),'C15':(103.4,99.6,[90,0]),'C16':(100.0,95.2,[0,90]),
 'R11':(98.4,102.0,[0,90]),'R12':(101.6,102.0,[0,90]),'R13':(98.4,103.4,[0,90]),'R14':(101.6,103.4,[0,90]),
 'J1':(100.0,111.0,[180,0]),'C1':(94.4,111.2,[90,0]),'C2':(105.6,111.2,[90,0]),
 'U2':(93.5,100.0,[0,90]),'L1':(93.5,103.2,[0,90]),'C4':(90.8,99.2,[90,0]),'C5':(90.8,101.6,[90,0]),'C6':(96.2,102.6,[90,0]),'C7':(90.8,104.0,[90,0]),
 'D5':(93.0,95.0,[90,0]),'Q5':(95.6,94.6,[0,90]),'R20':(97.8,94.0,[0,90]),
 'R3':(106.6,100.8,[90,0]),'R4':(107.9,100.8,[90,0]),'C8':(109.2,100.8,[90,0]),
 'J2':(110.6,89.6,[180,0,90,-90]),'J3':(110.6,110.4,[0,180,90,-90]),'J4':(89.4,110.4,[0,180,90,-90]),'J5':(89.4,89.6,[180,0,90,-90]),
}
CL={1:(106.0,92.6),2:(106.6,106.8),3:(93.4,106.8),4:(94.0,90.6)}
for n,(x,y) in CL.items():
    T[f'Q{n}']=(x,y,[0,90,180,270]); T[f'D{10+n}']=(x,y+2.8,[0,180,90,270])
    T[f'R{20+2*n-1}']=(x-2.6,y,[90,0]); T[f'R{20+2*n}']=(x+2.6,y,[90,0])
assert set(T)|{'U1','J6'}==set(F), set(F)^(set(T)|{'U1','J6'})
placed={}   # ref -> (x,y,a,cb,pr,tr,side)
def add_fixed(ref,x,y,a,body=None):
    f=F[ref]; cb,pr,tr=geom(f,x,y,a)
    if body: cb=body
    placed[ref]=(x,y,a,cb,pr,tr,f['side'])
# U1: antenna overhangs front edge; body 15.4 x 20.5 centred on origin
add_fixed('U1',102.5,91.0,0,(102.5-7.7,91.0-10.25,102.5+7.7,91.0+10.25))
f=F['J6']; add_fixed('J6',89.0,100.0,-90)
def ok(ref,x,y,a):
    f=F[ref]; cb,pr,tr=geom(f,x,y,a); s=f['side']
    lim0,lim1=B0+0.3,B1-0.3
    for r in pr:
        if r[0]<lim0 or r[1]<lim0 or r[2]>lim1 or r[3]>lim1: return None
        for h in HOLES:
            if rect_circle(r,h,1.45): return None
    if cb:
        if ref not in OVERHANG:
            if cb[0]<B0-0.01 or cb[1]<B0+0.25 or cb[2]>B1+0.01 or cb[3]>B1+0.01: return None
        for h in HOLES:
            if rect_circle(cb,h,0.85): return None
    for o,(ox,oy,oa,ocb,opr,otr,os) in placed.items():
        if os==s:
            if cb and ocb and ov(cb,ocb,0.05): return None
            for r in pr:
                for q in opr:
                    if ov(r,q,0.2): return None
        else:
            for r in pr:
                for q in otr:
                    if ov(r,q,0.25): return None
            for r in tr:
                for q in opr:
                    if ov(r,q,0.25): return None
    return cb,pr,tr
order=sorted(T,key=lambda r:-( (lambda g:(g[0][2]-g[0][0])*(g[0][3]-g[0][1]) if g[0] else 0)(geom(F[r],0,0,0))))
# connectors first
order=[r for r in order if r.startswith('J')]+[r for r in order if r.startswith('U')]+[r for r in order if not r[0] in 'JU']
fail=[]
for ref in order:
    tx,ty,rots=T[ref]; f=F[ref]; best=None
    for a in rots:
        cb0,_,_=geom(f,0,0,a); cx0=(cb0[0]+cb0[2])/2; cy0=(cb0[1]+cb0[3])/2   # courtyard centre offset from origin
        for rad in [i*0.1 for i in range(0,90)]:
            cand=[(0,0)] if rad==0 else [(rad*math.cos(t),rad*math.sin(t)) for t in [k*math.pi/ max(4,int(rad*12)) for k in range(2*max(4,int(rad*12)))]]
            found=None
            for dx,dy in cand:
                x=round((tx+dx-cx0)/0.05)*0.05; y=round((ty+dy-cy0)/0.05)*0.05
                g=ok(ref,x,y,a)
                if g: found=(x,y,a,g); break
            if found:
                if best is None or rad < best[0]: best=(rad,found)
                break
    if best is None: fail.append(ref); continue
    x,y,a,(cb,pr,tr)=best[1]; placed[ref]=(x,y,a,cb,pr,tr,f['side'])
print("failed:",fail)
far=[(r,round(math.dist(((placed[r][3][0]+placed[r][3][2])/2,(placed[r][3][1]+placed[r][3][3])/2),T[r][:2]),2)) for r in T if r in placed]
print("moved >1.5mm:",[x for x in far if x[1]>1.5])
json.dump({r:[round(v[0],3),round(v[1],3),v[2],v[6]] for r,v in placed.items()},open('placed.json','w'),indent=0)
json.dump({r:[v[3],v[4],v[6]] for r,v in placed.items()},open('placed_geom.json','w'))
