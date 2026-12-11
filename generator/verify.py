# Rebuild connectivity purely from the .kicad_sch text and compare with design.py
import re, sys
from design import parts
s=open(sys.argv[1] if len(sys.argv) > 1 else '../drone_fc.kicad_sch').read()
def parse(t):
    tok=re.findall(r'"(?:[^"\\]|\\.)*"|\(|\)|[^\s()]+',t); i=0
    def rd():
        nonlocal i
        x=tok[i]; i+=1
        if x=='(':
            L=[]
            while tok[i]!=')': L.append(rd())
            i+=1; return L
        return x.strip('"')
    return rd()
root=parse(s)
libs={}; syms=[]; wires=[]; labels=[]; ncs=[]
for e in root[1:]:
    if not isinstance(e,list): continue
    if e[0]=='lib_symbols':
        for sym in e[1:]:
            pins={}
            def walk(n):
                if isinstance(n,list):
                    if n and n[0]=='pin':
                        at=[c for c in n if isinstance(c,list) and c[0]=='at'][0]
                        num=[c for c in n if isinstance(c,list) and c[0]=='number'][0][1]
                        pins[num]=(float(at[1]),float(at[2]))
                    for c in n: walk(c)
            walk(sym); libs[sym[1]]=pins
    elif e[0]=='symbol':
        lib=[c for c in e if isinstance(c,list) and c[0]=='lib_id'][0][1]
        at=[c for c in e if isinstance(c,list) and c[0]=='at'][0]
        ref=[c for c in e if isinstance(c,list) and c[0]=='property' and c[1]=='Reference'][0][2]
        syms.append((ref,lib,float(at[1]),float(at[2])))
    elif e[0]=='wire':
        pts=[c for c in e if isinstance(c,list) and c[0]=='pts'][0]
        wires.append(tuple((round(float(p[1]),3),round(float(p[2]),3)) for p in pts[1:]))
    elif e[0]=='label':
        at=[c for c in e if isinstance(c,list) and c[0]=='at'][0]
        labels.append((e[1],(round(float(at[1]),3),round(float(at[2]),3))))
# union-find over points
par={}
def f(a):
    par.setdefault(a,a)
    while par[a]!=a: par[a]=par[par[a]]; a=par[a]
    return a
def u(a,b): par[f(a)]=f(b)
for a,b in wires: u(a,b)
for name,pt in labels: u(pt,('NET',name))
got={}
for ref,lib,X,Y in syms:
    for num,(px,py) in libs[lib].items():
        pt=(round(X+px,3),round(Y-py,3)); r=f(pt)
        got[(ref,num)]=r
# map root -> net name
rootname={}
for name,_ in labels: rootname[f(('NET',name))]=name
err=0
for p in parts:
    for num,net in p['pins'].items():
        r=got[(p['ref'],num)]
        n=rootname.get(r)
        if net is None:
            if n: print("NC pin connected",p['ref'],num,n); err+=1
        elif n!=net: print("MISMATCH",p['ref'],num,net,n); err+=1
# a net-root having two names = short
names={}
for name,_ in labels: names.setdefault(f(('NET',name)),set()).add(name)
for r,v in names.items():
    if len(v)>1: print("SHORT",v); err+=1
print("symbols",len(syms),"pins checked",sum(len(p['pins']) for p in parts),"errors",err)
