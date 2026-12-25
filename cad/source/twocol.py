from paths import WORK
import sys, math
from render_clean import *
from robot import *
from robot import ML, MR
from cadquery import Vector as V
O=WORK+"/print/"; rd=lambda p:cq.importers.importStep(p).val()
A=[(45,1618),(522,1512),(572,1235)]; Bd=[(588,1500),(639,1215),(785,1212)]; C=[(285,1612),(945,1465.5),(515,1790)]
def bird(H,m=1): k=H/578; return [[(m*(x-495)*k,(1501-y)*k) for x,y in p] for p in(A,Bd,C)]
def prism(pts,at,n,d): return cq.Solid.extrudeLinear(cq.Wire.makePolygon([at(*p) for p in pts],close=True),[],V(*n)*d)
def ann(r1,r0,y,h,s): return cq.Solid.makeCylinder(r1,h,V(0,s*y,0),V(0,s,0)).cut(cq.Solid.makeCylinder(r0,h,V(0,s*y,0),V(0,s,0)))
def shrink(p,c):
    from shapely.geometry import Polygon
    return list(Polygon(p).buffer(-c,join_style=2,mitre_limit=20).exterior.coords)[:-1]
# ---- chassis: drop-in hip rings and a wedge low on each side
ch0=rd(O+"Body_Chassis.step"); ch=ch0; parts={}
wedge=[(-56,-47),(42,-38),(33,-47)]
for s,n in((1,"L"),(-1,"R")):
    ch=ch.cut(ann(31.05,23.02,55,3,s)).cut(ann(31.2,25.8,54,2,s))
    ch=ch.cut(prism(wedge,lambda x,z,s=s:V(x,s*54,z),(0,s,0),2))
    parts["ring"+n]=ann(31.0,26.0,54,2.5,s)
    parts["wedge"+n]=prism(shrink(wedge,.15),lambda x,z,s=s:V(x,s*54,z),(0,s,0),1.0)
print("chassis valid",ch.isValid(),len(ch.Solids()),"cm3",round(ch0.Volume()/1000,1),"->",round(ch.Volume()/1000,1))
for n,p in parts.items(): print("  ",n,"clash with chassis",round(p.intersect(ch).Volume(),4))
cq.exporters.export(cq.Workplane().add(ch),O+"Body_Chassis_v2.step"); cq.exporters.export(cq.Workplane().add(ch),O+"Body_Chassis_v2.stl",tolerance=.03,angularTolerance=.1)
# ---- hip linkage: panels that sit in the existing arm pockets, and a knee cap
h=thigh_v2(); pan=[]
b=cq.Solid.makeBox(60,20,3,V(21,8,5))
for dx,dy in((0,0),(.15,0),(-.15,0),(0,.15),(0,-.15)): b=b.cut(h.translate(V(dx,dy,0)))
q=[t for t in b.Solids() if 500<t.Volume()<4000 and 40<t.Center().x<60]; assert len(q)==1
pan=[q[0],q[0].mirror("XZ",(0,0,0))]
for q in pan: bb=q.BoundingBox(); print("panel",round(q.Volume()),f"x[{bb.xmin:.1f},{bb.xmax:.1f}] y[{bb.ymin:.1f},{bb.ymax:.1f}]","valid",q.isValid(),"clash",round(q.intersect(h).Volume(),4))
def cap(m,rot):
    c=cq.Solid.makeCylinder(11.8,1.6,V(100,0,18))
    for p in bird(9.5,m):
        g=prism(p,lambda u,v:V(100+u,v,19.0),(0,0,1),1); c=c.cut(g.rotate(V(100,0,0),V(100,0,1),rot))
    return c
qh,_=stance_angles(.150*1000)
thigh=[*pan]
# ---- shell with logo on the front slope as an option
def shell(sides,front):
    s0=rd(WORK+"/print/Body_TopShell_plain.step"); sh=s0; ink=[]
    ts=[]
    if sides:
        for s in(1,-1): ts+=[prism(p,lambda u,v,s=s:V(4+u,s*54.2,40.5+v),(0,s,0),1.3) for p in bird(17)]
    if front:
        r=1/math.sqrt(2); base=V(85,0,30)+V(-r,0,r)*20-V(r,0,r)*.8
        ts+=[prism(p,lambda u,v:base+V(-r*v,u,r*v),(r,0,r),1.3) for p in bird(28)]
    return sh,ts
txt=rd(O+"_text.step").Solids()
W=(.93,.93,.9); G=(.35,.37,.42); K=(.18,.18,.2); OR=(.92,.42,.13)
hatch=rd(WORK+"/out/body/Body_RearHatch.step")

sh0,ts=shell(1,1); T=ts+txt; sh=sh0; ink=[]
for t in T: ink.append(t.intersect(sh0)); sh=sh.cut(t)
top=cq.Solid.makeBox(200,200,20,V(-100,-100,62)); ridge=sh.intersect(top); sil=sh.cut(top)
az=[q for t in ink for q in t.Solids()]+ridge.Solids()
A=cq.Compound.makeCompound(az)
print("silver valid",sil.isValid(),len(sil.Solids()),"azure pieces",len(az),"all valid",all(q.isValid() for q in az))
print("volumes add up",round(sil.Volume()+sum(q.Volume() for q in az)-sh0.Volume(),2),"overlap",round(sum(q.intersect(sil).Volume() for q in az),4))
z=[(q.BoundingBox().zmin-22,q.BoundingBox().zmax-22) for q in az[:-len(ridge.Solids())]]
lay=sum(any(a<=k*.2+.1<=b for a,b in z) for k in range(230)); print("logo layers",round(min(a for a,b in z),1),"to",round(max(b for a,b in z),1),"mm,",lay,"layers at 0.2")
D=WORK+"/plvr/PLVR_Print_Files/3_Two_Colour_Shell/"
import os; os.makedirs(D,exist_ok=True); W=lambda q:cq.Workplane().add(q)
cq.exporters.export(W(sil),D+"Shell_Silver.stl",tolerance=.03,angularTolerance=.1); cq.exporters.export(W(A),D+"Shell_Azure.stl",tolerance=.03,angularTolerance=.1)
S=(.70,.72,.75); Z=(.02,.50,.95)
render([(sil,S,1)]+[(q,Z,1) for q in az],[((1,-.7,.6),(0,0,1),"Front right"),((-1,-.5,.45),(0,0,1),"Rear")],WORK+"/out/twocol.png",size=(760,560))
