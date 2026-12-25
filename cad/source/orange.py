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
def leg_items():
    it=[]
    for side,M in(("L",ML),("R",MR)):
        q=qh if side=="L" else 180-qh
        for k,v in leg_R(side,h=150).items(): it.append((v,{"thigh":W,"shank":W,"wheel":K}.get(k.split("_",1)[1],G),1))
        for t in thigh: it.append((xform(t.rotate(V(0,0,0),V(0,0,1),q),M),OR,1))
    return it
legs=leg_items()
def variant(sides,front):
    s0,ts=shell(sides,front); sh=s0; ink=[]
    for t in ts+txt: ink.append(t.intersect(s0)); sh=sh.cut(t)
    print("shell sides",sides,"front",front,"valid",sh.isValid(),len(sh.Solids()))
    return sh,ink
vs={k:variant(*k) for k in((1,0),(1,1),(0,1))}
def scene(k): sh,ink=vs[k]; return [(ch,W,1),(sh,W,1),(hatch,G,1)]+[(i,OR,1) for i in ink]+[(p,OR,1) for p in parts.values()]+legs
F=(1,-.75,.5)
render(scene((1,0)),[((.35,-1,.2),(0,0,1),"Side"),(F,(0,0,1),"Three-quarter")],WORK+"/out/orange_full.png",size=(860,760))
for n,k,t in(("a",(1,0),"A: logo on the sides only"),("b",(1,1),"B: sides and front"),("c",(0,1),"C: front only")):
    render(scene(k),[((1,-.5,.55),(0,0,1),t)],WORK+f"/out/front_{n}.png",size=(640,760),cols=1)
import PIL.Image as I
ims=[I.open(WORK+f"/out/front_{n}.png") for n in "abc"]; o=I.new("RGB",(1920,760)); [o.paste(m,(640*i,0)) for i,m in enumerate(ims)]; o.save(WORK+"/out/front_options.png")
for k,n in(((1,1),"SidesAndFront"),((0,1),"FrontOnly")):
    cq.exporters.export(cq.Workplane().add(vs[k][0]),O+f"Body_TopShell_PLVR_{n}.stl",tolerance=.03,angularTolerance=.1)
    cq.exporters.export(cq.Workplane().add(cq.Compound.makeCompound(vs[k][1])),O+f"Body_TopShell_PLVR_{n}_Inlay.stl",tolerance=.03,angularTolerance=.1)
# ---- one print plate with every glue-in orange part, laid flat
pl=[]; X0=V(0,0,0); XA=V(1,0,0)
def put(s,x,y): b=s.BoundingBox(); pl.append(s.translate(V(x-b.xmin,y-b.ymin,-b.zmin)))
rng=parts["ringR"].rotate(X0,XA,90); w=parts["wedgeR"].rotate(X0,XA,90)
put(rng,0,0); put(rng,66,0); put(w,0,67); put(w,0,80)
for i,p in enumerate(pan*2): put(p.rotate(X0,XA,180),(i%2)*62,93+(i//2)*20)
pc=cq.Compound.makeCompound(pl); b=pc.BoundingBox(); print("plate",f"{b.xlen:.0f}x{b.ylen:.0f}x{b.zlen:.1f}","parts",len(pl),"solids",len(pc.Solids()),"overlaps",sum(pl[i].intersect(pl[j]).Volume()>.01 for i in range(len(pl)) for j in range(i)),"g ABS",round(pc.Volume()*1.04e-3,1))
cq.exporters.export(cq.Workplane().add(pc),O+"Orange_Parts_Plate.stl",tolerance=.03,angularTolerance=.1)
render([(p,OR,1) for p in pl],[((0,-.6,1),(0,1,0),"plate")],WORK+"/out/plate.png",size=(700,600),cols=1)
