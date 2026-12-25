from paths import WORK
import sys
from render_clean import *
import body as BD
from shapely.geometry import LineString
from cadquery import Vector as V
# traced from the lower sketch (pixels), with facing edges made parallel
A=[(45,1618),(522,1512),(572,1235)]; B=[(588,1500),(639,1215),(785,1212)]; C=[(285,1612),(945,1465.5),(515,1790)]
x0,x1,y0,y1=45,945,1212,1790
H=17.0; k=H/(y1-y0)
L=[[((x-(x0+x1)/2)*k,((y0+y1)/2-y)*k) for x,y in p] for p in(A,B,C)]
D=0.8; X=4.0; Z=40.5
def prism(pts,at,normal):  # pts in mm on the wall; extrude D+0.5 outward from D deep
    w=cq.Wire.makePolygon([at(*p) for p in pts],close=True)
    return cq.Solid.extrudeLinear(w,[],V(*normal)*(D+0.5))
logo=[]
for s in(1,-1):            # robot front is +X: seen from the left side front points left, so mirror there
    for p in L: logo.append(prism(p,lambda u,v,s=s:V(X+u,s*(55-D),Z+v),(0,s,0)))
h=6.5; g=[]                # angular letters to match the bird
strokes={"P":[(0,0),(0,h),(3.6,h),(3.6,h*.45),(0,h*.45)],"L":[(0,h),(0,0),(3.4,0)],"V":[(0,h),(2.1,0),(4.2,h)],"R":None}
def poly(l,w=1.15): return list(LineString(l).buffer(w/2,cap_style=2,join_style=2,mitre_limit=2.2).exterior.coords)[:-1]
from shapely.ops import unary_union
def letter(c):
    if c=="R": return unary_union([LineString(l).buffer(.575,cap_style=2,join_style=2,mitre_limit=2.2) for l in ([(0,-.0),(0,h),(3.6,h),(3.6,h*.45),(0,h*.45)],[(1.5,h*.45),(3.8,0)])])
    return LineString(strokes[c]).buffer(.575,cap_style=2,join_style=2,mitre_limit=2.2)
u=0; text=[]; polys=[]
for c,adv in zip("PLVR",(6.0,5.3,6.4,4.4)): polys.append((letter(c),u)); u+=adv
YR=-37.0; ZT=34.0
for q,o in polys:
    f=lambda a,b,o=o:V(-75+D,YR+u-(a+o),ZT+b)
    outer=cq.Wire.makePolygon([f(*p) for p in list(q.exterior.coords)[:-1]],close=True)
    inn=[cq.Wire.makePolygon([f(*p) for p in list(r.coords)[:-1]],close=True) for r in q.interiors]
    text.append(cq.Solid.extrudeLinear(outer,inn,V(-(D+.5),0,0)))
sh0=cq.importers.importStep(WORK+"/out/body/Body_TopShell.step").val()
# trim anything outside the intended outer surface (a flange edge poked through the sloped nose)
prof=[(BD.X0,30),(85,30),(53,62),(BD.X0,62)]
o=cq.Workplane().add(BD.xz_profile(prof,-55,55)).edges("|Z").fillet(14)
o=o.edges(cq.selectors.BoxSelector((52,-56,29),(86,56,63))).edges("not |Y").fillet(13.5).faces(">Z").edges().fillet(12).val()
v0=sh0.Volume(); extra=sh0.intersect(cq.Solid.makeBox(200,120,31,V(-80,-60,30))).cut(o); print("sticking out before, mm3",round(extra.Volume(),1))
sh0=sh0.cut(extra); print("trimmed",round(v0-sh0.Volume(),1),"valid",sh0.isValid(),len(sh0.Solids()))

keep=sh0
cq.exporters.export(cq.Workplane().add(keep),WORK+"/print/Body_TopShell_plain.step")
import pickle
O=WORK+"/print/"
cq.exporters.export(cq.Workplane().add(cq.Compound.makeCompound(text)),WORK+"/print/_text.step")
