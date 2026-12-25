from paths import WORK
import sys, math
import cadquery as cq
from cadquery import Vector as V
k=cq.importers.importStep(WORK+"/data/knee.step").val(); v=k
pts=[(90+7.6*math.cos(math.radians(a)),7.6*math.sin(math.radians(a))) for a in (90,210,330)]
for x,y in pts: v=v.cut(cq.Solid.makeCylinder(1.4,15.4,V(x,y,-5.2)))
v=v.clean()
b0,b1=k.BoundingBox(),v.BoundingBox()
print("knee V2 valid",v.isValid(),"solids",len(v.Solids()),"volume change mm3",round(v.Volume()-k.Volume(),1),"expected",round(-3*15*math.pi*(1.4**2-1.2**2),1))
print("same outside size",all(abs(getattr(b0,n)-getattr(b1,n))<1e-3 for n in("xmin","xmax","ymin","ymax","zmin","zmax")))
def blocked(s,x,y,r,z0,z1): return round(s.intersect(cq.Solid.makeCylinder(r,z1-z0,V(x,y,z0))).Volume(),3)
print("screw path blocked V1/V2:",[(blocked(k,x,y,1.25,-6,30),blocked(v,x,y,1.25,-6,30)) for x,y in pts],"6 mm washer space blocked:",[blocked(v,x,y,3.0,10.05,13) for x,y in pts])
O=WORK+"/print/"
W=lambda s:cq.Workplane().add(s)
cq.exporters.export(W(v),O+"KneeLinkage_V2.step"); cq.exporters.export(W(v),O+"KneeLinkage_V2.stl",tolerance=0.03,angularTolerance=0.1)
h=cq.importers.importStep(WORK+"/out/HipLinkage_V2.step").val()
cq.exporters.export(W(h),O+"HipLinkage_V2.stl",tolerance=0.03,angularTolerance=0.1)
c=cq.importers.importStep(WORK+"/out/body/Body_Chassis.step").val()
cq.exporters.export(W(c),O+"Body_Chassis.stl",tolerance=0.03,angularTolerance=0.1); cq.exporters.export(W(c),O+"Body_Chassis.step")
s=cq.importers.importStep(WORK+"/out/stand/TestStand_DeskClamp.step").val()
def segs(sh,x,z,s0,s1,off):
    r=sh.intersect(cq.Solid.makeBox(.05,s1-s0,.05,V(x-.025,s0,z-.025)))
    return [(round(q.BoundingBox().ymin,2),round(q.BoundingBox().ymax,2)) for q in r.Solids()]
def cyl(sh,r,cy,cz):
    out=set()
    for f in sh.Faces():
        if f.geomType()!="CYLINDER": continue
        g=f._geomAdaptor().Cylinder(); p=g.Axis().Location(); d=g.Axis().Direction()
        if abs(abs(d.Y())-1)<1e-3 and abs(g.Radius()-r)<.02 and abs(math.hypot(p.X(),p.Z()-cz)-19.25)<.05 and f.Center().y*cy>0:
            b=f.BoundingBox(); out.add((round(math.degrees(math.atan2(p.Z()-cz,p.X())))%360,round(b.ymin,1),round(b.ymax,1)))
    return sorted(out)
for n,sh,cy,cz in(("stand",s,1,115),("chassis L",c,1,0),("chassis R",c,-1,0)):
    print(n,"screw holes (angle, from, to)",cyl(sh,1.7,cy,cz)); print("    head recess",cyl(sh,3.75,cy,cz))
b=c.BoundingBox(); print("chassis valid",c.isValid(),len(c.Solids()),f"{b.xlen:.0f}x{b.ylen:.0f}x{b.zlen:.0f}")
rho=1.24; 
for n,q in(("hip",h),("knee",v),("chassis",c)): print(n,"cm3",round(q.Volume()/1000,1))
