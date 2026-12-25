from paths import WORK
import cadquery as cq, math
h=cq.importers.importStep(WORK+"/data/hip.step").val()
KC=cq.Vector(100,0,0)
OLD=[0,90,180,270]; NEW=[53,143,233,323]; R=19.25
# 1) plug the original holes (z 10 -> 15 slab, r=3 plug sits inside solid plate region r 16.25..22.25 from knee centre)
plugs=None
for a in OLD:
    c=cq.Solid.makeCylinder(3.0,5.0,cq.Vector(100+R*math.cos(math.radians(a)),R*math.sin(math.radians(a)),10.0),cq.Vector(0,0,1))
    plugs=c if plugs is None else plugs.fuse(c)
v=h.fuse(plugs).clean()
# 2) new holes, same diameter as original (4.5), through z 9..16
for a in NEW:
    c=cq.Solid.makeCylinder(2.25,8.0,cq.Vector(100+R*math.cos(math.radians(a)),R*math.sin(math.radians(a)),9.0),cq.Vector(0,0,1))
    v=v.cut(c)
# 3) cable notches at 90 and 270 deg: profile in (tangential t, z) plane, extruded radially r 21..40
W=18.0; ZTOP=8.0; RF=3.0
def notch(angle):
    prof=(cq.Workplane("XZ").center(0,0)
          .moveTo(-W/2,-2).lineTo(W/2,-2).lineTo(W/2,ZTOP-RF)
          .threePointArc((W/2-RF*(1-math.cos(math.pi/4)),ZTOP-RF*(1-math.sin(math.pi/4))),(W/2-RF,ZTOP))
          .lineTo(-W/2+RF,ZTOP)
          .threePointArc((-W/2+RF*(1-math.cos(math.pi/4)),ZTOP-RF*(1-math.sin(math.pi/4))),(-W/2,ZTOP-RF))
          .close())
    # XZ workplane normal is -Y; extrude along -Y means radial outward if we later rotate. Build pointing +Y radially.
    sol=prof.extrude(-19.0).val()          # extrudes toward +Y (XZ normal is -Y)
    sol=sol.translate(cq.Vector(0,21.0,0)) # radial span 21..40 along +Y
    sol=sol.rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),angle-90).translate(KC)
    return sol
for a in (90,270):
    v=v.cut(notch(a))
v=v.clean()
print("valid",v.isValid(),"solids",len(v.Solids()),"vol",round(v.Volume(),1),"orig",round(h.Volume(),1))
b=v.BoundingBox(); print(f"bbox x[{b.xmin:.2f},{b.xmax:.2f}] y[{b.ymin:.2f},{b.ymax:.2f}] z[{b.zmin:.2f},{b.zmax:.2f}]")
cq.exporters.export(cq.Workplane().add(v),WORK+"/out/HipLinkage_V2.step")
