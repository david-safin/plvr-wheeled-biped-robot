"""Knee linkage V3: V2 plus cable slits in the wheel mount, so the wheel cable leaves through the linkage, not against the tyre."""
import math, cadquery as cq
from cadquery import Vector as V
from paths import WORK
O=WORK+"/print/"; W=6.0; RC=4.0
def slits(k):
    # turn the wheel screws 30 deg so one slit points straight at the knee: the part is then the same for both legs
    p=lambda a:(90+7.6*math.cos(math.radians(a)),7.6*math.sin(math.radians(a)))
    for a in(90,210,330): k=k.fuse(cq.Solid.makeCylinder(1.4,15,V(*p(a),-5)))
    for a in(0,120,240): k=k.cut(cq.Solid.makeCylinder(1.4,15.4,V(*p(a),-5.2)))
    c=cq.Solid.makeCylinder(RC,5.5,V(90,0,-5.5))
    for a in(60,180,300):   # midway between the three wheel screws
        s=cq.Workplane("XY").box(20,W,5.5,centered=(False,True,False)).val().translate(V(0,0,-5.5)).rotate(V(0,0,0),V(0,0,1),a).translate(V(90,0,0))
        c=c.fuse(s)
    return k.cut(c).clean()
if __name__=="__main__":
    k=cq.importers.importStep(O+"KneeLinkage_V2.step").val(); v=slits(k); b=v.BoundingBox()
    print("valid",v.isValid(),"solids",len(v.Solids()),"z",round(b.zmin,2),round(b.zmax,2),"removed mm3",round(k.Volume()-v.Volume()),"added",round(v.cut(k).Volume(),3))
    E=lambda f,**q:cq.exporters.export(cq.Workplane().add(v),O+f,**q)
    E("KneeLinkage_V3.step"); E("KneeLinkage_V3.stl",tolerance=.03,angularTolerance=.1)
