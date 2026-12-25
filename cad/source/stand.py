"""Printed desk-edge single-leg test stand. Frame S: Z=0 desk top, Y=0 desk edge (desk at Y<0), hip axis along +Y."""
from paths import WORK
import cadquery as cq, math
OUT=WORK+"/out/stand/"
H=115.0            # hip axis height above desk top
YF=12.0            # upright front face (overhangs desk edge by 12 mm)
TP=10.0            # upright thickness
W=160.0            # width (X)
HT=170.0           # upright height
YB=-165.0          # base rear edge
TB=8.0             # base thickness
HOLES=[323,53,143,233]   # actuator back-hole angles in XZ (deg from +X to +Z)
def build():
    up=cq.Workplane("XZ").center(0,HT/2).rect(W,HT).extrude(TP).edges("|Y").edges(">Z").fillet(20).val()
    up=up.translate(cq.Vector(0,YF,0))        # XZ extrude(+) goes -Y: occupies Y [YF-TP, YF]
    base=cq.Workplane("XY").box(W,YF-YB,TB,centered=False).edges("|Z").edges("<Y").fillet(12).val().translate(cq.Vector(-W/2,YB,0))
    s=up.fuse(base)
    for x in (-72,72):
        g=cq.Workplane("YZ").polyline([(YF-TP,TB-1),(YF-TP,HT-25),(-100,TB-1)]).close().extrude(5,both=True).val().translate(cq.Vector(x,0,0))
        s=s.fuse(g)
    # centre spine gusset under boss area (behind plate) for torsion
    g=cq.Workplane("YZ").polyline([(YF-TP,TB-1),(YF-TP,H-40),(-60,TB-1)]).close().extrude(4,both=True).val()
    s=s.fuse(g)
    # hip boss + self-supporting 45 deg wedge under it
    boss=cq.Solid.makeCylinder(23,14,cq.Vector(0,YF,H),cq.Vector(0,1,0))
    wedge=cq.Workplane("YZ").polyline([(YF,H-23-14),(YF,H),(YF+14,H),(YF+14,H-23)]).close().extrude(14,both=True).val()
    wedge=wedge.intersect(cq.Workplane("YZ").polyline([(YF,H-23-14),(YF+14,H-23),(YF+14,H),(YF,H)]).close().extrude(14,both=True).val())
    boss=boss.fuse(wedge.cut(cq.Solid.makeCylinder(23,14,cq.Vector(0,YF,H),cq.Vector(0,1,0)).cut(cq.Solid.makeBox(60,20,60,cq.Vector(-30,YF-1,H)))) if False else wedge)
    boss=boss.cut(cq.Solid.makeCylinder(12.5,15,cq.Vector(0,YF-0.5,H),cq.Vector(0,1,0)))
    s=s.fuse(boss)
    trim=cq.Solid.makeCylinder(31,1.2,cq.Vector(0,YF,H),cq.Vector(0,1,0)).cut(cq.Solid.makeCylinder(26,1.2,cq.Vector(0,YF,H),cq.Vector(0,1,0)))
    s=s.fuse(trim)
    # M3 holes + counterbores from the back
    for a in HOLES:
        x=19.25*math.cos(math.radians(a)); z=H+19.25*math.sin(math.radians(a))
        s=s.cut(cq.Solid.makeCylinder(1.7,40,cq.Vector(x,YF-TP-1,z),cq.Vector(0,1,0)))
        s=s.cut(cq.Solid.makeCylinder(3.75,4.0,cq.Vector(x,YF-TP-0.01,z),cq.Vector(0,1,0)))
    # cable port arc above boss (connector points up)
    arc=None
    for a in range(60,121,3):
        c=cq.Solid.makeCylinder(6,TP+2,cq.Vector(40*math.cos(math.radians(a)),YF+1,H+40*math.sin(math.radians(a))),cq.Vector(0,-1,0))
        arc=c if arc is None else arc.fuse(c)
    s=s.cut(arc)
    # angle ticks every 30 deg (engraved) for zero-position reference, long tick at 0/90/180/270
    for a in range(0,360,30):
        L=10 if a%90==0 else 6
        if 55<a<125: continue
        tick=cq.Solid.makeBox(L,0.8,1.2,cq.Vector(52,YF-0.8,-0.6)).rotate(cq.Vector(0,0,0),cq.Vector(0,1,0),-a).translate(cq.Vector(0,0,H))
        s=s.cut(tick)
    for x in (-46,46):
        s=s.cut(cq.Workplane("XZ").center(x,48).rect(36,52).extrude(TP+2).edges("|Y").fillet(8).val().translate(cq.Vector(0,YF+1,0)))
    # base windows + clamp pads (raised rims) + zip-tie slots
    for x in (-36,36):
        s=s.cut(cq.Workplane("XY").rect(48,110).extrude(TB+2).edges("|Z").fillet(8).val().translate(cq.Vector(x,-70,-1)))
    for x in (-50,50):
        rim=cq.Workplane("XY").rect(48,44).extrude(2).val().cut(cq.Workplane("XY").rect(42,38).extrude(2).val()).translate(cq.Vector(x,YB+30,TB))
        s=s.fuse(rim)
    # zip-tie staples on the back face (nothing sweeps behind the upright): bar 3 mm off the face, 6 mm tie gap
    yb=YF-TP
    for x in (-30,30):
        st=cq.Solid.makeBox(8,5.5,16,cq.Vector(x-4,yb-5.5,88))
        st=st.cut(cq.Solid.makeBox(8,3.0,6,cq.Vector(x-4,yb-3.0,93)))
        s=s.fuse(st)
    return s.clean()
if __name__=="__main__":
    s=build()
    b=s.BoundingBox()
    print("stand valid",s.isValid(),"solids",len(s.Solids()),"vol cm3",round(s.Volume()/1000,1),f"bbox {b.xlen:.0f}x{b.ylen:.0f}x{b.zlen:.0f}")
    cq.exporters.export(cq.Workplane().add(s),OUT+"TestStand_DeskClamp.step")
