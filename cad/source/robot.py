"""Full robot assembly. Robot frame: X fwd, Y left, Z up, origin on hip axis."""
from paths import WORK
import sys, math
import cadquery as cq
from asm import load, T, L1, L2, stance_angles
B=WORK+"/out/body/"
YH=100.0     # hip-linkage inner face offset from centre plane
_c={}
def get(p):
    if p not in _c: _c[p]=cq.importers.importStep(p).val()
    return _c[p]
def thigh_v2(): return get(WORK+"/out/HipLinkage_V2.step")
def rs(nopins=False):
    r=load("rs05")
    if nopins:
        if "rsnp" not in _c: _c["rsnp"]=r.cut(cq.Solid.makeBox(60,10,60,cq.Vector(-30,0.0,-30)))
        return _c["rsnp"]
    return r
def leg_W(q_hip, q_knee, hip_clock, knee_clock, nopins=False):
    r=rs(nopins); dd=load("ddsm"); kn=load("knee"); th=thigh_v2()
    P={}
    ha=T(r,[((1,0,0),90,(0,0,0)),((0,0,1),180,(0,0,0))],(0,0,13)).rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),hip_clock)
    P["hip_actuator"]=ha
    ka=T(r,[((1,0,0),-90,(0,0,0))],(0,0,-34)).rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),knee_clock).translate(cq.Vector(L1,0,0))
    kl=T(kn,[((1,0,0),180,(0,0,0))],(L1,0,-21))
    d=dd.translate(cq.Vector(4.1,19.22,-85.5)).rotate(cq.Vector(0,0,0),cq.Vector(1,0,0),-90).translate(cq.Vector(90,0,-5))
    d=T(d,[((1,0,0),180,(0,0,0))],(L1,0,-21))
    kl=kl.rotate(cq.Vector(L1,0,0),cq.Vector(L1,0,1),q_knee); d=d.rotate(cq.Vector(L1,0,0),cq.Vector(L1,0,1),q_knee)
    for k,v in {"thigh":th,"knee_actuator":ka,"shank":kl,"wheel":d}.items():
        P[k]=v.rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),q_hip)
    return P
from OCP.gp import gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
def _trsf(m):
    t=gp_Trsf(); t.SetValues(*m[0],*m[1],*m[2]); return t
ML=_trsf([[-1,0,0,0],[0,0,1,YH],[0,1,0,0]])
MR=_trsf([[1,0,0,0],[0,0,-1,-YH],[0,1,0,0]])
def xform(shape,t): return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped,t,True).Shape())
def leg_R(side, h=150.0, dq_hip=0.0, q_knee=None, nopins=False):
    qh,qk=stance_angles(h)
    if q_knee is not None: qk=-abs(q_knee)
    if side=="L":
        P=leg_W(qh+dq_hip,qk,20,-90,nopins); M=ML
    else:
        P=leg_W(180-qh-dq_hip,-qk,160,90,nopins); M=MR
    return {f"{side}_{k}":xform(v,M) for k,v in P.items()}
def body_parts(mezz=False):
    names=["Body_Chassis","Body_ElectronicsPlate","Body_BatteryTray","Body_TopShell","Body_RearHatch"]+(["Body_FutureMezzanine"] if mezz else [])
    return {n:get(B+n+".step") for n in names}
def placeholders():
    return {"PH_Battery_5S3000":cq.Solid.makeBox(145,46,44,cq.Vector(-60,-23,-47)),
            "PH_PowerBoard_50x70":cq.Solid.makeBox(50,70,1.6,cq.Vector(-68,-35,11.5)),
            "PH_ControllerBoard_50x70":cq.Solid.makeBox(50,70,1.6,cq.Vector(-10,-35,11.5)),
            "PH_Teensy41":cq.Solid.makeBox(61,18,4,cq.Vector(-15.5,8,13.1+8)),
            "PH_Pi5_with_cooler":cq.Solid.makeBox(85,56,21,cq.Vector(-36,-28,28.5+5))}
