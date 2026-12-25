"""Leg assembly helper. World frame = hip linkage frame (hip axis = +z = lateral/outboard).
   -y world = down when the leg is posed."""
from paths import WORK
import cadquery as cq, math
D=WORK+"/data/"
_cache={}
def load(n):
    if n not in _cache: _cache[n]=cq.importers.importStep(D+n+".step").val()
    return _cache[n]
L1=100.0   # hip->knee
L2=90.0    # knee->wheel
def T(shape, rot=None, trans=(0,0,0)):
    s=shape
    if rot:
        for (ax,ang,center) in rot:
            s=s.rotate(cq.Vector(*center), cq.Vector(*center)+cq.Vector(*ax), ang)
    return s.translate(cq.Vector(*trans))

def leg(q_hip_deg, q_knee_deg, knee_clock=37, hip_link=None, knee_link=None):
    """q_hip: thigh angle (deg) about +z from +x. q_knee: shank angle relative to thigh (deg) about the knee axis.
       knee_clock: rotation of the knee actuator housing in the thigh (deg, about knee axis); valid: -53,37,127,217."""
    hip_link = hip_link or load("hip"); knee_link = knee_link or load("knee")
    rs=load("rs05"); dd=load("ddsm")
    parts={}
    # hip actuator: output face at z=13, +y_act -> +z. Rot_x(+90): y->z. Then 180 about z to clock pins.
    ha=T(rs,[((1,0,0),90,(0,0,0)),((0,0,1),180,(0,0,0))],(0,0,13))
    parts["hip_actuator"]=ha
    # thigh & everything distal rotates by q_hip about z
    # knee actuator: back face (y_act=-44) at z=10, +y_act -> -z.  (x,y,z)->(x, z, -y): Rot_x(-90)
    ka=T(rs,[((1,0,0),-90,(0,0,0))],(0,0,-34))
    ka=ka.rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),knee_clock).translate(cq.Vector(L1,0,0))
    # knee linkage: flip about x, z_w = -21 - z_k
    kl=T(knee_link,[((1,0,0),180,(0,0,0))],(L1,0,-21))
    # DDSM: Rot_x(-90) about origin then place: hub face y_d=-19.22 -> z_k=-5 ; center (x=-4.1,z=85.5)->(90,0)
    d=dd.translate(cq.Vector(4.1,19.22,-85.5))          # hub-face centre to origin
    d=d.rotate(cq.Vector(0,0,0),cq.Vector(1,0,0),-90)    # y_d -> -z_k
    d=d.translate(cq.Vector(90,0,-5))                    # in knee-link frame
    d=T(d,[((1,0,0),180,(0,0,0))],(L1,0,-21))           # knee-link frame -> world (zero pose)
    # knee rotation
    kl=kl.rotate(cq.Vector(L1,0,0),cq.Vector(L1,0,1),q_knee_deg)
    d=d.rotate(cq.Vector(L1,0,0),cq.Vector(L1,0,1),q_knee_deg)
    distal={"thigh":hip_link,"knee_actuator":ka,"shank":kl,"wheel":d}
    for k,v in distal.items():
        parts[k]=v.rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),q_hip_deg)
    return parts

def stance_angles(h, L1=L1, L2=L2, knee_back=True):
    """wheel directly below hip at depth h. returns (q_hip, q_knee) in deg; world down = -y."""
    # knee in front (+x) of the hip/wheel line
    c=(L1**2+h**2-L2**2)/(2*L1*h); a=math.acos(c)          # thigh angle from straight-down
    thigh_dir = -90 + math.degrees(a)                        # world angle of thigh
    K=(L1*math.cos(math.radians(thigh_dir)), L1*math.sin(math.radians(thigh_dir)))
    W=(0,-h)
    shank_dir=math.degrees(math.atan2(W[1]-K[1], W[0]-K[0]))
    return thigh_dir, shank_dir-thigh_dir
