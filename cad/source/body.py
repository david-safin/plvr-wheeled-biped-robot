"""Robot body (robot frame: X fwd, Y left, Z up, origin on the coaxial hip axis)."""
from paths import WORK
import cadquery as cq, math
OUT=WORK+"/out/body/"
X0,X1=-75.0,115.0        # body length
YW=55.0                  # half width (flank outer face)
ZB,ZT=-55.0,30.0         # tub bottom / rim
CH=30.0                  # front-top chamfer size (45 deg)
CB=16.0                  # front-bottom chamfer
T=4.0                    # wall
HIPCLOCK={"L":[33,123,213,303],"R":[17,107,197,287]}   # actuator back-hole angles in XZ (deg from +X toward +Z)
CABLE_ANG=160.0          # hip actuator connector direction (rear, 20 deg up)

def xz_profile(pts, y0, y1):
    wp=cq.Workplane("XZ").polyline(pts).close()
    s=wp.extrude(-(y1-y0)).val()            # XZ normal is -Y -> extrude(-d) goes +Y
    return s.translate(cq.Vector(0,y0,0))

def tub():
    outer=xz_profile([(X0,ZB),(X1-CB,ZB),(X1,ZB+CB),(X1,ZT-CH),(X1-CH,ZT),(X0,ZT)],-YW,YW)
    o=cq.Workplane().add(outer)
    o=o.edges("|Z").fillet(14)
    try:
        o=o.edges(cq.selectors.BoxSelector((X1-CH-1,-YW-1,ZT-CH-1),(X1+1,YW+1,ZT+1))).edges("not |Y").fillet(13.5)
    except Exception as e: print("chamfer-side fillet skipped",e)
    try: o=o.edges(cq.selectors.BoxSelector((X1-CB-1,-YW-1,ZB-1),(X1+1,YW+1,ZB+CB+1))).edges("not |Y").fillet(13.5)
    except Exception as e: print("lower chamfer fillet skipped",e)
    o=o.edges("<Z").fillet(8)
    c=X1+(ZT-CH)-T*math.sqrt(2)   # inner chamfer plane: X+Z=c
    cb=(X1-ZB-CB)-T*math.sqrt(2)   # inner lower plane X-Z=cb
    inner=xz_profile([(X0+T,ZB+T),(cb+ZB+T,ZB+T),(X1-T,(X1-T)-cb),(X1-T,c-(X1-T)),(c-(ZT+12),ZT+12),(X0+T,ZT+12)],-YW+T,YW-T)
    i=cq.Workplane().add(inner).edges("|Z").fillet(10)
    try: i=i.faces("<Z").edges("not |Y").fillet(4)
    except Exception as e: print("inner floor fillet skipped",e)
    body=o.val().cut(i.val())
    for s in (1,-1):
        yi=s*(YW-T)              # inner flank face
        # reinforcement ring inside flank around hip axis
        ring=cq.Solid.makeCylinder(33,5,cq.Vector(0,yi,0),cq.Vector(0,-s,0))
        rib_dn=cq.Solid.makeBox(8,6,ZB+T-(-26)+0.0 if False else 26+ZB+T,cq.Vector(-4,yi-(6 if s>0 else 0),ZB+T)) if False else None
        ribs=[cq.Solid.makeBox(8,6,abs(ZB+T)-26,cq.Vector(-4,min(yi,yi-s*6),ZB+T)),            # down to floor
              cq.Solid.makeBox(abs(X0+T)-26,6,8,cq.Vector(X0+T,min(yi,yi-s*6),-14)),             # to rear wall (below plate)
              cq.Solid.makeBox(60,6,8,cq.Vector(26,min(yi,yi-s*6),-14))]                         # forward
        ring=ring.intersect(cq.Solid.makeBox(80,20,54,cq.Vector(-40,-10+s*45,-33)))
        body=body.fuse(ring)
        for r in ribs: body=body.fuse(r)
        # hip boss outside
        boss=cq.Solid.makeCylinder(23,14,cq.Vector(0,s*YW,0),cq.Vector(0,s,0))
        trim=cq.Solid.makeCylinder(31,1.5,cq.Vector(0,s*YW,0),cq.Vector(0,s,0)).cut(cq.Solid.makeCylinder(26,1.5,cq.Vector(0,s*YW,0),cq.Vector(0,s,0)))
        boss=boss.cut(cq.Solid.makeCylinder(12.5,14,cq.Vector(0,s*YW,0),cq.Vector(0,s,0)))
        body=body.fuse(boss).fuse(trim)
        # plate bosses (insert M3 x 5.7) top at Z=2
        for xb in (-58,50,85):
            body=body.fuse(cq.Solid.makeBox(12,8,12,cq.Vector(xb-6,min(yi,yi-s*8),2-12)))
        # shell-lip screw holes (countersunk M3 through flank at Z=26)
        for xb in (-50,50):
            body=body.cut(cq.Solid.makeCylinder(1.7,20,cq.Vector(xb,s*(YW+1),26),cq.Vector(0,-s,0)))
            body=body.cut(cq.Solid.makeCone(3.3,1.6,1.7,cq.Vector(xb,s*(YW+0.01),26),cq.Vector(0,-s,0)))
    # cut plate-boss insert holes after fuse
    for s in (1,-1):
        for xb in (-58,50,85):
            body=body.cut(cq.Solid.makeCylinder(2.0,7,cq.Vector(xb,s*47,2-7),cq.Vector(0,0,1)))
    # hip actuator bolt holes: through boss+flank+ring, counterbore from inside
    for s,side in ((1,"L"),(-1,"R")):
        for a in HIPCLOCK[side]:
            x=19.25*math.cos(math.radians(a)); z=19.25*math.sin(math.radians(a))
            body=body.cut(cq.Solid.makeCylinder(1.7,40,cq.Vector(x,s*(YW+15),z),cq.Vector(0,-s,0)))
            body=body.cut(cq.Solid.makeCylinder(3.75,4.0+0.01,cq.Vector(x,s*(YW-T-6-0.01),z),cq.Vector(0,s,0)))
        # cable port: arc slot r 34..44, 150..200 deg, through flank wall
        arc=None
        for a in range(150,201,2):
            c=cq.Solid.makeCylinder(5,12,cq.Vector(39*math.cos(math.radians(a)),s*(YW+2),39*math.sin(math.radians(a))),cq.Vector(0,-s,0))
            arc=c if arc is None else arc.fuse(c)
        body=body.cut(arc)
        # recessed vent panel on flank front
        panel=cq.Workplane("XZ").center(72,-25).rect(50,36).extrude(-0.8).edges("|Y").fillet(5).val()
        panel=panel.translate(cq.Vector(0,s*YW-(0.8 if s>0 else 0),0)) if s>0 else panel.translate(cq.Vector(0,-YW,0))
        body=body.cut(panel)
        for k in range(5):
            slot=cq.Workplane("XY").slot2D(38,3.2).extrude(12).val()      # in XY, extrude Z -> rotate to Y
            slot=slot.rotate(cq.Vector(0,0,0),cq.Vector(1,0,0),-90)      # extrusion now along +Y
            slot=slot.translate(cq.Vector(72,s*YW-6 if s>0 else -YW-6,-38+k*6.5))
            body=body.cut(slot)
    # neck pad on chamfer: reinforcement + 4 insert holes + cable slot
    n=cq.Vector(1,0,1).normalized(); sdir=cq.Vector(-1,0,1).normalized()
    cen=cq.Vector(X1-CH/2,0,ZT-CH/2)
    pad=cq.Solid.makeBox(48,50,7,cq.Vector(-24,-25,-T-7)).rotate(cq.Vector(0,0,0),cq.Vector(0,1,0),-45).translate(cen)
    body=body.fuse(pad.intersect(xz_profile([(X0,ZB),(X1-CB,ZB),(X1,ZB+CB),(X1,ZT-CH),(X1-CH,ZT),(X0,ZT)],-YW,YW)))
    for dy in (-18,18):
        for ds in (-12,12):
            p=cen+cq.Vector(0,dy,0)+sdir*ds
            body=body.cut(cq.Solid.makeCylinder(2.0,9,p+n*0.01,-n))
    slot=cq.Workplane("XY").slot2D(28,10).extrude(30).val()   # long axis X -> rotate to Y
    slot=slot.rotate(cq.Vector(0,0,0),cq.Vector(0,0,1),90).translate(cq.Vector(0,0,-15))
    slot=slot.rotate(cq.Vector(0,0,0),cq.Vector(0,1,0),45).translate(cen)
    body=body.cut(slot)
    for xx in (-22,47):
        body=body.cut(cq.Workplane("XY").rect(44,34).extrude(10).edges("|Z").fillet(8).val().translate(cq.Vector(xx,0,ZB-2)))
    fp=cq.Workplane("YZ").rect(70,26).extrude(1.0).edges("|X").fillet(5).val().translate(cq.Vector(X1-1.0,0,-20))
    body=body.cut(fp)
    for k in range(3):
        body=body.cut(cq.Workplane("YZ").slot2D(50,3.0).extrude(8).val().translate(cq.Vector(X1-6,0,-28+k*7)))
    # rear: battery hatch opening + service port + hatch insert pads
    body=body.fuse(cq.Solid.makeBox(6,10,14,cq.Vector(X0+T,30,-33))).fuse(cq.Solid.makeBox(6,10,14,cq.Vector(X0+T,-40,-33)))
    body=body.cut(cq.Solid.makeBox(20,58,49,cq.Vector(X0-5,-29,ZB+T)))
    body=body.cut(cq.Workplane("YZ").center(0,13).rect(32,14).extrude(20).edges("|X").fillet(3).val().translate(cq.Vector(X0-5,0,0)))
    for yy in (35,-35):
        body=body.cut(cq.Solid.makeCylinder(2.0,8,cq.Vector(X0-0.01,yy,-26),cq.Vector(1,0,0)))
    # battery-tray screw holes (countersunk from below)
    for xx in (-55,80):
        for yy in (32,-32):
            body=body.cut(cq.Solid.makeCylinder(1.7,10,cq.Vector(xx,yy,ZB-1),cq.Vector(0,0,1)))
            body=body.cut(cq.Solid.makeCone(3.3,1.7,1.6,cq.Vector(xx,yy,ZB-0.01),cq.Vector(0,0,1)))
    return body

def plate():
    Z0,TH=2.0,3.5
    pts=[(-69,-48.5),(-37,-48.5),(-35,-44),(35,-44),(37,-48.5),(92,-48.5),(92,48.5),(37,48.5),(35,44),(-35,44),(-37,48.5),(-69,48.5)]
    p=cq.Workplane("XY").polyline(pts).close().extrude(TH).edges("|Z").edges(cq.selectors.BoxSelector((-70,-50,-1),(-68,50,TH+1))).fillet(10).edges("|Z").edges(cq.selectors.BoxSelector((91,-50,-1),(93,50,TH+1))).fillet(5).val().translate(cq.Vector(0,0,Z0))
    def hole(x,y,d=3.4): return cq.Solid.makeCylinder(d/2,TH+2,cq.Vector(x,y,Z0-1),cq.Vector(0,0,1))
    for xb in (-58,50,85):
        for yb in (47,-47): p=p.cut(hole(xb,yb))
    # perfboard bays 50x70 (X x Y): diagonal slots covering 44x64..47x67 hole spacing
    bays={"power":(-43,0),"controller":(15,0),"front_lowprofile":(64,0)}
    for name,(cx,cy) in bays.items():
        for sx in (1,-1):
            for sy in (1,-1):
                a=cq.Vector(cx+sx*22,cy+sy*32,0); b=cq.Vector(cx+sx*23.5,cy+sy*33.5,0)
                sl=cq.Workplane("XY").slot2D(2.1*math.sqrt(2)+3.4,3.4,angle=math.degrees(math.atan2(sy,sx))).extrude(TH+2).val()
                p=p.cut(sl.translate(cq.Vector((a.x+b.x)/2,(a.y+b.y)/2,Z0-1)))
    # mezzanine standoff holes
    for x in (-38,48):
        for y in (40,-40): p=p.cut(hole(x,y))
    # cable notches: sides (leg cable ports), rear (battery leads), front (neck)
    for s in (1,-1):
        p=p.cut(cq.Solid.makeBox(22,10,TH+2,cq.Vector(-48,s*48.5-(10 if s>0 else 0)+ (0 if s>0 else 0),Z0-1)) if s>0 else cq.Solid.makeBox(22,10,TH+2,cq.Vector(-48,-48.5,Z0-1)))
    p=p.cut(cq.Solid.makeBox(10,30,TH+2,cq.Vector(-70,-15,Z0-1)))
    p=p.cut(cq.Solid.makeBox(8,28,TH+2,cq.Vector(85,-14,Z0-1)))
    # zip-tie slot pairs
    for x in (-25,30,78):
        for s in (1,-1):
            for dx in (-3,3): p=p.cut(cq.Solid.makeBox(2,4.5,TH+2,cq.Vector(x+dx-1,s*40-2.25,Z0-1)))
    return p

def tray():
    zf=ZB+T   # floor top -51
    base=cq.Workplane("XY").box(150,72,2,centered=False).edges("|Z").fillet(4).val().translate(cq.Vector(-62,-36,zf+2))
    t=base
    for s in (1,-1):
        t=t.fuse(cq.Solid.makeBox(146,2.5,14,cq.Vector(-60,s*23.5-(0 if s>0 else 2.5),zf+4)))
    t=t.fuse(cq.Solid.makeBox(2.5,52,16,cq.Vector(85.5,-26,zf+4)))
    for xx in (-55,80):
        for yy in (32,-32):
            t=t.fuse(cq.Solid.makeCylinder(4.5,8,cq.Vector(xx,yy,zf),cq.Vector(0,0,1)))
            t=t.cut(cq.Solid.makeCylinder(2.0,6,cq.Vector(xx,yy,zf-0.01),cq.Vector(0,0,1)))
    for xx in (-20,50):
        for s in (1,-1):
            t=t.cut(cq.Solid.makeBox(22,3,10,cq.Vector(xx-11,s*29.5-1.5,zf)))
    # lightening windows in base
    for xx in (-40,15,65):
        t=t.cut(cq.Workplane("XY").slot2D(30,14).extrude(5).val().translate(cq.Vector(xx,0,zf+1)))
    return t

def top_shell():
    ZT2=62.0
    prof=[(X0,ZT),(X1-CH,ZT),(X1-CH-(ZT2-ZT),ZT2),(X0,ZT2)]
    s=cq.Workplane().add(xz_profile(prof,-YW,YW))
    s=s.edges("|Z").fillet(14)
    try: s=s.edges(cq.selectors.BoxSelector((X1-CH-(ZT2-ZT)-1,-YW-1,ZT-1),(X1-CH+1,YW+1,ZT2+1))).edges("not |Y").fillet(13.5)
    except Exception as e: print("shell slope fillet skipped",e)
    try: s=s.faces(">Z").edges().fillet(12)
    except Exception as e: print("top fillet skipped",e)
    solid=s.val()
    TS=2.4
    c2=(X1-CH-(ZT2-ZT))+ZT2      # slope plane X+Z=c2 ; inner plane offset
    ci=c2-TS*math.sqrt(2)
    inner=cq.Workplane().add(xz_profile([(X0+TS,ZT-5),(ci-(ZT-5),ZT-5),(ci-(ZT2-TS),ZT2-TS),(X0+TS,ZT2-TS)],-YW+TS,YW-TS))
    for sel,r in (("|Z",11.6),):
        inner=inner.edges(sel).fillet(r)
    try: inner=inner.edges(cq.selectors.BoxSelector((ci-ZT2-1,-YW,ZT-1),(ci-ZT+6,YW,ZT2))).edges("not |Y").fillet(11.0)
    except Exception as e: print("inner slope fillet skipped",e)
    try: inner=inner.faces(">Z").edges().fillet(9.6)
    except Exception as e: print("inner top fillet skipped",e)
    sh=solid.cut(inner.val())
    print("shell body valid",sh.isValid(),round(sh.Volume()/1000,1))
    # flange + lip into tub (one solid overlapping the shell walls)
    def rbox(x0,x1,y,z0,z1,r):
        return cq.Workplane("XY").box(x1-x0,2*y,z1-z0,centered=False).edges("|Z").fillet(r).val().translate(cq.Vector(x0,-y,z0))
    flange=rbox(X0+0.5,X1-CH-0.5,YW-0.5,ZT,ZT+2.4,13.5).cut(rbox(X0+7,X1-CH-7,YW-7,ZT-1,ZT+3.4,7))
    lip=rbox(X0+T+0.3,70,YW-T-0.3,ZT-8,ZT+0.5,9.7).cut(rbox(X0+T+2.7,80,YW-T-2.7,ZT-9,ZT+1,7.3))
    lip=flange.fuse(lip)
    for xb in (-50,50):
        for yy in (1,-1):
            lip=lip.fuse(cq.Solid.makeBox(10,6,8,cq.Vector(xb-5,yy*(YW-T-0.3)-(6 if yy>0 else 0),ZT-8)))
            lip=lip.cut(cq.Solid.makeCylinder(2.0,8,cq.Vector(xb,yy*(YW-T-0.3+0.01),26),cq.Vector(0,-yy,0)))
    sh=sh.fuse(lip)
    # spine ridge + e-stop seat
    spine=cq.Workplane("XY").box(100,28,7,centered=False).edges("|Z").fillet(6).edges(">Z").fillet(3).val().translate(cq.Vector(-70,-14,ZT2-1))
    sh=sh.fuse(spine)
    # IDEC YW1B e-stop: round seat, 4 mm panel, pocket for the lock ring from below
    XE,PT=-46.0,ZT2+6
    up=cq.Vector(0,0,1)
    sh=sh.fuse(cq.Solid.makeCylinder(23,PT-(ZT2-TS),cq.Vector(XE,0,ZT2-TS),up))
    sh=sh.cut(cq.Solid.makeCylinder(19,PT-4-(ZT2-TS-3),cq.Vector(XE,0,ZT2-TS-3),up))
    sh=sh.cut(cq.Solid.makeCylinder(11.2,20,cq.Vector(XE,0,ZT2-8),up))
    # vent slots beside spine
    for xv in (-15,-3,9,21):
        for yy in (1,-1):
            sh=sh.cut(cq.Workplane("XY").slot2D(18,3.5,angle=90).extrude(12).val().translate(cq.Vector(xv,yy*31,ZT2-8)))
    return sh

def rear_hatch():
    h=cq.Workplane("YZ").rect(80,60).extrude(3).edges("|X").fillet(6).val().translate(cq.Vector(X0-3,0,-26.5+2))
    lip=cq.Workplane("YZ").rect(57,48).extrude(4).edges("|X").fillet(2).val().translate(cq.Vector(X0,0,ZB+T+24.5))
    lip=lip.cut(cq.Workplane("YZ").rect(52,43).extrude(4).val().translate(cq.Vector(X0,0,ZB+T+24.5)))
    h=h.fuse(lip)
    for yy in (35,-35):
        h=h.cut(cq.Solid.makeCylinder(1.7,10,cq.Vector(X0-5,yy,-26),cq.Vector(1,0,0)))
        h=h.cut(cq.Solid.makeCone(3.3,1.7,1.6,cq.Vector(X0-3.01,yy,-26),cq.Vector(1,0,0)))
    # finger notch + balance-lead pass slot
    h=h.cut(cq.Workplane("YZ").slot2D(20,5).extrude(4).val().translate(cq.Vector(X0-3.5,0,-4)))
    return h

def mezzanine():
    Z0=25.5; TH=3.0
    m=cq.Workplane("XY").box(94,88,TH,centered=False).edges("|Z").fillet(5).val().translate(cq.Vector(-40,-44,Z0))
    for x in (-38,48):
        for y in (40,-40): m=m.cut(cq.Solid.makeCylinder(1.7,TH+2,cq.Vector(x,y,Z0-1),cq.Vector(0,0,1)))
    x0=-36
    for dx in (3.5,61.5):
        for y in (24.5,-24.5): m=m.cut(cq.Solid.makeCylinder(1.35,TH+2,cq.Vector(x0+dx,y,Z0-1),cq.Vector(0,0,1)))
    m=m.cut(cq.Workplane("XY").slot2D(30,5,angle=90).extrude(TH+2).val().translate(cq.Vector(51,0,Z0-1)))
    m=m.cut(cq.Workplane("XY").slot2D(40,16).extrude(TH+2).val().translate(cq.Vector(0,-33,Z0-1)))
    return m

if __name__=="__main__":
    import time
    parts={}
    for name,fn in (("Body_Chassis",tub),("Body_ElectronicsPlate",plate),("Body_BatteryTray",tray),("Body_TopShell",top_shell),("Body_RearHatch",rear_hatch),("Body_FutureMezzanine",mezzanine)):
        t=time.time(); s=fn(); s=s.clean() if hasattr(s,"clean") else s
        parts[name]=s
        b=s.BoundingBox()
        print(f"{name}: valid={s.isValid()} solids={len(s.Solids())} vol={s.Volume()/1000:.1f} cm3 bbox {b.xlen:.0f}x{b.ylen:.0f}x{b.zlen:.0f} ({time.time()-t:.1f}s)")
        cq.exporters.export(cq.Workplane().add(s),OUT+name+".step")
