# CAD and design notes

Design record from CAD v1 (Dec 18, 2026): changes, range of motion, torque, stress and print notes. Units are mm, N, MPa.

**Changed since then**
- Parts are now printed in ABS (silver, azure accents). The stress and weight figures below assume PLA and have not been rerun for ABS.
- `KneeLinkage_V2` opens the wheel screw holes from 2.4 to 2.8 mm, so the shank notes about drilling them are done.
- `KneeLinkage_V3` is V2 plus three 6 mm wide, 5 mm deep slits in the wheel mount. The wheel screws are turned 30 degrees so one slit points straight at the knee, which makes the part the same for both legs. The wheel cable lies in whichever slit lines up with the hub's notch, which keeps it off the tyre.
- `Body_Chassis_v2` adds 1 mm recesses for the hip rings and side stripes.
- The top shell prints in two colours, with the logos, PLVR and the top ridge in azure.
- The hip limit used in firmware is +/-90 deg, tighter than the +/-150 deg below.

**Robot frame:** X forward, Y left, Z up, origin on the shared hip axis. Both legs use identical printed parts; the right leg is the left leg rotated 180 deg.

## 1. HipLinkage_V2 — exact changes, so you can repeat them in your own feature tree

All dimensions are in the part's own coordinates. The knee axis is at (100, 0). Angles are measured from the thigh axis (+X) toward +Y.

1. **Removed** the 4× Ø4.5 holes at 0°, 90°, 180° and 270° on the Ø38.5 circle.
2. **Added** 4× Ø4.5 through holes at **53°, 143°, 233° and 323°** on the same Ø38.5 circle.
   - The RS05's back holes sit 37° off the axis of its connector, so with this pattern the cable can point straight out of either edge of the thigh (90° or 270°).
   - The old pattern only allowed 37°, 127°, 217° or 307°.
3. **Cable notches ×2, centred at 90° and 270°:**
   - 18 mm wide.
   - Open at the cup rim (Z = 0) and running up to Z = 8, with R3 top corners.
   - Cut straight out through the 5 mm cup wall and the arm edge.
   - Sizing: the connector on the STEP sits 4.8–11.3 mm from the actuator's back face and is 16 mm wide. In the assembly that puts it at Z −1.3 to +5.2.
   - **Check this against your real cable boot before printing.** I could only size it from the STEP.
4. Dowel holes, cups, pockets, arm and the Ø4.5 hole size are all **unchanged**.

**Fit check in the CAD:**
- The actuator body and an envelope for the cable boot (16 mm out × 10 × 10 mm) clear V2 with 0 mm³ overlap in both clockings.
- The same envelope overlaps the original V1 thigh by 346 mm³. That's the problem you hit.

**How to clock each knee actuator:** the cable goes through the notch on the edge facing *away* from the shank (the upper/rear edge when standing).
- Left leg: the +Y notch.
- Right leg: the −Y notch.

That keeps the cable out of the wheel's path when the knee folds. The CAD sweep showed the wheel never reaches it from either side, but this side gives the most margin.

---

## 2. Leg assembly evaluation

### Things to check on the real hardware (the STEP files disagree with your part)
- **Dowels:** RobStride's STEP puts the dowels on a Ø19.0 circle. You've confirmed the real ones fit your Ø17.7 holes, so I treated that as an error in the STEP and ignored it.
- **Thigh knee holes:** they're Ø4.5, but the STEP shows the actuator's back holes as **M3** (Ø2.5 tap drill, 11.4 mm deep).
  - If yours really are M3, Ø3.4 holes would locate the actuator much better.
  - V2 keeps your Ø4.5 so nothing changes unless you want it to.
- **Shank wheel holes:** they're Ø2.4, but the DDSM315 hub is tapped **M2.5** (Ø2.1 tap drill). The screws won't pass through, so open them to Ø2.8. I didn't change the shank file.
- **DDSM315 cable:** it comes out of the hub centre and runs outward behind the hub face, inside the 5 mm gap under your shank boss. It clears in the CAD, but only just.
  - Don't let the boss pinch it.
  - A 1 mm groove along the cable path in the boss face would add margin.

### Range of motion (self-collision sweep in 5° steps, then 1° steps near the limit)
- **Knee:**
  - The wheel touches the thigh at **129°** from straight.
  - The shank would only reach the hip actuator past about 157°.
  - **Soft limit: ±122°.** That leaves about a 6 mm gap.
- **Hip:**
  - No collision with the body at any angle. I checked a full 360° in 30° steps at three crouch heights, for both legs.
  - The body's flanks sit 4 mm inboard of the shank's inner face, so the legs never touch the body.
  - The cables are what really limit the hip: set **±150° from standing** until the service loops are tied down.
- **Ride height** (wheel directly under the hip):
  - Hip axis 132 mm (deepest crouch) to 229 mm (straight leg) above the ground.
  - Nominal stance: 189 mm.
  - At the deepest crouch the body's underside is still 77 mm off the ground.

### Mass and torque budget
I estimated printed parts at a realistic fill (linkages 88 %, chassis 70 %, shell 95 %).

| | Mass | Centre of mass (X, height above ground) |
|---|---|---|
| As designed (battery 400 g, electronics and wiring 200 g) | **3.01 kg** | −9 mm, 132 mm |
| Plus future head, neck, Pi and camera (400 g) | **3.41 kg** | +4 mm, 148 mm |

The knees-back legs pull the centre of mass rearward. The forward-biased body and the future head pull it back over the hip, so the static hip torque stays small: about 0.1 Nm total now, 0.5 Nm total with a head.

**Static knee torque per leg** (RS05 is rated 1.8 Nm continuous, 6 Nm peak):

| Hip height | 3.0 kg | 3.4 kg |
|---|---|---|
| 224 mm (tall) | 0.23 Nm | 0.28 Nm |
| 189 mm (stance) | 0.63 Nm | 0.74 Nm |
| 159 mm | 0.79 Nm | 0.93 Nm |
| 132 mm (deepest crouch) | 0.89 Nm | 1.05 Nm (58 % of rated) |

There's plenty of peak torque left for landing and jumping.

**DDSM315:** 0.55 Nm rated / 1.1 Nm stall on a 39 mm-radius wheel. Holding a 10° lean needs only about 0.1 Nm per wheel.

### Fasteners for the legs
Thread depths come from RobStride's and Waveshare's STEP files. Those were wrong once already (the dowels), so **thread one screw in by hand before final assembly** and make sure the head seats before the screw bottoms out.
Rule of thumb: longest usable screw = clamped part thickness + washer + thread depth − 0.5 mm.

| Joint | Screw | Per leg | Washer | Clamped thickness | Thread used / available |
|---|---|---|---|---|---|
| Hip actuator output → thigh (hip cup) | M4 × 10 socket head, or M4 × 10 flanged button head | 6 | **None** | 7 mm boss | 3.0 / ~3.5 mm |
| Knee actuator back → thigh (knee cup) | M3 × 12 socket head | 4 | **M3 flat washer, 7 mm OD** (needed: your holes are Ø4.5) | 5 mm floor | 6.5 / 11.4 mm |
| Knee actuator output → shank | M4 × 10 socket head, or M4 × 10 flanged button head | 6 | **None** | 7 mm boss | 3.0 / ~3.5 mm |
| DDSM315 hub → shank (drill holes to Ø2.8 first) | M2.5 × 20 socket head | 3 | M2.5 flat washer | 15 mm boss | 4.5 / 6.0 mm |
| Hip actuator back → body or test stand | M3 × 28 or M3 × 30 socket head | 4 | M3 flat washer, 7 mm OD, sits inside the Ø7.5 counterbore | 20 mm | 7.5–9.5 / 11.4 mm |

**Totals:**
- Two legs on the robot: 24× M4 × 10, 8× M3 × 12, 6× M2.5 × 20, plus 8× M3 × 28–30 for the hips.
- One leg on the stand: 12× M4 × 10, 4× M3 × 12, 3× M2.5 × 20, 4× M3 × 28–30.

**Notes:**
- **Why no washers on the M4 rotor screws:** the rotor threads are only about 3.5 mm deep. A washer would cut engagement to about 2 mm. Going up to M4 × 12 would bottom out before clamping.
  - If you want more bearing area on the PLA, use **flanged button-head** M4 × 10s. The flange spreads the load without adding height.
- **If the actuator back holes turn out to be M4:** use M4 × 12 with M4 washers. You'd only need that if an M3 doesn't thread in by hand.
- **Torque:** go snug, then about a quarter turn. Don't crank them; PLA crushes and creeps.
- **Thread locker:** use a small drop of blue (medium) thread locker on the threads only. Keep it off the plastic.
- **Re-tighten** everything after the first few hours of running, because PLA relaxes.

---

## 3. Stress analysis (FEA, PLA)

**Method:**
- Linear elastic FEA: quadratic tetrahedra, about 220–300 k degrees of freedom, E = 3.0 GPa, ν = 0.33.
- I checked the solver against beam theory first: tip deflection matched within 0.1 %.
- Boundary conditions:
  - Each linkage is fixed at the rotor face and bolt holes.
  - The load comes in through the next part's bolt pattern and contact face as a rigid-body traction.
  - The forces come from a ground reaction at the tyre contact patch, with the leg posed.
- Load per wheel: 16.2 N static (3.3 kg robot).

**Load cases:**
- LC1: 3 g vertical at the deepest crouch.
- LC2: knee at its 6 Nm peak, deepest crouch.
- LC3a/b: 2 g vertical plus 1 g sideways at the tyre, in either direction.
- LC4: standing, 1 g (used for the creep check).
- LC5: wheel at stall torque plus 1 g.

**Results.** Each cell is von Mises max / max principal / stress across layers (σzz) / max deflection.

| Case | Thigh V2 | Shank (V1) |
|---|---|---|
| LC1 | 4.2 / 2.7 / 1.1 MPa / 0.12 mm | 7.4 / 8.9 / 3.8 MPa / 0.56 mm |
| LC2 | 6.2 / 4.0 / 1.6 / 0.17 | 11.1 / 13.3 / 5.7 / 0.84 |
| LC3a | 9.8 / 11.3 / 6.0 / 1.39 | 11.6 / 17.1 / 6.1 / 1.50 |
| LC3b | 10.6 / 15.8 / 6.5 / 1.50 | 3.8 / 3.8 / 2.0 / 0.33 |
| LC4 | 1.2 / 0.7 / 0.3 / 0.04 | 2.6 / 3.1 / 1.2 / 0.30 |
| LC5 | 3.5 / 3.8 / 1.8 / 0.23 | 5.1 / 7.4 / 2.6 / 0.72 |

**What this means:**
- **Weakest point (both linkages): the 5 mm floor of the actuator cup, just outside the Ø30 rotor boss.** It's worst under side loads, because the sideways force at the tyre bends that floor out of plane. The worst case is about 17 MPa max principal.
  - Printed PLA is roughly 40–50 MPa along layers and 15–25 MPa across layers, depending on your printer.
  - That gives safety factors of about **2.3–2.5 along layers and 2.5–3 across layers**, in a harsh side-impact case.
  - The worst spots sit at the edge of the clamped rotor face. My analysis treats that face as glued solid, which slightly overstates the stress there.
- **Cost of the notches:**
  - Compared with the original V1 under the same loads, the notches roughly double the local stress around the knee cup: 3.3 → 6.2 MPa (LC2) and 5.0 → 9.5 MPa (LC3b).
  - Stiffness drops 9–35 %.
  - The notch area still stays at or below the cup-floor hot spot above, so it isn't the weak link.
  - I also tried a fully arched notch top. It made no meaningful difference, so I kept the shorter flat-top notch, which leaves more material above it.
- **Creep:** stress while standing still is under 3 MPa everywhere. That's fine for PLA long-term.
- **Heat:** PLA softens around 55–60 °C, and the actuator housings bolt straight onto it. If the RS05 cases regularly run hotter than about 45 °C, reprint the four linkages in PETG, ASA or PA-CF. The geometry is the same.
- **Cheapest upgrade if you ever see cracking:** make the cup top floors 7 mm thick instead of 5 (+2 mm on both linkages). That roughly halves the governing stress.
- **Wobble:** each linkage flexes up to about 1.5 mm under the side-load case. At the wheel, add the actuator bearings and the bolted joints, so expect a few mm of wheel tilt under hard side hits. That's fine for a prototype.

---

## 4. Body

The style follows BD-1's general proportions: backward knees and a forward neck mount. The shell styling is original, not a copy of the droid.

**Overall size:**
- Body: 190 (long) × 110 (wide) × 117 (tall) mm, or 123 mm to the top of the spine. With the hip bosses it's 138 mm wide.
- Track width (wheel centre to wheel centre) is about 210 mm.
- Overall width is about 248 mm.

**Layout, front to back and bottom to top:**
- **Hip mounts:**
  - Ø46 × 14 mm hollow bosses, with a 5 mm reinforcing ring and ribs inside each flank.
  - The hip actuator's back face bolts on with 4× M3, counterbored from inside.
  - The actuators are clocked so the connector points rearward and 20° up, into an arc-shaped cable port behind each hip.
  - The same port takes the leg's service loop (knee actuator and DDSM cables).
- **Battery bay:**
  - Fits a pack up to 145 × 46 × 46 mm, which covers most 5S 2200–3000 mAh packs.
  - The tray has two slots for 20 mm velcro straps.
  - The pack slides out through the rear hatch.
- **Electronics plate** (2–5.5 mm above the hip axis), with three 50 × 70 perfboard bays:
  - Rear **power** bay: buck converter, PDB, fuse, regen clamp.
  - Centre **controller** bay: Teensy 4.1, SN65HVD230, MAX3485, BNO085. It sits on the centre of mass, which is the best spot for the IMU.
  - Front **low-profile** bay: the sloped nose and the neck-pad reinforcement sit above its front half. Keep parts there under about 5 mm tall in the middle and about 14 mm at the sides; the back half has more room.
  - The corner slots run diagonally, so they fit any board with mounting holes between 44 × 64 and 47 × 67 mm apart.
  - Cable notches at the sides (leg cables), rear (battery leads) and front (neck).
- **Future head/camera:**
  - A neck pad on the 45° nose: 4× M3 heat-set inserts on a 36 × 24 mm pattern, plus a 28 × 10 mm cable slot, wide enough for a CSI camera ribbon.
  - The Body_FutureMezzanine deck sits on 4× M3 × 20 standoffs above the controller and power bays. It has the Pi 5 hole pattern (58 × 49) and a camera ribbon slot.
  - A Pi 5 with its active cooler fits under the top shell.
- **E-stop:** IDEC YW, Ø22.4 mm hole in the spine, 46 mm behind the hip axis, with a round Ø46 mm seat. The roof is 4 mm thick there, with a Ø38 mm pocket underneath for the lock ring. The contact block hangs about 46 mm below the roof, which leaves about 9 mm above the power board, so nothing tall goes under it.
- **Rear:**
  - Battery hatch (2× M3).
  - 32 × 14 mm service port for Teensy USB, the CAN breakout and the balance lead.
- **Vents:** louvres on both flanks and the nose.

**Hardware:**

| Item | Where | Qty |
|---|---|---|
| M3 heat-set inserts (Ø4.0 hole) | plate 6, tray 4, shell lip 4, hatch 2, neck pad 4 | 20 |
| M3 × 28–30 socket head + M3 washer (7 mm OD) in each Ø7.5 counterbore | hip actuators → chassis | 8 |
| M3 × 8 countersunk | tray, shell, hatch (heads sit flush on the flanks so the shank clears) | 10 |
| M3 × 8 socket head | electronics plate | 6 |
| M3 × 20 F-F standoffs + 8× M3 × 6 | future mezzanine | 4 |
| M3 nylon standoffs, 6 mm | perfboards | 12 |

---

## 5. Single-leg test stand

1. Sit the stand on the desk so the upright's front face overhangs the edge by about 12 mm.
2. Clamp it down with two C-clamps on the raised rear pads.
3. Mount the hip actuator's back face on the boss, connector pointing **up** into the cable port. Use 4× M3 × 28–30 with washers, from behind.
4. Two zip-tie loops on the back of the upright give the cables strain relief.

**How it gives full rotation:**
- The leg swings in a plane entirely past the desk edge, so it can turn a full 360° and drop below desk level.
- I swept the hip through 360° in 15° steps, at knee angles of 0°, ±60° and ±122°. Nothing touched the stand or the desk. The closest the leg comes is 4 mm from the upright face.

**Using it:**
- **Keep the ~235 mm swing circle clear of people.**
- There are engraved ticks every 30° around the boss (long ticks at 0°, 90°, 180° and 270°) to help you set zero offsets in RobStride's software.
- Set the knee soft limits to ±122°.
- Continuous hip rotation is limited by the knee actuator's cable. There's no slip ring.
- The DDSM315 just rides along as weight, because it's on RS485, not RobStride's CAN bus.

**Printing:**
- Print with the base on the bed.
- The boss has a 45° wedge underneath, so it mostly supports itself. Its sides may want light supports.
- It's about 534 cm³ of material, so 4 walls and 15–20 % infill is plenty.

---

## 6. Print settings (PLA)

| Part | Orientation | Settings |
|---|---|---|
| Thigh V2, shank | Bottom face (Z = 0) down, tree supports inside the cups | 0.2 mm layers, 6 walls, 6 top/bottom layers, ≥50 % gyroid (100 % if you can spare the time) |
| Chassis | Open top up; supports under the two hip bosses only | 4 walls, 25 % gyroid |
| Top shell | Open side down, tree supports for the roof | 2.4 mm walls (solid) |
| Plate, tray, hatch, mezzanine | Flat | 3–4 walls, 20–30 % |

Every printed part is under 200 mm on its longest side. The largest are the chassis at 190 × 138 mm and the stand at 160 × 191 mm.

---

## 7. Electrical notes for the power system

- **5S is the maximum** because of the DDSM315's 12–24 V operating range. A full 5S pack is 21 V, which leaves only 3 V of headroom.
- When the RS05s back-drive they push current back onto the shared bus. **Set your regen/overvoltage clamp below 24 V** (about 22.5–23 V), or give the DDSMs their own protected branch.
- The RS05 is rated at 48 V. On 5S its top speed drops to roughly 18.5 / 48 of the 48 V figure. Torque is unaffected. That's fine for balancing, but slower for jumping.

## 8. Not done / open items

- Cable notch size is based on the STEP connector. Measure your real cable boot first.
- The neck and head aren't designed yet. Only the mounting pad and the space are reserved.
- No slip ring, so hip rotation is limited by the cables.
- The shank file is unchanged. See the hole note in section 2.
