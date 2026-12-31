# Changelog

## 2026-12-31

- Knee linkage V3: three slits in the wheel mount let the wheel cable leave
  through the linkage, so it no longer rubs the tyre. Same part on both legs.

## 2026-12-30

- Moved the e-stop hole 12 mm forward to fit the real button, and added a round
  seat with a 4 mm roof and a pocket for its lock ring.
- Updated the controller board layout with the board's printed labels and
  simpler power wiring.

## 2026-12-29

- Added print settings beside the STL files.
- Left leg and wheel tested under power, so both legs now work on the stand.
- Added `robot_test`, which runs both legs, both wheels, and the IMU from one
  Teensy. Tested in simulation only so far.

## 2026-12-28

- Swapped the leg IDs to match how the legs were built: the right leg is 1 and
  3, the left leg is 2 and 4. Earlier entries use the old labels.
  The right wheel is 1 and the left wheel is 2.
- Added `leg_wheel`, which runs a leg and its wheel together with one stop.
- First powered crouch and roll on the right leg, with a clip in the README.
- Right leg moved under power with its wheel fitted. The knee's torque reading
  was within about 5% of the value expected from the leg's weight.

## 2026-12-26

- Added `direction_test`, which finds every motor on the bus and shows which
  way it counts.
- Leg sketches now run either leg. Right-leg directions were checked by hand;
  powered moves on the right leg are not tested yet.
- Fixed the crouch move so the knee bends backward on both legs.
- `wheel_test` has a `d` command that checks the RS485 wiring.
- Both wheel motors running on the bench, one at a time. `wheel_test` can now
  set a motor's ID.

## 2026-12-25

- First public version: firmware, tools, balance simulation, CAD, and notes.
- Corrected the RXD/TXD wiring note in `wheel_test`.

## Before this repository

- Dec 23: two-colour top shell, chassis v2, wheel test program, balance
  simulation, and leg moves with the IMU running.
- Dec 22: left hip and knee tested on the desk stand.
- Dec 18: CAD v1 with hip linkage V2, body, and test stand.
