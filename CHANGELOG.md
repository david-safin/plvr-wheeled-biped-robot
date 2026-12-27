# Changelog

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
