# PLVR: Two-Wheeled Biped Robot

A 3 kg wheel-legged biped with backward-bending knees, designed and built from
scratch: printed linkages and body, four quasi-direct-drive leg actuators, two
direct-drive wheels, and a Teensy 4.1 running the control loop at 200 Hz.

The emphasis is testing one layer at a time: each actuator, joint, sensor, and
bus is proven on a single-leg desk stand, and the balance controller is
stress-tested in simulation, before any of it has to work together.

![PLVR render](assets/plvr.png)

*CAD render. The robot is not fully assembled yet.*

![The right leg crouching and rolling its wheel on the test stand](assets/leg_demo.webp)

*The right leg on the test stand: crouch, roll the wheel at 30 rpm, stand back up.*

**Project status:** In progress (December 2026). The IMU and both legs with
their wheels run on the bench, one leg at a time. Running everything from one
Teensy is next. PLVR has not balanced yet.

## Results at a Glance

| Test | Where | Result |
|---|---|---|
| Knee motion, no wheel fitted | Test stand | Reached ±120° |
| Leg and wheel together, one Teensy | Test stand | Crouched to 45°, rolled at 30 rpm, stood up |
| Knee torque reading, leg held still | Test stand | Within about 5% of the value from the leg's weight |
| IMU rate while the leg moves | Test stand | 198–200 Hz, longest gap 9–13 ms |
| Wheel at 30 rpm, no load | Bench | Held 30–31 rpm, 605 of 605 replies at 200 Hz |
| IMU noise at rest | Bench | Roll 0.12°, pitch 0.09° |
| Recovery from a starting tilt | Simulation | 34° |
| Recovery from a push | Simulation | 1.01 m/s kick |
| Wheel torque at 0.9 m/s | Simulation | 0.14 Nm peak per wheel (0.55 Nm rated) |

Simulation rows are for the nominal stance, with the hip 189 mm above ground.

## Control Loop

This is the target design. The CAN and IMU paths run on hardware today; the
balance controller exists only in simulation.

```mermaid
flowchart LR
    A["BNO085 IMU<br/>tilt + tilt rate, 200 Hz"] --> B["Teensy 4.1<br/>delay-aware LQR"]
    C["Wheel speed + position"] --> B
    B -->|"RS485, current command"| D["2x DDSM315<br/>wheels"]
    D --> C
    E["Stance height"] --> F["Leg kinematics<br/>wheel stays under hip"]
    F -->|"CAN, position command"| G["4x EduLite 05<br/>hips + knees"]
```

## Hardware

| Part | Qty | Role | State |
|---|---:|---|---|
| RobStride EduLite 05 | 4 | Hips and knees, CAN at 1 Mbit/s | Both legs running, one at a time |
| Waveshare DDSM315 | 2 | Wheels, RS485 at 115200 baud | Both tested one at a time |
| Teensy 4.1 | 1 | Controller | Running |
| SN65HVD230 | 1 | CAN transceiver | Running |
| MAX3485 | 2 | RS485 transceivers, one per wheel | First one running |
| GY-BNO08X (BNO085) | 1 | IMU | Running |
| 5S LiPo | 1 | Battery | Planned |

Pins, CAN IDs, and joint directions are in [WIRING.md](WIRING.md).

## Key Engineering Work

- Re-clocked the knee actuator mount and notched the hip linkage for the
  actuator cable, which hit the original part. The CAD fit check went from
  346 mm³ of overlap to zero.
- Swept both joints for collisions to set the knee's ±122° limit, and compared
  every load case in FEA. The weakest point is the 5 mm floor of the actuator
  cup under side loads, not the new cable notch.
- Wrote drivers for the actuators' CAN protocol, first through a USB adapter
  and then on the Teensy, with motion limits and automatic stops for lost
  communication, large tracking error, and high temperature.
- Fixed an IMU that answered on I2C but never started: the library leaks its
  only connection slot on a failed start, so every retry failed too. The
  firmware now frees it before trying again.
- Redesigned the balance controller around delay. The first version fell at
  20 ms of total delay; the current one accounts for its last three commands
  and still recovers from large pushes at 40 ms in the nominal stance.

## What The Simulation Showed

- Push recovery is limited mainly by the wheels' top speed, not their torque.
- Delay matters more than model accuracy. Changing the mass, centre of mass,
  or wheel torque by 20–30% costs little, while 80 ms of delay makes the robot
  fall on its own.
- The body must lean about 6° forward to balance in the nominal stance, and
  about 15° in the deepest crouch, because the legs pull the centre of mass
  back.

## Repository Structure

```text
firmware/               Teensy 4.1 sketches
  direction_test/       Finds motors and shows which way they count, motors off
  leg_read/             Reads the joints, motors off
  leg_move/             Slow, limited leg moves
  imu_read/             IMU check
  leg_imu/              Leg moves while reading the IMU
  wheel_test/           One wheel motor, off the ground
  leg_wheel/            One leg and its wheel together
  robot_test/           Both legs, both wheels, and the IMU together
simulation/             Balance simulation and LQR controller
tools/                  Python tools for the RobStride USB-CAN adapter
cad/print/              STL files, sorted by filament colour
cad/step/               STEP files for editing
cad/source/             CadQuery scripts that generate the parts
assets/                 Renders
WIRING.md               Pins, CAN IDs, joint directions
CAD_NOTES.md            Design record: motion range, torque, stress, printing
CHANGELOG.md            What changed and when
```

## Running It

```bash
pip install numpy scipy pyserial

# Balance simulation, full report at three heights
python simulation/balance_sim.py

# Same, with the planned head and camera
python simulation/balance_sim.py --head

# Find and read an actuator through the USB-CAN adapter (does not move it)
python tools/robstride_probe.py
```

For the firmware, open a sketch in the Arduino IDE with Teensy support
installed. The IMU sketches also need *SparkFun BNO08x Cortex Based IMU* from
the Library Manager. Serial commands are listed at the top of each sketch.

To rebuild the parts, see [cad/source/README.md](cad/source/README.md).

**Safety:** the leg goes limp and drops whenever it stops, so stay clear of its
swing. Zero is set by hand on each run, with the leg hanging straight down.
Keep the wheel off the ground for `wheel_test`.

## Limitations

- The balance results come from a simplified model: a rigid body with the legs
  held still, on flat ground, with an assumed tyre grip.
- The wheel has only been tested unloaded, off the ground. The simulation does
  not include wheel friction yet, which the bench test shows is significant.
- The leg sketches run one leg at a time, chosen by `RIGHT_LEG` at the top.
- The actuators' torque readings have not been checked against a known load.
- Stress figures assume PLA. The current parts are printed in ABS.

## Third-Party Models

The RobStride and Waveshare CAD models are not included.
[cad/source/README.md](cad/source/README.md) lists the ones needed to rebuild
the parts.

## Author

David Safin
