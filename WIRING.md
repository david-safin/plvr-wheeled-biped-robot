# Wiring

All Teensy signals are 3.3 V. Never connect the motor supply to the Teensy or its 3.3 V rail. All grounds are joined.

| Teensy 4.1 | Goes to | State |
|---|---|---|
| 3.3V, GND | SN65HVD230, IMU | Working |
| 22 | SN65HVD230 CTX | Working |
| 23 | SN65HVD230 CRX | Working |
| 18 / 19 | IMU SDA / SCL (address 0x4B) | Working |
| 2 / 3 | IMU INT / RST | Working |
| 1 / 0 / 4 | MAX3485 DI (leg 4) / RO (leg 1) / EN | Planned, not tested. Check RXD/TXD labels with a meter |

## CAN bus

- On the actuator cable, thin red is CAN_H and thin black is CAN_L.
- The SN65HVD230 board already has a resistor of about 120 ohm across the bus (119 measured).

| Joint | CAN ID | Direction sign |
|---|---|---|
| Left hip | 1 | -1 |
| Left knee | 3 | +1 |
| Right hip | 2 | Planned, check by hand |
| Right knee | 4 | Planned, check by hand |

Positive is counterclockwise, seen from the outer side of the left leg. The actuators here shipped on ID 127, so set IDs one motor at a time.
