# Wiring

All Teensy signals are 3.3 V. Never connect the motor supply to the Teensy or its 3.3 V rail. All grounds are joined.

| Teensy 4.1 | Goes to | State |
|---|---|---|
| 3.3V, GND | SN65HVD230, IMU | Working |
| 22 | SN65HVD230 CTX | Working |
| 23 | SN65HVD230 CRX | Working |
| 18 / 19 | IMU SDA / SCL (address 0x4B) | Working |
| 2 / 3 | IMU INT / RST | Working |
| 1 / 0 / 4 | Right wheel MAX3485 RXD / TXD / EN | Working |
| 8 / 7 / 5 | Left wheel MAX3485 RXD / TXD / EN | Not tested on these pins |

The hole-by-hole perfboard layout is in
[Controller_Board_Layout.pdf](Controller_Board_Layout.pdf). It has not been built yet.

## CAN bus

- On the actuator cable, thin red is CAN_H and thin black is CAN_L.
- The SN65HVD230 board already has a resistor of about 120 ohm across the bus (119 measured).

| Joint | CAN ID | Direction sign |
|---|---|---|
| Right hip | 1 | -1 |
| Right knee | 3 | +1 |
| Left hip | 2 | -1 |
| Left knee | 4 | +1 |

Positive is counterclockwise, seen from that leg's own outer side. The legs are
mirror images, so the same angle swings the left leg backward and the right leg
forward. The actuators here shipped on ID 127, so set IDs one motor at a time.

## Wheels

| Wheel | Motor ID | Forward |
|---|---|---|
| Right | 1 | Negative rpm |
| Left | 2 | Positive rpm |

Positive rpm turns the tyre counterclockwise, seen from its outer face (checked on
both motors). The reported angle counts down as the wheel turns that way. Each
wheel has its own RS485 board.
