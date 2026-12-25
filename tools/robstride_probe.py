#!/usr/bin/env python3
"""
robstride_probe.py - first-contact test for a RobStride EduLite 05 through the
official RobStride USB-CAN adapter (CH340, "AT" serial framing, 921600 baud).

Steps (default run does NOT move the motor):
  1. find the adapter's serial port
  2. send AT+AT to the adapter and show any reply
  3. scan CAN IDs 0..127 with "get device ID" (type 0) and list who answers
  4. for each motor found: read VBUS (supply voltage seen by the actuator) and
     mechPos (output angle) - turn the output by hand and the angle changes

Optional:  --spin   slow velocity test (bare actuator recommended, see README notes)

Usage examples (macOS):
  python robstride_probe.py                      # auto-detect port, scan, read
  python robstride_probe.py --port /dev/cu.wchusbserial110
  python robstride_probe.py --id 1 --watch       # stream mechPos while you turn it
  python robstride_probe.py --id 1 --spin        # 1 rad/s for 2 s, 1 A current limit

Protocol notes (RobStride EduLite 05 manual, private protocol):
  29-bit extended ID: bits 28-24 = comm type, bits 23-8 = data area 2
  (host ID in bits 15-8), bits 7-0 = target motor CAN ID. CAN bus 1 Mbit/s.
  Adapter frame on the serial link:
      'A' 'T' | (ext_id << 3 | 0x04) as 4 bytes big-endian | DLC | data | '\\r' '\\n'
"""
import argparse, struct, sys, time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial missing:  pip install pyserial")

BAUD = 921600
HOST_ID = 0xFD          # host/master ID used in RobStride's own examples

# communication types
T_GET_ID, T_CTRL, T_FEEDBACK, T_ENABLE, T_STOP = 0, 1, 2, 3, 4
T_SET_ZERO, T_SET_CANID, T_READ, T_WRITE, T_FAULT, T_SAVE = 6, 7, 17, 18, 21, 22

# parameter indices (EduLite 05 manual, 0x70xx table)
P_RUN_MODE, P_IQ_REF, P_SPD_REF, P_LIMIT_TORQUE = 0x7005, 0x7006, 0x700A, 0x700B
P_LOC_REF, P_LIMIT_SPD, P_LIMIT_CUR = 0x7016, 0x7017, 0x7018
P_MECH_POS, P_IQF, P_MECH_VEL, P_VBUS = 0x7019, 0x701A, 0x701B, 0x701C

TYPE_NAMES = {0: "get_id", 1: "ctrl", 2: "feedback", 3: "enable", 4: "stop", 6: "set_zero",
              7: "set_canid", 17: "read", 18: "write", 21: "fault", 22: "save",
              23: "baud", 24: "report", 25: "protocol", 26: "version"}


# ---------------------------------------------------------------- framing
def make_ext_id(comm_type, data2, target):
    return ((comm_type & 0x1F) << 24) | ((data2 & 0xFFFF) << 8) | (target & 0xFF)


def encode_frame(ext_id, data=b"\x00" * 8):
    data = bytes(data)
    return b"AT" + struct.pack(">I", (ext_id << 3) | 0x04) + bytes([len(data)]) + data + b"\r\n"


def split_ext_id(ext_id):
    return (ext_id >> 24) & 0x1F, (ext_id >> 8) & 0xFFFF, ext_id & 0xFF


class FrameParser:
    """Pulls AT frames (and stray ASCII lines such as 'OK') out of the byte stream."""
    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        self.buf += chunk
        frames, texts = [], []
        while True:
            i = self.buf.find(b"AT")
            if i < 0:
                # keep the last byte in case it is the 'A' of a split header
                if len(self.buf) > 1:
                    t = bytes(self.buf[:-1]).strip()
                    if t: texts.append(t)
                    del self.buf[:-1]
                break
            if i > 0:
                t = bytes(self.buf[:i]).strip()
                if t: texts.append(t)
                del self.buf[:i]
            if len(self.buf) < 7:
                break
            if self.buf[2:3] == b"+":           # ASCII "AT+..." echo/response
                j = self.buf.find(b"\r\n")
                if j < 0: break
                texts.append(bytes(self.buf[:j])); del self.buf[:j + 2]; continue
            dlc = self.buf[6]
            if dlc > 8:                          # not a real frame header - skip one byte
                del self.buf[:1]; continue
            end = 7 + dlc + 2
            if len(self.buf) < end:
                break
            if self.buf[end - 2:end] != b"\r\n":
                del self.buf[:1]; continue
            raw_id = struct.unpack(">I", bytes(self.buf[2:6]))[0]
            frames.append((raw_id >> 3, bytes(self.buf[7:7 + dlc])))
            del self.buf[:end]
        return frames, texts


# ---------------------------------------------------------------- link
class Link:
    def __init__(self, port, verbose=False):
        self.ser = serial.Serial(port, BAUD, timeout=0.01)
        self.p = FrameParser()
        self.verbose = verbose
        time.sleep(0.1)
        self.ser.reset_input_buffer()

    def send(self, comm_type, data2, target, data=b"\x00" * 8):
        f = encode_frame(make_ext_id(comm_type, data2, target), data)
        if self.verbose: print("  TX", f.hex(" "))
        self.ser.write(f)

    def read(self, duration):
        t_end = time.time() + duration
        frames, texts = [], []
        while time.time() < t_end:
            chunk = self.ser.read(256)
            if chunk:
                if self.verbose: print("  RX", chunk.hex(" "))
                fr, tx = self.p.feed(chunk)
                frames += fr; texts += tx
        return frames, texts

    def close(self):
        self.ser.close()


def describe(ext_id, data):
    t, d2, tgt = split_ext_id(ext_id)
    return f"type={t:2d}({TYPE_NAMES.get(t, '?')}) data2=0x{d2:04X} target=0x{tgt:02X} data={data.hex(' ')}"


# ---------------------------------------------------------------- helpers
def u16_to_float(x, lo, hi):
    return lo + (hi - lo) * x / 65535.0


def decode_feedback(ext_id, data):
    """type 2: bytes 0-1 angle (-4pi..4pi), 2-3 speed, 4-5 torque, 6-7 temp x10 (big-endian)."""
    t, d2, _ = split_ext_id(ext_id)
    motor_id = d2 & 0xFF
    mode = (d2 >> 14) & 0x03
    fault_bits = (d2 >> 8) & 0x3F
    a, v, tq, temp = struct.unpack(">HHHH", data[:8])
    return dict(id=motor_id, mode={0: "reset", 1: "cal", 2: "run"}.get(mode, mode), faults=fault_bits,
                angle=u16_to_float(a, -4 * 3.14159265, 4 * 3.14159265),
                speed=u16_to_float(v, -50, 50),   # manual text says +-50 rad/s
                torque=u16_to_float(tq, -6, 6), temp=temp / 10.0)


def read_param(link, motor, index, fmt="<f", timeout=0.3):
    link.send(T_READ, HOST_ID, motor, struct.pack("<HH", index, 0) + b"\x00" * 4)
    t_end = time.time() + timeout
    while time.time() < t_end:
        frames, _ = link.read(0.02)
        for ext_id, data in frames:
            t, d2, _ = split_ext_id(ext_id)
            if t == T_READ and len(data) == 8 and struct.unpack("<H", data[:2])[0] == index:
                return struct.unpack(fmt, data[4:4 + struct.calcsize(fmt)])[0]
    return None


def write_param(link, motor, index, value, fmt="<f"):
    payload = struct.pack(fmt, value)
    payload = payload + b"\x00" * (4 - len(payload))
    link.send(T_WRITE, HOST_ID, motor, struct.pack("<HH", index, 0) + payload)
    return link.read(0.05)[0]


def find_port():
    ports = list(list_ports.comports())
    wch = [p for p in ports if p.vid == 0x1A86 or "wchusbserial" in p.device]   # WCH (CH340 family)
    wch.sort(key=lambda p: "wchusbserial" not in p.device)   # prefer WCH's own driver over Apple's
    return (wch[0].device if wch else None), ports


# ---------------------------------------------------------------- main steps
def scan(link, ids):
    found = {}
    for mid in ids:
        link.send(T_GET_ID, HOST_ID, mid)
        frames, texts = link.read(0.015)
        for ext_id, data in frames:
            t, d2, tgt = split_ext_id(ext_id)
            print("   reply:", describe(ext_id, data))
            if t == T_GET_ID:
                responder = d2 & 0xFF          # motor puts its own ID in data area 2
                found[responder] = data.hex()
            elif t in (T_FEEDBACK, T_FAULT):
                found[d2 & 0xFF] = "(feedback frame)"
    frames, _ = link.read(0.2)                  # stragglers
    for ext_id, data in frames:
        print("   late reply:", describe(ext_id, data))
        t, d2, _ = split_ext_id(ext_id)
        if t == T_GET_ID: found[d2 & 0xFF] = data.hex()
    return found


def diag(port):
    def show(label, data):
        txt = "".join(chr(b) if 32 <= b < 127 else "." for b in data)
        print(f"   {label}: {len(data)} bytes  hex[{data[:48].hex(' ')}]  ascii[{txt[:48]}]")
    print(f"\n[diag 1] Does the adapter answer at all? AT+AT at several serial speeds on {port}")
    for baud in (921600, 115200, 460800, 1000000, 2000000):
        try:
            s = serial.Serial(port, baud, timeout=0.05); time.sleep(0.1); s.reset_input_buffer()
            s.write(b"AT+AT\r\n"); t_end = time.time() + 0.5; got = b""
            while time.time() < t_end: got += s.read(256)
            show(f"{baud:>8} baud", got); s.close()
        except Exception as e:
            print(f"   {baud:>8} baud: could not open ({e})")
    print("\n[diag 2] Listening 2 s for any unsolicited traffic at 921600...")
    s = serial.Serial(port, BAUD, timeout=0.05); time.sleep(0.1); s.reset_input_buffer()
    t_end = time.time() + 2; got = b""
    while time.time() < t_end: got += s.read(256)
    show("passive", got)
    print("\n[diag 3] Transmitting 'get device ID' to every ID for 20 s.")
    print("   NOW measure DC volts at the adapter terminals: CAN_H->GND and CAN_L->GND.")
    print("   Compare with the readings you get after this ends (bus idle).")
    t_end = time.time() + 20; got = b""; n = 0
    while time.time() < t_end:
        for mid in range(0, 128):
            s.write(encode_frame(make_ext_id(T_GET_ID, HOST_ID, mid))); n += 1
            got += s.read(256)
    show(f"sent {n} frames, received", got)
    fr, tx = FrameParser().feed(got)
    for ext_id, data in fr[:10]: print("   frame:", describe(ext_id, data))
    s.close()
    print("\n   Idle now - measure CAN_H->GND and CAN_L->GND again.")


def find_motors(link):
    """Quiet scan. Returns the set of (can_id, uid_hex) that answered."""
    seen, frames = set(), []
    link.read(0.05)
    for mid in range(0, 128):
        link.send(T_GET_ID, HOST_ID, mid)
        frames += link.read(0.015)[0]
    frames += link.read(0.2)[0]
    for ext_id, data in frames:
        t, d2, _ = split_ext_id(ext_id)
        if t == T_GET_ID and len(data) == 8: seen.add((d2 & 0xFF, data.hex()))
    return seen


def set_id(link, new):
    print("\n[set-id] Looking for motors...")
    seen = find_motors(link)
    for mid, uid in sorted(seen): print(f"   found ID {mid} (UID {uid})")
    if not seen: sys.exit("   No motor answered. Nothing was changed.")
    if len(seen) > 1: sys.exit("   More than one motor answered. Connect only one. Nothing was changed.")
    old, uid = next(iter(seen))
    if old == new:
        print(f"   Already on ID {new}. Nothing to change."); return
    if input(f"   Change this motor from ID {old} to ID {new}? Type y and press Enter: ").strip().lower() != "y":
        print("   Cancelled. Nothing was changed."); return
    link.send(T_STOP, HOST_ID, old); link.read(0.1)
    link.send(T_SET_CANID, (new << 8) | HOST_ID, old); link.read(0.3)   # bits 23-16 = new ID
    after = find_motors(link)
    if after != {(new, uid)}:
        sys.exit(f"   Change not confirmed. Motors answering now: {sorted(after) or 'none'}")
    link.send(T_SAVE, HOST_ID, new, bytes(range(1, 9))); link.read(0.5)
    print(f"   Done: same motor (UID {uid}) now answers on ID {new}. Save command sent.")
    print("   Turn the power supply off and on, then run the script with no options to confirm it kept the ID.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. /dev/cu.wchusbserial110 or COM5")
    ap.add_argument("--id", type=int, help="skip the scan and talk to this motor ID")
    ap.add_argument("--watch", action="store_true", help="stream mechPos/VBUS for 20 s")
    ap.add_argument("--spin", action="store_true", help="velocity test: 1 rad/s for 2 s at 1 A limit")
    ap.add_argument("--speed", type=float, default=1.0, help="spin speed rad/s (default 1.0)")
    ap.add_argument("--current", type=float, default=1.0, help="spin current limit A (default 1.0)")
    ap.add_argument("-v", "--verbose", action="store_true", help="print raw TX/RX bytes")
    ap.add_argument("--set-id", type=int, metavar="NEW", help="give the ONE connected motor a new CAN ID (1-127), no motion")
    ap.add_argument("--diag", action="store_true", help="link diagnostics: baud sweep + 20 s transmit test for a multimeter check")
    args = ap.parse_args()

    port = args.port
    if not port:
        port, ports = find_port()
        print("Serial ports seen:")
        for p in ports:
            print(f"   {p.device:32s} vid={p.vid and hex(p.vid)} pid={p.pid and hex(p.pid)} {p.description}")
        if not port:
            sys.exit("\nNo WCH/CH340 port found. On macOS install the WCH CH34x driver, approve it in "
                     "System Settings > Privacy & Security, replug the adapter, and look for /dev/cu.wchusbserial*.")
    if args.set_id is not None and not 1 <= args.set_id <= 127:
        sys.exit("--set-id must be between 1 and 127")
    if args.diag:
        diag(port); return
    print(f"\nUsing {port} @ {BAUD} baud")
    link = Link(port, args.verbose)
    try:
        if args.set_id is not None:
            set_id(link, args.set_id); return
        print("\n[1] AT+AT to adapter")
        link.ser.write(b"AT+AT\r\n")
        frames, texts = link.read(0.5)
        print("   adapter replied:", [t.decode(errors="replace") for t in texts] or "(nothing - not necessarily a problem)")
        for ext_id, data in frames: print("   bus frame:", describe(ext_id, data))

        if args.id is None:
            print("\n[2] Scanning motor IDs 0-127 (factory default is 1)...")
            found = scan(link, range(0, 128))
            if not found:
                print("\n   No replies. Check, in this order:"
                      "\n   - swap the two thin wires at the adapter's CAN_H / CAN_L terminals and rerun (harmless)"
                      "\n   - actuator powered (PSU shows ~10-18 mA standby)"
                      "\n   - adapter DIP1 OFF (DIP1 ON = boot mode), DIP2 ON (120 ohm)"
                      "\n   - run again with -v to see whether the adapter sends anything back at all")
                return
            print("\n   Motors found:", ", ".join(f"ID {k} (UID {v})" for k, v in found.items()))
            ids = sorted(found)
        else:
            ids = [args.id]

        for mid in ids:
            print(f"\n[3] Motor {mid}: reading parameters (no motion)")
            vbus = read_param(link, mid, P_VBUS)
            pos = read_param(link, mid, P_MECH_POS)
            mode = read_param(link, mid, P_RUN_MODE, "<B")
            print(f"   VBUS     = {vbus if vbus is None else round(vbus, 2)} V   (should match your PSU, ~20 V)")
            print(f"   mechPos  = {pos if pos is None else round(pos, 4)} rad (turn the output by hand and rerun / use --watch)")
            print(f"   run_mode = {mode}")

        if args.watch:
            mid = ids[0]
            print(f"\n[watch] motor {mid}: turn the output by hand. Ctrl-C to stop.")
            t_end = time.time() + 20
            while time.time() < t_end:
                pos = read_param(link, mid, P_MECH_POS); vel = read_param(link, mid, P_MECH_VEL)
                print(f"   pos {pos if pos is None else f'{pos:+8.4f}'} rad   vel {vel if vel is None else f'{vel:+7.3f}'} rad/s", end="\r")
                time.sleep(0.1)
            print()

        if args.spin:
            mid = ids[0]
            print(f"\n[spin] motor {mid}: velocity mode, {args.speed} rad/s for 2 s, current limit {args.current} A")
            input("   Output must be free to turn and clear of hands/cables. Press Enter to start, Ctrl-C to abort...")
            link.send(T_STOP, HOST_ID, mid); link.read(0.05)                       # make sure it's idle
            write_param(link, mid, P_RUN_MODE, 2, "<B")                           # 2 = velocity mode
            link.send(T_ENABLE, HOST_ID, mid)
            for ext_id, data in link.read(0.1)[0]:
                if split_ext_id(ext_id)[0] == T_FEEDBACK: print("   enabled:", decode_feedback(ext_id, data))
            write_param(link, mid, P_LIMIT_CUR, args.current)
            write_param(link, mid, P_SPD_REF, args.speed)
            t_end = time.time() + 2.0
            try:
                while time.time() < t_end:
                    for ext_id, data in write_param(link, mid, P_SPD_REF, args.speed):
                        if split_ext_id(ext_id)[0] == T_FEEDBACK:
                            fb = decode_feedback(ext_id, data)
                            print(f"   angle {fb['angle']:+7.3f} rad  speed {fb['speed']:+6.2f} rad/s  "
                                  f"torque {fb['torque']:+5.2f} Nm  temp {fb['temp']:.1f} C  faults 0x{fb['faults']:02X}", end="\r")
                    time.sleep(0.05)
            finally:
                write_param(link, mid, P_SPD_REF, 0.0)
                time.sleep(0.3)
                link.send(T_STOP, HOST_ID, mid); link.read(0.05)
                print("\n   stopped.")
    except KeyboardInterrupt:
        for mid in ([args.id] if args.id is not None else []):
            link.send(T_STOP, HOST_ID, mid)
        print("\naborted (stop sent).")
    finally:
        link.close()


if __name__ == "__main__":
    main()
