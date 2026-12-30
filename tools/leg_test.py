#!/usr/bin/env python3
"""
leg_test.py - slow, limited motion tests for the leg with IDs 1 and 3 on the desk stand.
Keep it in the same folder as robstride_probe.py.

  python leg_test.py link             5 s communication check, motors off
  python leg_test.py check            live joint angles, motors off
  python leg_test.py knee             knee 0 -> +10 -> -10 -> 0 deg
  python leg_test.py hip              same for the hip
  python leg_test.py both             crouch and stand: wheel stays under the hip
  add  --range 30   how far to move, degrees      (default 10)
  add  --speed 20   peak speed, degrees/second    (default 15, max 60)

Angles: 0 = leg hanging straight down. Positive = counterclockwise, seen from the
leg side of the stand. The knee angle is relative to the thigh.
Every run asks you to let the leg hang, and uses that as zero.
Ctrl-C cuts both motors: the leg goes limp and drops.
"""
import argparse, math, struct, sys, time
import robstride_probe as rp

P_LOC_REF, P_TIMEOUT = 0x7016, 0x7028
L1, L2 = 100.0, 90.0                       # hip-knee, knee-wheel (mm)
MAX_TEMP, MAX_LAG, SILENCE = 60.0, 15.0, 0.25   # deg C, deg, s
PERIOD = 0.02                              # control period, s
OVERSHOOT = 5.0                            # deg past the limit before cutting power


class Joint:
    def __init__(self, name, mid, sign, limit, torque, amps):
        self.name, self.id, self.sign, self.limit = name, mid, sign, limit
        self.torque, self.amps = torque, amps
        self.zero = self.pos = None
        self.seen = 0.0
        self.tq = self.temp = 0.0
        self.mode, self.faults = None, 0
    def deg(self): return self.sign * math.degrees(self.pos - self.zero)
    def raw(self, deg): return self.zero + self.sign * math.radians(deg)


class Abort(Exception): pass


def joints():
    return [Joint("hip", 1, -1, 90.0, 2.0, 3.0), Joint("knee", 3, +1, 122.0, 1.2, 2.0)]


def handle(js, frames):
    for ext_id, data in frames:
        t, d2, _ = rp.split_ext_id(ext_id)
        for j in js:
            if j.id != (d2 & 0xFF) or len(data) != 8: continue
            if t == rp.T_READ and struct.unpack("<H", data[:2])[0] == rp.P_MECH_POS:
                j.pos = struct.unpack("<f", data[4:])[0]; j.seen = time.monotonic()
            elif t == rp.T_FEEDBACK:
                f = rp.decode_feedback(ext_id, data)
                j.mode, j.faults, j.tq, j.temp = f["mode"], f["faults"], f["torque"], f["temp"]
            elif t == rp.T_FAULT:
                j.faults |= 0x100


def pump(link, js, until):
    """Read frames until the given monotonic time."""
    while True:
        chunk = link.ser.read(link.ser.in_waiting or 1)
        if chunk: handle(js, link.p.feed(chunk)[0])
        if time.monotonic() >= until: return


def ask(link, j, index):
    link.send(rp.T_READ, rp.HOST_ID, j.id, struct.pack("<HH", index, 0) + bytes(4))


def put(link, j, index, value, fmt="<f"):
    link.send(rp.T_WRITE, rp.HOST_ID, j.id,
              struct.pack("<HH", index, 0) + struct.pack(fmt, value).ljust(4, b"\0"))


def put_checked(link, j, index, value, fmt="<f"):
    for _ in range(3):
        rp.write_param(link, j.id, index, value, fmt)
        got = rp.read_param(link, j.id, index, fmt)
        if got is not None and abs(got - value) < 1e-3: return
    raise Abort(f"{j.name}: setting 0x{index:04X} did not stick (wanted {value}, read {got})")


def stop_all(link, js):
    for _ in range(3):
        for j in js: link.send(rp.T_STOP, rp.HOST_ID, j.id)
        time.sleep(0.01)
    try: link.ser.flush()
    except Exception: pass


def refresh(link, js, seconds=0.3):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for j in js: ask(link, j, rp.P_MECH_POS)
        pump(link, js, time.monotonic() + PERIOD)
    for j in js:
        if time.monotonic() - j.seen > SILENCE:
            raise Abort(f"{j.name} (ID {j.id}) is not answering")


def link_test(link, js, seconds=5.0):
    """Same traffic as a real move, motors off. Reports how reliably each motor answers."""
    n = 0; got = {j.name: 0 for j in js}; gap = {j.name: 0.0 for j in js}
    refresh(link, js, 0.1)
    last = {j.name: j.seen for j in js}; end = time.monotonic() + seconds; nxt = time.monotonic()
    def tally():
        for j in js:
            if j.seen != last[j.name]:
                gap[j.name] = max(gap[j.name], j.seen - last[j.name]); last[j.name] = j.seen; got[j.name] += 1
    while time.monotonic() < end:
        n += 1
        for j in js:
            put(link, j, rp.P_LIMIT_SPD, 0.3); ask(link, j, rp.P_MECH_POS)
            pump(link, js, time.monotonic() + 0.004); tally()
        nxt = max(nxt + PERIOD, time.monotonic() + 0.005); pump(link, js, nxt); tally()
    now = time.monotonic(); ok = True
    for j in js:
        g = max(gap[j.name], now - last[j.name]); good = got[j.name] > 0.95 * n and g < 0.1; ok &= good
        print(f"   {j.name}: answered {got[j.name]} of {n}, longest gap {g * 1000:.0f} ms   {'OK' if good else 'PROBLEM'}")
    print("   Link is good." if ok else "   Link is unreliable. Don't run a motion test yet.")


def set_zero(link, js):
    input("\nLet the leg hang straight down with the knee straight, hold it still, then press Enter...")
    refresh(link, js)
    first = [j.pos for j in js]
    refresh(link, js, 0.5)
    if any(abs(j.pos - p) > math.radians(1) for j, p in zip(js, first)):
        raise Abort("the leg was still moving while setting zero")
    for j in js: j.zero = j.pos
    print("   Zero set.")


def enable(link, js, j, on):
    """Switch one motor on and confirm it, retrying if the command is lost."""
    start = j.pos
    for k in range(1, 6):
        j.mode = None
        link.send(rp.T_ENABLE, rp.HOST_ID, j.id)
        pump(link, js, time.monotonic() + 0.03)
        for _ in range(3):
            for o, p in on: put(link, o, P_LOC_REF, p)         # keep motors that are already on alive
            put(link, j, P_LOC_REF, start); ask(link, j, rp.P_MECH_POS)
            pump(link, js, time.monotonic() + 0.03)
        if j.mode == "run":
            print(f"   {j.name} on" + (f" (took {k} tries)" if k > 1 else ""))
            on.append((j, start)); return
    stop_all(link, js); link.read(0.1)
    fault = rp.read_param(link, j.id, 0x3022, "<I")
    volts = rp.read_param(link, j.id, rp.P_VBUS)
    raise Abort(f"{j.name} would not switch on after 5 tries. Last mode {j.mode}, "
                f"fault register {'no reply' if fault is None else hex(fault)}, live fault bits 0x{j.faults:X}, "
                f"supply {'no reply' if volts is None else f'{volts:.1f} V'}")


def arm(link, js):
    """Position mode with low torque and current limits, holding the present angle."""
    for j in js:
        link.send(rp.T_STOP, rp.HOST_ID, j.id); link.read(0.05)
        put_checked(link, j, rp.P_RUN_MODE, 5, "<B")           # 5 = CSP position mode
        put_checked(link, j, rp.P_LIMIT_TORQUE, j.torque)
        put_checked(link, j, rp.P_LIMIT_CUR, j.amps)
        put_checked(link, j, rp.P_LIMIT_SPD, 0.3)
        put_checked(link, j, P_TIMEOUT, 10000, "<I")           # 0.5 s without commands -> motor off
    refresh(link, js, 0.1)
    for j in js:
        if abs(j.deg()) > 5: raise Abort(f"{j.name} moved to {j.deg():+.1f} deg; let it hang and start again")
        put_checked(link, j, P_LOC_REF, j.pos)
    refresh(link, js, 0.1)                                    # restart the silence timers after the slow setup
    on = []
    for j in js:
        enable(link, js, j, on)
    hold = {j.name: j.deg() for j in js}
    run(link, js, lambda t: hold, 0.5, 0.3, settle=0.2)
    return hold


def run(link, js, target, duration, limit_spd, settle=0.0, show=False):
    for j in js: put(link, j, rp.P_LIMIT_SPD, limit_spd)
    t0 = time.monotonic(); nxt = t0; peak = {j.name: 0.0 for j in js}
    while True:
        t = time.monotonic() - t0
        cmd = target(min(t, duration))
        for j in js:
            c = cmd[j.name]
            if abs(c) > j.limit + 0.01: raise Abort(f"{j.name} command {c:.1f} is past its limit")
            put(link, j, P_LOC_REF, j.raw(c)); ask(link, j, rp.P_MECH_POS)
            pump(link, js, time.monotonic() + 0.004)           # space the two motors' traffic apart
        nxt = max(nxt + PERIOD, time.monotonic() + 0.005)
        pump(link, js, nxt)
        now = time.monotonic()
        for j in js:
            a = j.deg()
            if now - max(j.seen, t0) > SILENCE: raise Abort(
                f"{j.name} stopped answering for {(now - j.seen) * 1000:.0f} ms, {t:.2f} s into this move ("
                + ", ".join(f"{k.name} last heard {(now - k.seen) * 1000:.0f} ms ago" for k in js) + ")")
            if j.faults: raise Abort(f"{j.name} reports a fault (0x{j.faults:X})")
            if t > settle and j.mode != "run": raise Abort(f"{j.name} is not enabled (mode {j.mode})")
            if j.temp > MAX_TEMP: raise Abort(f"{j.name} is at {j.temp:.0f} C")
            if abs(a) > j.limit + OVERSHOOT: raise Abort(f"{j.name} is at {a:+.1f} deg, past its limit")
            if abs(a - cmd[j.name]) > MAX_LAG:
                raise Abort(f"{j.name} is {abs(a - cmd[j.name]):.0f} deg off target: blocked, or too little torque")
            peak[j.name] = max(peak[j.name], abs(j.tq))
        if show:
            print("   " + "   ".join(f"{j.name} {j.deg():+7.1f} deg {j.tq:+5.2f} Nm {j.temp:3.0f} C" for j in js), end="\r")
        if t >= duration: return peak


def ease(a, b, speed):
    """Smooth move a -> b. Returns (function of time, duration); peak rate = speed."""
    d = max(0.3, abs(b - a) * math.pi / 2 / speed)
    return (lambda t: a + (b - a) * (1 - math.cos(math.pi * min(t / d, 1))) / 2), d


def crouch(k):
    """Hip angle that keeps the wheel under the hip for knee angle k (deg)."""
    r = math.radians(k)
    return -math.degrees(math.atan2(L2 * math.sin(r), L1 + L2 * math.cos(r)))


def pose(test, x):
    return {"hip": x if test == "hip" else crouch(x) if test == "both" else 0.0,
            "knee": 0.0 if test == "hip" else x}


def motion(link, js, test, rng, speed):
    start = arm(link, js)
    print("   Motors on, holding.")
    spd = math.radians(speed) * 1.5 + 0.2
    f, d = ease(0, 1, 1.0)                                    # settle from hanging angle to exact zero
    run(link, js, lambda t: {n: a * (1 - f(t)) for n, a in start.items()}, d, spd)
    peak = {j.name: 0.0 for j in js}
    points = [0, rng, 0] if test == "both" else [0, rng, -rng, 0]
    for a, b in zip(points, points[1:]):
        f, d = ease(a, b, speed)
        p = run(link, js, lambda t: pose(test, f(t)), d, spd, show=True)
        q = run(link, js, lambda t: pose(test, b), 0.5, spd, show=True)
        for n in peak: peak[n] = max(peak[n], p[n], q[n])
        print()
        print("   reached " + ", ".join(f"{j.name} {j.deg():+.1f} (target {pose(test, b)[j.name]:+.1f})" for j in js))
    print("   Peak torque: " + ", ".join(f"{n} {v:.2f} Nm" for n, v in peak.items()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("test", choices=["link", "check", "knee", "hip", "both"])
    ap.add_argument("--range", type=float, default=10.0, dest="rng")
    ap.add_argument("--speed", type=float, default=15.0)
    ap.add_argument("--port")
    a = ap.parse_args()
    js = joints()
    top = js[0].limit if a.test == "hip" else js[1].limit
    if not 0 < a.rng <= top: sys.exit(f"--range must be above 0 and at most {top:.0f} for this test")
    if not 0 < a.speed <= 60: sys.exit("--speed must be above 0 and at most 60")
    port = a.port or rp.find_port()[0]
    if not port: sys.exit("USB-CAN adapter not found")
    link = rp.Link(port)
    failed = False
    try:
        stop_all(link, js); link.read(0.1)
        for j in js:
            v = next((x for x in (rp.read_param(link, j.id, rp.P_VBUS) for _ in range(4)) if x is not None), None)
            if v is None: raise Abort(f"{j.name} (ID {j.id}) is not answering")
            print(f"   {j.name} (ID {j.id}): {v:.1f} V")
            if not 16 <= v <= 24: raise Abort("supply voltage should be 16-24 V")
        if a.test == "link":
            link_test(link, js); return
        set_zero(link, js)
        if a.test == "check":
            print("   Motors are off. Move the leg by hand. Ctrl-C to finish.")
            while True:
                refresh(link, js, 0.1)
                print("   " + "   ".join(f"{j.name} {j.deg():+7.1f} deg" for j in js), end="\r")
        print(f"\n   {a.test}: up to {a.rng:g} deg at {a.speed:g} deg/s. Hands and cables clear, supply switch in reach.")
        input("   Press Enter to move, Ctrl-C to cancel...")
        motion(link, js, a.test, a.rng, a.speed)
        print("   Done.")
    except KeyboardInterrupt:
        print("\n   Stopped by you.")
    except Exception as e:
        failed = True
        print(f"\n   STOPPED: {e}")
    finally:
        try:
            stop_all(link, js)
            for j in js: put(link, j, P_TIMEOUT, 0, "<I"); time.sleep(0.02)
            print("   Stop sent to both motors.")
        except Exception: print("   COULD NOT SEND STOP - switch the power supply off.")
        link.close()
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
