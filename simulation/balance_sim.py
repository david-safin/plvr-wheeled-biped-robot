#!/usr/bin/env python3
"""
balance_sim.py - two-wheeled balancing model of the biped, legs held still.

  python balance_sim.py                 full report at three heights
  python balance_sim.py --height 150    one hip-to-wheel height, mm (92.5 to 185)
  python balance_sim.py --head          add the future head, camera and Pi (400 g)

Model: rigid body on two wheels, x = distance, th = tilt from balance (rad).
Controller: LQR at 200 Hz, designed for a known delay by remembering its last few commands.
Includes sensor/command delay, gyro noise, tyre grip and the DDSM315's torque-speed limit. Needs numpy and scipy.
"""
import argparse, math
import numpy as np
from scipy.linalg import solve_discrete_are, expm

G = 9.81
R = 0.039                    # tyre radius, m
M_WHEEL = 0.349              # each, kg (Waveshare)
I_WHEEL = 0.6 * M_WHEEL * R * R          # ASSUMED: most of the mass near the rim
STALL = 1.1                  # Nm per wheel (Waveshare)
RPM_PER_V, VBUS = 17.5, 18.5
W_FREE = RPM_PER_V * VBUS * 2 * math.pi / 60   # no-load speed, rad/s
L1, L2 = 0.100, 0.090
DT, SUB = 0.005, 5           # 200 Hz control, 1 ms physics
GRIP = 0.7                   # ASSUMED tyre grip on a hard floor
LAG = 3                      # control steps of delay the controller is designed for (15 ms)
Q = np.diag([20.0, 4.0, 60.0, 1.0]); RU = np.array([[16.0]])   # LQR weights: x, speed, tilt, tilt rate | torque

# (mass kg, x fwd m, z up m) relative to the hip axis, from the CAD mass table
BODY = [(.242*2, 0, 0), (.2596, .0174, -.0165), (.0476, .0136, .0038), (.032, .0176, -.0448),
        (.1072, -.0044, .0502), (.0177, -.0761, -.0251), (.400, .0125, -.025), (.200, 0, .010)]
HEAD = [(.075, .006, .038), (.325, .130, .090)]


def body(h, head=False):
    """Mass, CoM height above the axle, inertia about the CoM, lean needed to balance."""
    c = (L1*L1 + h*h - L2*L2) / (2*L1*h); a = math.acos(min(1, c))
    k = (-L1*math.sin(a), -L1*math.cos(a))                    # knee, behind the hip
    parts = BODY + (HEAD if head else [])
    parts = parts + [(.0814*2, .45*k[0], .45*k[1]), (.242*2, *k), (.0607*2, .6*k[0], .6*k[1] - .4*h)]
    m = np.array(parts); M = m[:, 0].sum(); cx = (m[:, 0]*m[:, 1]).sum()/M; cz = (m[:, 0]*m[:, 2]).sum()/M + h
    I = (m[:, 0]*((m[:, 1]-cx)**2 + (m[:, 2]+h-cz)**2)).sum() + 0.002   # + rough size of the parts themselves
    return M, math.hypot(cx, cz), I, math.degrees(math.atan2(-cx, cz))


class Plant:
    def __init__(s, h, head=False):
        s.M, s.l, s.I, s.lean = body(h, head)
        s.a = s.M + 2*M_WHEEL + 2*I_WHEEL/R**2
        s.d = s.I + s.M*s.l**2
        s.b = s.M*s.l
        det = s.a*s.d - s.b**2
        A = np.zeros((4, 4)); B = np.zeros((4, 1))
        A[0, 1] = A[2, 3] = 1
        A[1, 2] = -s.b*s.b*G/det; A[3, 2] = s.a*s.b*G/det
        B[1, 0] = (s.d/R + s.b)/det; B[3, 0] = -(s.b/R + s.a)/det
        E = expm(np.block([[A, B], [np.zeros((1, 5))]])*DT)
        s.Ad, s.Bd = E[:4, :4], E[:4, 4:]
        s.fall = math.sqrt(A[3, 2])                           # 1/s, how fast it topples
        n = 4 + LAG                                           # state plus the commands still on their way
        Az = np.zeros((n, n)); Bz = np.zeros((n, 1)); Qz = np.zeros((n, n))
        Az[:4, :4] = s.Ad; Qz[:4, :4] = Q
        Az[:4, 4:5] = s.Bd                                    # the oldest command acts now
        for i in range(LAG - 1): Az[4+i, 5+i] = 1
        Bz[n-1, 0] = 1
        P = solve_discrete_are(Az, Bz, Qz, RU)
        s.K = np.linalg.solve(RU + Bz.T@P@Bz, Bz.T@P@Az)[0]

    def accel(s, X, tau, F):
        _, v, th, w = X; c, n = math.cos(th), math.sin(th)
        f1 = tau/R + s.b*n*w*w + F; f2 = -tau + s.b*G*n + F*s.l*c
        det = s.a*s.d - (s.b*c)**2
        return (s.d*f1 - s.b*c*f2)/det, (s.a*f2 - s.b*c*f1)/det


def limit(tau, spin, weight):
    """Two wheels: full torque at standstill, fading to zero at no-load speed, capped by tyre grip."""
    top = min(2*STALL*max(0, min(1, 1 - (spin if tau > 0 else -spin)/W_FREE)), GRIP*weight*R)
    return max(-top, min(top, tau))


def simulate(p, tilt=0.0, push=0.0, vref=0.0, delay=0.015, T=4.0, seed=0, bias=0.0, gain=1.0):
    """tilt deg, push N*s over 0.1 s at the CoM, delay s. Returns dict, 'ok' False if it fell."""
    rng = np.random.default_rng(seed)
    X = np.array([0, 0, math.radians(tilt), 0.0]); n = max(0, round(delay/0.001))
    line = [0.0]*n; want = 0.0; sent = [0.0]*LAG; xr = 0.0; maxtau = maxth = maxx = 0.0; hist = []
    for i in range(int(T*1000)):
        t = i*0.001
        if i % SUB == 0:
            ramp = min(1, t/0.5)*vref; xr += ramp*DT
            m = X + np.array([0, rng.normal(0, .01), rng.normal(0, .001) + math.radians(bias), rng.normal(0, .01)])
            want = -float(p.K @ np.concatenate([m - np.array([xr, ramp, 0, 0]), sent]))
            sent = sent[1:] + [want]
        line.append(want*gain); u = limit(line.pop(0), X[1]/R - X[3], (p.M + 2*M_WHEEL)*G)
        F = push/0.1 if 0.5 <= t < 0.6 else 0.0
        dv, dw = p.accel(X, u, F)
        X[1] += dv*.001; X[3] += dw*.001; X[0] += X[1]*.001; X[2] += X[3]*.001
        maxtau = max(maxtau, abs(u)); maxth = max(maxth, abs(X[2])); maxx = max(maxx, abs(X[0]-xr))
        hist.append((t, *X, u))
        if abs(X[2]) > math.radians(50): return dict(ok=False, hist=hist)
    tail = np.array(hist)[-1000:]
    ok = np.abs(tail[:, 3]).max() < math.radians(5)
    return dict(ok=ok, tau=maxtau/2, tilt=math.degrees(maxth), drift=maxx, wobble=math.degrees(tail[:, 3].std()), hist=hist)


def largest(f, hi, step):
    """Largest value that still recovers, walking up until the first failure."""
    v = 0.0
    while v + step <= hi and f(v + step)["ok"]: v += step
    return v


def report(h, head):
    p = Plant(h/1000, head)
    print(f"\nHip {h + 39:.0f} mm above ground{' + head' if head else ''}: {p.M + 2*M_WHEEL:.2f} kg, centre of mass {p.l*1000 + 39:.0f} mm up")
    print(f"  topples {math.e:.1f}x further every {1000/p.fall:.0f} ms; body must sit {p.lean:+.1f} deg forward to balance")
    print("  gains K [x, speed, tilt, tilt rate | last commands] =", np.round(p.K, 2))
    t = largest(lambda a: simulate(p, tilt=a), 45, 1); q = largest(lambda a: simulate(p, push=a), 6, .05)
    s = simulate(p, push=q/2); s0 = simulate(p)
    print(f"  recovers from a {t:.0f} deg starting tilt, and a push of {q:.2f} N*s ({q/(p.M + 2*M_WHEEL):.2f} m/s kick)")
    print(f"  half that push: {s['tau']:.2f} Nm per wheel, tilts {s['tilt']:.0f} deg, moves {s['drift']*100:.0f} cm")
    print(f"  standing still: wobble {s0['wobble']:.2f} deg, up to {s0['tau']:.2f} Nm per wheel")
    b = simulate(p, bias=1.0, T=8)
    print(f"  1 deg IMU mounting error: parks {abs(b['hist'][-1][1])*100:.0f} cm away" if b["ok"] else "  1 deg IMU error: falls")
    for v in (.3, .6, .9):
        d = simulate(p, vref=v, T=6); print(f"  drive {v} m/s: " + (f"ok, {d['tau']:.2f} Nm per wheel peak" if d["ok"] else "falls"))
    row = []
    for ms in (5, 10, 15, 20, 25, 30, 40, 80):
        ok = simulate(p, delay=ms/1000)["ok"]
        row.append(f"{ms} ms: " + (f"{largest(lambda a: simulate(p, push=a, delay=ms/1000), 6, .05):.2f}" if ok else "falls on its own"))
    print("  biggest push (N*s) by total delay -> " + ", ".join(row))


def wrong_guesses(h, head):
    """Run the controller on a robot that differs from the one it was designed for."""
    base = Plant(h/1000, head); print("  if the real robot differs:")
    def trial(name, change, gain=1.0):
        q = Plant(h/1000, head); K = q.K; change(q)
        q.a = q.M + 2*M_WHEEL + 2*I_WHEEL/R**2; q.d = q.I + q.M*q.l**2; q.b = q.M*q.l; q.K = K
        ok = simulate(q, gain=gain)["ok"]
        print(f"    {name}: " + (f"push {largest(lambda a: simulate(q, push=a, gain=gain), 6, .1):.1f} N*s" if ok else "FALLS"))
    trial("as designed", lambda q: None)
    trial("body 25% heavier", lambda q: setattr(q, "M", q.M*1.25))
    trial("centre of mass 20% higher", lambda q: setattr(q, "l", q.l*1.2))
    trial("centre of mass 20% lower", lambda q: setattr(q, "l", q.l*.8))
    trial("wheels give 30% less torque than asked", lambda q: None, .7)
    trial("wheels give 30% more torque than asked", lambda q: None, 1.3)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--height", type=float); ap.add_argument("--head", action="store_true")
    a = ap.parse_args()
    if a.height and not 92.5 <= a.height <= 185: ap.error("--height must be 92.5 to 185")
    for h in ([a.height] if a.height else [92.5, 150, 185]):
        report(h, a.head)
        wrong_guesses(h, a.head)
