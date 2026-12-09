#!/usr/bin/env python3
"""
Keep-location (loiter.py, the Rover-LOITER port) in closed loop, ROS-free.

    /usr/bin/python3 test/test_loiter.py            # all checks, exit 0 = pass
    /usr/bin/python3 test/test_loiter.py --report   # also print the metric table

The plant is the identified BlueBoat (mc_harness.IdentifiedPlant's equations
and its three variants, copied: mc_harness needs ROS). On top of it the field's
imperfections, which is what broke the old law on 2026-12-04:
  * a 2 N per-side ESC deadband (0-2 N does not turn the propellers),
  * odometry at 4 Hz, 0.3 s late (sample and hold),
  * slowly wandering position noise (Gauss-Markov, sigma 0.3 m, tau 5 s) and
    0.5 deg yaw noise,
  * a constant wind force (0, 5, 10 N) from 8 directions.
"""

import argparse
import math
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'blueboat_control', 'src', '_custom_libraries'))

import loiter as L  # noqa: E402

DT = 0.05
LIMIT = 20.0
ARM = 0.295

VARIANTS = {  # test/mc_harness.py IdentifiedPlant.VARIANTS
    "identified":      dict(m=16.01, A11=1.60, A22=14.0, Izz=9.48, Xuu=4.23, Yvv=319.1,
                            Nr=6.35, Nur=5.12, kappa=0.493, kp=1.83),
    "identified_slow": dict(m=16.01, A11=10.87, A22=14.0, Izz=10.95, Xuu=4.96, Yvv=108.0,
                            Nr=7.10, Nur=15.1, kappa=0.493, kp=2.15),
    "identified_fast": dict(m=16.01, A11=1.60, A22=14.0, Izz=13.04, Xuu=6.26, Yvv=108.0,
                            Nr=4.96, Nur=2.18, kappa=0.793, kp=1.68),
}


class Plant:
    def __init__(self, variant, x=0.0, y=0.0, psi=0.0, u=0.0):
        self.p = VARIANTS[variant]
        self.s = [x, y, psi, u, 0.0, 0.0]

    def step(self, thrust, wind, dt, substeps=10):
        p = self.p
        m11, m22 = p["m"] + p["A11"], p["m"] + p["A22"]
        h = dt / substeps
        # ESC deadband: a command inside +-2 N does not turn the propeller
        t = [0.0 if abs(f) < 2.0 else float(f) for f in thrust]
        for _ in range(substeps):
            x, y, psi, u, v, r = self.s
            wx = wind[0] * math.cos(psi) + wind[1] * math.sin(psi)
            wy = -wind[0] * math.sin(psi) + wind[1] * math.cos(psi)
            fr = p["kappa"] * (t[0] - p["kp"] * math.sqrt(abs(t[0])) * u)
            fl = p["kappa"] * (t[1] - p["kp"] * math.sqrt(abs(t[1])) * u)
            du = ((p["m"] - p["A22"]) * v * r + fr + fl + wx - p["Xuu"] * u * abs(u)) / m11
            dv = (-(p["m"] - p["A11"]) * u * r + wy - p["Yvv"] * v * abs(v)) / m22
            dr = ((p["A22"] - p["A11"]) * u * v + ARM * (fr - fl)
                  - p["Nr"] * r - p["Nur"] * abs(u) * r) / p["Izz"]
            u, v, r = u + h * du, v + h * dv, r + h * dr
            x += h * (u * math.cos(psi) - v * math.sin(psi))
            y += h * (u * math.sin(psi) + v * math.cos(psi))
            psi = math.atan2(math.sin(psi + h * r), math.cos(psi + h * r))
            self.s = [x, y, psi, u, v, r]


def run(point, T, variant="identified", wind=(0.0, 0.0), start=(0.0, 0.0, 0.0, 0.0),
        seed=1, noise=True, law=None, **params):
    """Closed loop for T s. Returns per-tick arrays of the TRUE state and the command."""
    rng = random.Random(seed)
    plant = Plant(variant, *start)
    ctrl = law or L.Loiter(DT, LIMIT, ARM, **params)
    odom_period, delay = 0.25, 0.3
    hist, held = [], None
    nx = ny = 0.0
    a = math.exp(-DT / 5.0)
    out = dict(t=[], x=[], y=[], psi=[], u=[], r=[], R=[], Lf=[], phase=[], d_meas=[])
    t = 0.0
    next_odom = 0.0
    while t < T:
        nx = a * nx + math.sqrt(1 - a * a) * (0.3 if noise else 0.0) * rng.gauss(0, 1)
        ny = a * ny + math.sqrt(1 - a * a) * (0.3 if noise else 0.0) * rng.gauss(0, 1)
        s = list(plant.s)
        meas = [s[0] + nx, s[1] + ny,
                s[2] + (math.radians(0.5) * rng.gauss(0, 1) if noise else 0.0), s[3], s[4], s[5]]
        hist.append((t, meas))
        if t >= next_odom:                      # 4 Hz odometry, 0.3 s late
            old = [m for (tm, m) in hist if tm <= t - delay]
            if old:
                held = old[-1]
            hist = [(tm, m) for (tm, m) in hist if tm > t - delay - 1.0]
            next_odom += odom_period
        state = held if held is not None else meas
        cmd = ctrl.update(point, state)
        plant.step(cmd, wind, DT)
        for k, v in zip(('t', 'x', 'y', 'psi', 'u', 'r'), [t] + s[:4] + [s[5]]):
            out[k].append(v)
        out['R'].append(cmd[0])
        out['Lf'].append(cmd[1])
        out['phase'].append(getattr(ctrl, 'phase', ''))
        t += DT
    return {k: np.array(v) if k != 'phase' else v for k, v in out.items()}


def metrics(o, point, after=0.0):
    k = o['t'] >= after
    d = np.hypot(o['x'][k] - point[0], o['y'][k] - point[1])
    R, Lf = o['R'][k], o['Lf'][k]
    spin = np.mean((np.abs(R - Lf) / 2 >= 19.0) & (np.abs(R + Lf) / 2 < 3.0))
    return dict(d_mean=float(d.mean()), d_p95=float(np.percentile(d, 95)), d_max=float(d.max()),
                r_rms=float(np.degrees(np.sqrt(np.mean(o['r'][k] ** 2)))),
                sat=float(np.mean(np.maximum(np.abs(R), np.abs(Lf)) >= LIMIT - 1e-6)),
                spin=float(spin), u_max=float(np.max(np.abs(o['u'][k]))),
                thrust_max=float(np.max(np.maximum(np.abs(R), np.abs(Lf)))))


FAILS = []


def check(name, ok, detail=""):
    print(f"  [{'ok' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))
    if not ok:
        FAILS.append(name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--report', action='store_true')
    args = ap.parse_args()
    R = L.DEFAULTS['radius']

    print("1. Hold on station, every variant, wind 0 / 5 / 10 N from 8 directions")
    worst = {}
    for variant in VARIANTS:
        for w in (0.0, 5.0, 10.0):
            for k in range(8 if w else 1):
                ang = k * math.pi / 4
                o = run((0.0, 0.0), 180.0, variant, (w * math.cos(ang), w * math.sin(ang)),
                        start=(0.0, 0.0, 0.3, 0.0), seed=k + 1)
                m = metrics(o, (0, 0), after=30.0)
                key = (variant, w)
                if key not in worst or m['d_p95'] > worst[key]['d_p95']:
                    worst[key] = m
                if args.report:
                    print(f"     {variant:16s} wind {w:4.1f} N @ {math.degrees(ang):5.0f}: "
                          + " ".join(f"{n} {v:.2f}" for n, v in m.items()))
    for (variant, w), m in worst.items():
        # Rover's LOITER lets the boat drift inside R and drives back from the
        # circle: in a steady wind it settles AT the circle, not at the point.
        bound = 0.5 if w == 0.0 else R + 1.6
        check(f"{variant} wind {w:.0f} N: p95 distance {m['d_p95']:.2f} m <= {bound:.1f}",
              m['d_p95'] <= bound)
        check(f"{variant} wind {w:.0f} N: no full-power spin, yaw rate rms {m['r_rms']:.1f} deg/s <= 9",
              m['spin'] == 0.0 and m['r_rms'] <= 9.0)
        check(f"{variant} wind {w:.0f} N: thrust within the limit", m['thrust_max'] <= LIMIT + 1e-9)

    print("2. Calm, on station: heading held, nothing commanded once stopped")
    o = run((0.0, 0.0), 120.0, start=(0.0, 0.0, 1.0, 0.0), noise=False)
    drift = abs(math.degrees(L.wrap(o['psi'][-1] - 1.0)))
    check(f"heading drift {drift:.2f} deg < 5", drift < 5.0)
    check("zero thrust at rest", np.all(np.abs(o['R'][-200:]) < 1e-9) and np.all(np.abs(o['Lf'][-200:]) < 1e-9))

    print("3. Arriving at 1 m/s on a hold point (hold after arrow keys): it brakes")
    o = run((0.0, 0.0), 60.0, start=(0.0, 0.0, 0.0, 1.0), noise=False)
    m = metrics(o, (0, 0))
    check(f"stops within {m['d_max']:.2f} m <= R + 0.5 (old law coasted on)", m['d_max'] <= R + 0.5)
    check("reverse thrust used to brake", np.min(o['R'][:40] + o['Lf'][:40]) < -4.0)

    print("4. New point 30 m ahead / behind / abeam: drive, pivot, stop at the point")
    for name, pt in (('ahead', (30.0, 0.0)), ('behind', (-30.0, 0.0)), ('abeam', (0.0, 30.0))):
        for variant in VARIANTS:
            o = run(pt, 150.0, variant, start=(0.0, 0.0, 0.0, 0.0), noise=False)
            d = np.hypot(o['x'] - pt[0], o['y'] - pt[1])
            m = metrics(o, pt)
            if args.report:
                print(f"     {name:6s} {variant:16s}: final {d[-1]:.2f} m, u_max {m['u_max']:.2f}, "
                      f"min |u| first 3 s {np.max(np.abs(o['u'][:60])):.2f}")
            check(f"{name} {variant}: reaches the point (closest {d.min():.2f} m <= arrive_radius + 0.3)",
                  d.min() <= L.DEFAULTS['arrive_radius'] + 0.3)
            check(f"{name} {variant}: then holds it (final {d[-1]:.2f} m <= R + 0.3)",
                  d[-1] <= R + 0.3)
            check(f"{name} {variant}: speed {m['u_max']:.2f} <= speed_max + 0.15",
                  m['u_max'] <= L.DEFAULTS['speed_max'] + 0.15)
            # the boat never runs away from the point: distance never grows past the start + 1 m
            check(f"{name} {variant}: never drives away (max {d.max():.1f} m)", d.max() <= 31.0)
        if name == 'behind':
            o = run(pt, 20.0, start=(0.0, 0.0, 0.0, 0.0), noise=False)
            check("behind: pivots first (|u| < 0.15 m/s for the first 3 s)",
                  np.max(np.abs(o['u'][:60])) < 0.15)

    print("5. Holding, pushed outside R with the point behind: LOIT_TYPE 0 reverses, 1 turns")
    # the hold is armed at the point (0.5 m away), then the boat is found 3.5 m off
    ctrl = L.Loiter(DT, LIMIT, ARM)
    ctrl.update((-3.5, 0.0), [-3.0, 0.0, 0.0, 0.0, 0.0, 0.0])   # start holding at 0.5 m
    o = run((-3.5, 0.0), 30.0, start=(0.0, 0.0, 0.0, 0.0), noise=False, law=ctrl)
    d = np.hypot(o['x'] + 3.5, o['y'])
    check(f"type 0: backs toward the point (min u {o['u'].min():.2f} m/s < -0.1)", o['u'].min() < -0.1)
    check(f"type 0: heading kept (|dpsi| {abs(math.degrees(o['psi'][-1])):.0f} deg < 30)",
          abs(math.degrees(o['psi'][-1])) < 30.0)
    check(f"type 0: back inside R (final {d[-1]:.2f} m)", d[-1] <= R + 0.3)
    ctrl = L.Loiter(DT, LIMIT, ARM, type=1)
    ctrl.update((-3.5, 0.0), [-3.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    o = run((-3.5, 0.0), 40.0, start=(0.0, 0.0, 0.0, 0.0), noise=False, law=ctrl)
    d = np.hypot(o['x'] + 3.5, o['y'])
    check(f"type 1: turns round (|psi| {abs(math.degrees(o['psi'][-1])):.0f} deg > 120)",
          abs(math.degrees(o['psi'][-1])) > 120.0)
    check(f"type 1: back inside R (final {d[-1]:.2f} m)", d[-1] <= R + 0.3)

    print("6. Heading across +-180 deg")
    o = run((0.0, 0.0), 60.0, start=(0.0, 0.0, math.pi - 0.01, 0.0), noise=False)
    check("no spin at the wrap (|r| < 3 deg/s)", np.max(np.abs(np.degrees(o['r']))) < 3.0)
    o = run((-20.0, 0.5), 80.0, start=(0.0, 0.0, 0.0, 0.0), noise=False)
    check("turns the short way to a point behind (|r| peak < rate_max)",
          np.max(np.abs(o['r'])) <= L.DEFAULTS['rate_max'] + 0.05)

    print("7. Parameters")
    try:
        L.Loiter(DT, LIMIT, ARM, nonsense=1)
        check("unknown parameter refused", False)
    except ValueError:
        check("unknown parameter refused", True)

    print(f"\n{'FAILED: ' + str(len(FAILS)) if FAILS else 'all checks passed'}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
