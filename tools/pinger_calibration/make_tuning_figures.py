#!/usr/bin/env python3
"""
The pictures of the station's "Field tuning" cards (pinger filter), from the REAL brush-robot run.

One PNG per card of `field_tuning` in blueboat_control/config/pinger_filter.yaml, written to
blueboat_control/config/pinger_tuning/ (installed beside the schema, where the station finds them).
Each picture is THE filter (pinger_filter.PingerFilter, fed exactly as pinger_estimator feeds it, via
replay.py) replayed on the brush-robot run of 2026-12-04 at a low value, the default and a high value
of the knob. Nothing is drawn by hand. The brush robot logged no position, so:

  * jitter = spread of the estimate about its own mean while the robot was quasi-still (a centred
    +-10 s median of the fixes moving < 0.06 m/s for >= 40 s);
  * lag    = from motion INJECTED into the real fixes (z' = z + d(t), d drives 0.2 m/s for 40 s,
    then stops): the robot's unknown position cancels in (estimate with d) - (estimate without d);
  * jump   = a 15 m move injected into the real fixes; false jumps are counted on the real fixes.

    /usr/bin/python3 tools/pinger_calibration/make_tuning_figures.py [--run <run folder>]

Deterministic. The run (Robot_data/2026_12_04-15_26_40-pinger-brush-robot-poslog/) is field data and
is not in the repository: the script needs the laptop's data folder or a copy of the run.
"""

import argparse
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pftools as T  # noqa: E402  (imports this checkout's pinger_filter / pinger_params)
import load as L     # noqa: E402
import replay as RP  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(REPO, "blueboat_control", "config", "pinger_tuning")
RUN = os.path.expanduser("~/ros2_ws/data/Robot_data/2026_12_04-15_26_40-pinger-brush-robot-poslog")

C_RAW, C_EST, C_BOAT = "#b8b8b8", "#1f6fd1", "#e8a25a"
C_PANEL = {"low": "#c0392b", "default": "#1e8449", "high": "#b9770e"}

V, DRIVE = 0.2, 40.0                     # injected motion: 0.2 m/s for 40 s, then stop
INJ_STARTS = (160, 360, 560, 1000)       # s from the run start (the 816-862 s odometry gap avoided)
INJ_DIRS = (0, 90, 180, 270)
WINDOW = (240.0, 640.0)                  # map window: quasi-still 280-514 s, then the robot drives


def params(**ov):
    return T.PP.load_params(overrides=ov or None)


def est_array(samples):
    S = np.array([(s[0], s[1], s[2]) for s in samples if s[1] is not None])
    return S


def interp(S, t):
    return np.column_stack([np.interp(t, S[:, 0], S[:, 1]), np.interp(t, S[:, 0], S[:, 2])])


def reference(run, prm):
    """Centred +-10 s median of the run's own fixes (Hampel-cleaned); its speed over 20 s."""
    buf = run.pose_buffer()
    pv = prm.values
    filt = T.PF.PingerFilter(pv)
    Z, last = [], None
    for f in run.fixes(pv["source"]):
        if f.invalid or f.key == last:
            continue
        last = f.key
        if filt.map_fix(f.a)[3] > pv["max_range_m"]:
            continue
        w = T.world_point_lib(filt, buf, f, pv["latency_s"], pv["mount_yaw_deg"], pv["y_sign"])
        if w is not None:
            Z.append((f.t_rx - pv["latency_s"], *w))
    Z = np.array(Z)

    def runmed(Zs, tq, half=10.0):
        out = np.full((len(tq), 2), np.nan)
        for i, t in enumerate(tq):
            m = np.abs(Zs[:, 0] - t) <= half
            if m.sum() >= 5:
                out[i] = np.median(Zs[m, 1:], 0)
        return out
    med = runmed(Z, Z[:, 0])
    d = np.hypot(*(Z[:, 1:] - med).T)
    Z = Z[d < 3 * max(1.4826 * np.nanmedian(d), 1.0)]
    tq = np.arange(Z[0, 0], Z[-1, 0], 0.5)
    ref = runmed(Z, tq)
    sp = np.full(len(tq), np.nan)
    sp[20:-20] = np.hypot(*(ref[40:] - ref[:-40]).T) / 20.0
    return tq, ref, sp


def still_windows(tq, sp, vmax=0.06, min_len=40.0):
    m = sp < vmax
    wins, i = [], 0
    while i < len(m):
        if m[i]:
            j = i
            while j < len(m) and m[j]:
                j += 1
            if tq[j - 1] - tq[i] >= min_len:
                wins.append((tq[i], tq[j - 1]))
            i = j
        else:
            i += 1
    return wins


def jitter(S, wins):
    js = []
    for a, b in wins:
        m = (S[:, 0] >= a) & (S[:, 0] <= b)
        if m.sum() > 20:
            x = S[m, 1:]
            js.append((math.sqrt(np.mean(np.sum((x - x.mean(0)) ** 2, 1))), m.sum()))
    return float(np.average([j for j, _ in js], weights=[w for _, w in js]))


def injected_lag(run, prm, S0, t0):
    lags = []
    for st in INJ_STARTS:
        ts = t0 + st
        for ang in INJ_DIRS:
            u = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])

            class Path:
                def at(self, t, u=u, ts=ts):
                    return u * V * min(max(t - ts, 0.0), DRIVE)
            _, sm = RP.replay(RP.move_target(run, prm, np.zeros(2), Path()), prm)
            tt = np.arange(ts + 10.0, ts + DRIVE, 0.5)
            e = interp(est_array(sm), tt) - interp(S0, tt) - np.array([Path().at(t) for t in tt])
            lags.append(-np.mean(e @ u) / V)
    return float(np.median(lags))


def fig_sigma_a(run, t0, wins):
    name, values, labels = "sigma_a", [0.005, 0.02, 0.2], ("low", "default", "high")
    o = run.odom
    fig, axes = plt.subplots(1, 3, figsize=(9.9, 3.6), dpi=100)
    a, b = t0 + WINDOW[0], t0 + WINDOW[1]
    mb = (o["t"] >= a) & (o["t"] <= b)
    for ax, value, label in zip(axes, values, labels):
        prm = params(sigma_a=value)
        recs, samples = RP.replay(run, prm)
        S = est_array(samples)
        lag = injected_lag(run, prm, S, t0)
        jit = jitter(S, wins)
        raw = np.array([r["world"] for r in recs if r.get("world") and a <= r["_t"] <= b
                        and r["decision"] in ("accepted", "downweighted")])
        ms = (S[:, 0] >= a) & (S[:, 0] <= b)
        ax.plot(o["x"][mb], o["y"][mb], color=C_BOAT, lw=1.0, alpha=0.8, label="boat")
        ax.scatter(raw[:, 0], raw[:, 1], s=4, color=C_RAW, label="USBL fixes", zorder=1)
        ax.plot(S[ms, 1], S[ms, 2], color=C_EST, lw=1.4, label="filtered", zorder=5)
        ax.set_title(f"{label}: {value:g} m/s²", fontsize=9, color=C_PANEL[label], fontweight="bold")
        ax.text(0.02, 0.02, f"lag {lag:.1f} s ({V * lag:.2f} m at 0.2 m/s)\n"
                f"jitter when still {jit:.2f} m", transform=ax.transAxes, fontsize=8,
                bbox=dict(fc="white", ec="none", alpha=0.85))
        ax.set_aspect("equal")
        ax.set_xlim(-2, 18)
        ax.set_ylim(-28, -6)
        ax.tick_params(labelsize=7)
        print(f"  sigma_a {value:g}: lag {lag:.1f} s, jitter {jit:.2f} m")
    axes[0].legend(fontsize=7, loc="upper left", framealpha=0.9)
    fig.suptitle("Agility: the brush robot, 2026-12-04 (real fixes, 400 s: it stands, then drives)"
                 "\nlag from motion injected into the real fixes; jitter while the robot was still", fontsize=9)
    fig.tight_layout()
    path = os.path.join(OUT, f"{name}.png")
    fig.savefig(path)
    plt.close(fig)
    return path


def fig_reinit_n(run, t0, tq, ref):
    """Distance of the estimate from where the robot is (the run's own smoothed fixes; + 15 m after
    the injected jump), against time: a 15 m jump injected at 1000 s, and the real fixes around it."""
    at, jump = t0 + 1000.0, np.array([15.0, 0.0])

    class Path:
        def at(self, t):
            return jump if t >= at else np.zeros(2)
    fig, ax = plt.subplots(figsize=(9.9, 3.45), dpi=100)
    tt = np.arange(t0 + 960.0, t0 + 1075.0, 0.2)
    truth = interp(np.column_stack([tq, ref]), tt) + np.array([Path().at(t) for t in tt])
    for n, kind, ls in ((3, "low", "-"), (6, "default", "-"), (10, "high", "--")):
        prm = params(reinit_n=n)
        recs0, _ = RP.replay(run, prm)
        false = [round(r["_t"] - t0) for r in recs0 if r.get("event") == "reacquired"]
        recs, samples = RP.replay(RP.move_target(run, prm, np.zeros(2), Path()), prm)
        caught = next((r["_t"] - at for r in recs if r.get("event") == "reacquired" and r["_t"] >= at), None)
        S = est_array(samples)
        d = np.hypot(*(interp(S, tt) - truth).T)
        lab = ((f"{kind}: reinit_n {n} (jump in {caught:.1f} s" if caught is not None else
                f"{kind}: reinit_n {n} (no jump")
               + (f"; {len(false)} false jumps in the 20-min real run)" if false
                  else "; no false jump in the 20-min real run)"))
        ax.plot(tt - t0, d, color=C_PANEL[kind], lw=1.6, ls=ls, label=lab)
        print(f"  reinit_n {n}: caught {caught}, false jumps on the real fixes {false}")
    ax.axvline(1000.0, color="#555555", ls=":", lw=1)
    ax.text(1001.0, ax.get_ylim()[1] * 0.45, "robot moved 15 m (injected)", fontsize=8)
    ax.set_xlabel("time from the run start (s)", fontsize=8)
    ax.set_ylabel("distance from the robot (m)", fontsize=8)
    ax.set_ylim(bottom=0)
    ax.legend(fontsize=8, loc="upper right")
    ax.tick_params(labelsize=7)
    fig.suptitle("Jump to a new place: the brush robot, 2026-12-04 (real fixes), "
                 "how many agreeing far-off fixes make the filter jump", fontsize=9)
    fig.tight_layout()
    path = os.path.join(OUT, "reinit_n.png")
    fig.savefig(path)
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", default=RUN, help="the brush-robot run folder")
    a = ap.parse_args()
    run = L.load(a.run)
    L.assign_groups([run])
    t0 = run.odom["t"][0]
    tq, ref, sp = reference(run, params())
    wins = still_windows(tq, sp)
    os.makedirs(OUT, exist_ok=True)
    print("wrote", os.path.relpath(fig_sigma_a(run, t0, wins), REPO))
    print("wrote", os.path.relpath(fig_reinit_n(run, t0, tq, ref), REPO))


if __name__ == "__main__":
    main()
