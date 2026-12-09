#!/usr/bin/env python3
"""Run the repository's PingerFilter offline over recorded runs, with any
parameter set, and score it against the still pinger p of pinger_fit.json.

    /usr/bin/python3 replay.py --day <day> RUN [RUN ...] [--mode normal|brush|jump|dropout]
                               [--preset slow_rov] [--tuning FILE] [--set name=value ...]
                               [--no-fit-geometry] [--label NAME]

Parameter set: defaults <- preset <- tuning file <- the fit's geometry <- --set.
Events are fed in receive order (odometry -> add_pose, /uw_gps/fix ->
fix_from_json -> add_fix), exactly as pinger_estimator does.

normal   error of the estimate to p (bias, jitter, 95 % radius), NEES coverage
         (share of NEES <= 5.99; 95 % is consistent), mean NIS (2 is consistent),
         decision percentages, status time shares, re-acquisitions (false jumps
         on still data), and -- when the bag carries the live estimator's output
         and the same parameters -- the offline-vs-live difference.
brush    the brush robot: an invented motion (0.1-0.3 m/s, stops, turns) is
         added to the REAL errors of the still pinger, and the acoustic a the
         boat would have measured is rebuilt (inverse of map_fix). Scores lag
         (along-track error / speed), jitter (cross-track), 95 % error moving
         and stopped.
jump     an invented 15 m move at --at (default mid-run): time to the jump
         (re-acquisition event; estimate within --near m of the new place).
dropout  no fixes for --gap s from --at: status times (coasting, stale) against
         coast_after_s / stale_timeout_s, and the recovery after the gap.
Writes <day>/replay_<mode>_<label>.json.
"""

import argparse
import copy
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pftools as T  # noqa: E402
import load as L     # noqa: E402


# ---------------------------------------------------------------------------
# the brush robot's invented motion
# ---------------------------------------------------------------------------

class RobotPath:
    """q(t): starts at p0 at t0; drive (0.1-0.3 m/s, 20-60 s), turn (+-45..135
    deg at 10 deg/s, slowly moving), stop (10-30 s), repeat. Deterministic."""

    def __init__(self, p0, t0, t1, seed=7, vmin=0.1, vmax=0.3, jump_at=None, jump_m=0.0, jump_dir=None):
        rng = np.random.default_rng(seed)
        self.t = [t0]
        self.xy = [np.array(p0, float)]
        self.v = [np.zeros(2)]
        self.phase = ["stop"]
        dt = 0.1
        h = rng.uniform(-math.pi, math.pi)
        t, xy = t0, np.array(p0, float)
        plan = []
        while t < t1 + 10:
            plan.append(("drive", rng.uniform(20, 60), rng.uniform(vmin, vmax)))
            plan.append(("turn", None, rng.choice([-1, 1]) * rng.uniform(math.radians(45), math.radians(135))))
            plan.append(("stop", rng.uniform(10, 30), 0.0))
            t += sum(p[1] or 0 for p in plan[-3:]) + 15
        t = t0
        for kind, dur, val in plan:
            if kind == "drive":
                n = int(dur / dt)
                vel = val * np.array([math.cos(h), math.sin(h)])
                for _ in range(n):
                    t += dt
                    xy = xy + vel * dt
                    self._push(t, xy, vel, "drive")
            elif kind == "turn":
                rate = math.radians(10.0) * np.sign(val)
                n = int(abs(val) / math.radians(10.0) / dt)
                for _ in range(n):
                    t += dt
                    h += rate * dt
                    vel = 0.05 * np.array([math.cos(h), math.sin(h)])
                    xy = xy + vel * dt
                    self._push(t, xy, vel, "turn")
            else:
                n = int(dur / dt)
                for _ in range(n):
                    t += dt
                    self._push(t, xy, np.zeros(2), "stop")
            if t > t1 + 5:
                break
        self.t = np.array(self.t)
        self.xy = np.array(self.xy)
        self.v = np.array(self.v)
        self.jump_at, self.jump = jump_at, np.zeros(2)
        if jump_at is not None:
            d = jump_dir if jump_dir is not None else rng.uniform(-math.pi, math.pi)
            self.jump = jump_m * np.array([math.cos(d), math.sin(d)])

    def _push(self, t, xy, v, ph):
        self.t.append(t)
        self.xy.append(np.array(xy))
        self.v.append(np.array(v))
        self.phase.append(ph)

    @classmethod
    def still(cls, p0, t0, t1, jump_at=None, jump_m=0.0, seed=7):
        r = cls.__new__(cls)
        r.t = np.array([t0 - 1e6, t1 + 1e6])
        r.xy = np.array([p0, p0], float)
        r.v = np.zeros((2, 2))
        r.phase = ["stop", "stop"]
        r.jump_at = jump_at
        rng = np.random.default_rng(seed)
        d = rng.uniform(-math.pi, math.pi)
        r.jump = jump_m * np.array([math.cos(d), math.sin(d)])
        return r

    def at(self, t):
        x = np.interp(t, self.t, self.xy[:, 0])
        y = np.interp(t, self.t, self.xy[:, 1])
        q = np.array([x, y])
        if self.jump_at is not None and t >= self.jump_at:
            q = q + self.jump
        return q

    def vel(self, t):
        i = min(max(np.searchsorted(self.t, t), 0), len(self.t) - 1)
        return self.v[i], self.phase[i]


def rebuild_fix_text(text, source, a_new):
    msg = json.loads(text)
    d = msg["endpoints"][source]["data"]
    d["x"], d["y"] = float(a_new[0]), float(a_new[1])
    return json.dumps(msg)


def move_target(run, params, p_still, path):
    """A copy of `run` whose fixes see the pinger at path.at(t) instead of the
    still p, with the real errors kept: a' from z' = q(t_m) + (z - p).

    Water Linked repeats one fix over several /uw_gps/fix messages (polled at
    4 Hz, a new fix every ~0.6 s) and the filter drops the repeats as
    duplicates (same a). Each fix is therefore rebuilt ONCE, at its first
    message, and the same a' is reused for its repeats: rebuilding every
    message with its own pose would turn the repeats into distinct fixes
    (2026-12-06: ~2.5x the fixes after an injected move)."""
    out = copy.copy(run)
    pv = params.values
    buf = run.pose_buffer()
    filt = T.PF.PingerFilter(pv)
    src = pv["source"]
    lat, d = pv["latency_s"], math.radians(pv["mount_yaw_deg"])
    new = []
    moved = 0
    last_key, last_a = None, None
    for t, text in run.uwfix:
        f = T.PF.fix_from_json(t, text, src)
        if f is None or f.invalid:
            new.append((t, text))
            continue
        if f.key == last_key:                  # a repeat of the fix just rebuilt
            new.append((t, rebuild_fix_text(text, src, last_a)))
            continue
        pose = buf.at(f.t_rx - lat, T.PF.MAX_POSE_EXTRAP_S, T.PF.MAX_POSE_GAP_S)
        if pose is None:                       # left as recorded, and so are its repeats
            last_key, last_a = f.key, (f.a[0], f.a[1])
            new.append((t, text))
            continue
        x, y, yaw, _ = pose
        bx, by, _depth, _rho = filt.map_fix(f.a)
        c, s = math.cos(yaw), math.sin(yaw)
        z = np.array([x + c * bx - s * by, y + s * bx + c * by])
        z2 = path.at(f.t_rx - lat) + (z - p_still)
        dx, dy = z2[0] - x, z2[1] - y
        b2 = np.array([c * dx + s * dy, -s * dx + c * dy]) - np.array([pv["lever_x_m"], pv["lever_y_m"]])
        cm, sm = math.cos(-d), math.sin(-d)
        ax, ay0 = cm * b2[0] - sm * b2[1], sm * b2[0] + cm * b2[1]
        last_key, last_a = f.key, (ax, ay0 / pv["y_sign"])
        new.append((t, rebuild_fix_text(text, src, last_a)))
        moved += 1
    out.uwfix = new
    out.moved = moved
    return out


# ---------------------------------------------------------------------------
# the replay
# ---------------------------------------------------------------------------

def replay(run, params, sample_hz=10.0, drop=None):
    """Feed one run through a fresh PingerFilter. Returns fix records and
    estimate samples (t, x, y, cov, status, r95, event)."""
    filt = T.PF.PingerFilter(params.values)
    src = params.values["source"]
    o = run.odom
    ev = [(o["t"][i], 0, i) for i in range(len(o["t"]))]
    ev += [(t, 1, k) for k, (t, _) in enumerate(run.uwfix)]
    if len(ev) == 0:
        return [], []
    t0, t1 = min(e[0] for e in ev), max(e[0] for e in ev)
    ev += [(t, 2, -1) for t in np.arange(t0, t1, 1.0 / sample_hz)]
    ev.sort(key=lambda e: (e[0], e[1]))
    recs, samples = [], []
    for t, kind, k in ev:
        if kind == 0:
            filt.add_pose(t, o["x"][k], o["y"][k], o["yaw"][k])
        elif kind == 1:
            tt, text = run.uwfix[k]
            if drop and drop[0] <= tt < drop[1]:
                continue
            f = T.PF.fix_from_json(tt, text, src)
            if f is None:
                continue
            r = filt.add_fix(f)
            r["_t"] = tt
            recs.append(r)
        else:
            e = filt.estimate(t)
            samples.append((t, e["x"], e["y"], e["cov"], e["status"], e["r95"], e["event"]))
    return recs, samples


def score_static(samples, recs, p, t_from=None):
    """Error of the estimate to a fixed p; NEES; NIS; decisions; statuses."""
    E, nees = [], []
    for t, x, y, cov, st, r95, ev in samples:
        if x is None or (t_from is not None and t < t_from):
            continue
        e = np.array([x - p[0], y - p[1]])
        E.append(e)
        P = np.array([[cov[0], cov[1]], [cov[1], cov[2]]])
        try:
            nees.append(float(e @ np.linalg.solve(P, e)))
        except np.linalg.LinAlgError:
            pass
    out = {}
    if E:
        E = np.array(E)
        m = E.mean(0)
        d = np.hypot(E[:, 0], E[:, 1])
        out.update(n_samples=len(E), bias_m=float(np.hypot(*m)), bias_xy=m.tolist(),
                   jitter_m=float(np.sqrt(np.mean(np.sum((E - m) ** 2, 1)))),
                   err_median_m=float(np.median(d)), err95_m=float(np.percentile(d, 95)),
                   err_max_m=float(d.max()))
    if nees:
        nees = np.array(nees)
        out.update(nees_mean=float(nees.mean()), nees_coverage_pct=float(100 * np.mean(nees <= T.PF.CHI2_2_95)))
    nis = [r["nis"] for r in recs if r.get("nis") is not None]
    out["nis_mean"] = float(np.mean(nis)) if nis else None
    out["nis_median"] = float(np.median(nis)) if nis else None
    dec = {}
    for r in recs:
        dec[r["decision"]] = dec.get(r["decision"], 0) + 1
    tot = sum(dec.values()) or 1
    out["decisions_pct"] = {k: round(100 * v / tot, 1) for k, v in sorted(dec.items())}
    out["decisions_n"] = dec
    out["reacquired_events"] = [round(r["_t"] - recs[0]["_t"], 1) for r in recs if r.get("event") == "reacquired"]
    st = {}
    for s in samples:
        st[s[4]] = st.get(s[4], 0) + 1
    out["status_pct"] = {k: round(100 * v / max(len(samples), 1), 1) for k, v in st.items()}
    acq = [r["_t"] for r in recs if r.get("event") == "acquired"]
    out["time_to_first_estimate_s"] = round(acq[0] - recs[0]["_t"], 1) if acq and recs else None
    return out


def score_moving(samples, path, t_from):
    """Lag and jitter against a moving truth."""
    moving, stopped = [], []
    for t, x, y, cov, st, r95, ev in samples:
        if x is None or t < t_from:
            continue
        q = path.at(t)
        v, ph = path.vel(t)
        e = np.array([x - q[0], y - q[1]])
        sp = float(np.hypot(*v))
        if ph == "drive" and sp > 0.05:
            u = v / sp
            moving.append((float(e @ u), float(-e[0] * u[1] + e[1] * u[0]), sp, float(np.hypot(*e))))
        elif ph == "stop":
            stopped.append(float(np.hypot(*e)))
    out = {}
    if moving:
        M = np.array(moving)
        out["moving"] = {"n": len(M), "along_median_m": float(np.median(M[:, 0])),
                         "lag_s": float(-np.median(M[:, 0] / M[:, 2])),
                         "cross_jitter_m": float(np.std(M[:, 1])), "err_median_m": float(np.median(M[:, 3])),
                         "err95_m": float(np.percentile(M[:, 3], 95))}
    if stopped:
        S = np.array(stopped)
        out["stopped"] = {"n": len(S), "err_median_m": float(np.median(S)), "err95_m": float(np.percentile(S, 95))}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--day", required=True)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--mode", choices=("normal", "brush", "jump", "dropout"), default="normal")
    ap.add_argument("--preset", default="slow_rov")
    ap.add_argument("--tuning", default=None)
    ap.add_argument("--set", action="append", help="name=value parameter override")
    ap.add_argument("--fit", default=None, help="pinger_fit.json (default <day>/pinger_fit.json)")
    ap.add_argument("--no-fit-geometry", action="store_true", help="do not apply the fit's geometry")
    ap.add_argument("--p", default=None, help="x,y of the still pinger (default: the fit's p of the run's frame)")
    ap.add_argument("--at", type=float, default=None, help="s from the run start (jump, dropout); default mid-run")
    ap.add_argument("--gap", type=float, default=10.0, help="dropout length, s")
    ap.add_argument("--jump-m", type=float, default=15.0)
    ap.add_argument("--near", type=float, default=3.0, help="m: 'arrived' after a jump / recovered after a dropout")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--settle", type=float, default=30.0, help="s after acquisition not scored (normal)")
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    day = T.day_dir(a.day)
    fit = T.read_fit(a.fit or os.path.join(day, "pinger_fit.json"))
    params = T.load_param_set(a.preset, a.tuning, T.parse_sets(a.set), None if a.no_fit_geometry else fit)
    print(f"parameter set {params.hash} (preset {params.preset}); geometry "
          + ", ".join(f"{k} {params.values[k]}" for k in T.GEOMETRY))
    runs = L.assign_groups([L.load(p) for p in a.runs])
    results = []
    for run in runs:
        if a.p:
            p = np.array([float(v) for v in a.p.split(",")])
        elif fit and any(g["group"] == run.group for g in fit["pinger"]):
            p = T.fit_pinger_xy(fit, run.group)
        else:
            Z = []
            print(f"  {run.name}: no fit p for its frame; using a robust centre of its fixes")
            buf = run.pose_buffer()
            flt = T.PF.PingerFilter(params.values)
            for f in run.fixes(params.values["source"]):
                if not f.invalid:
                    z = T.world_point_lib(flt, buf, f, params.values["latency_s"], params.values["mount_yaw_deg"],
                                          params.values["y_sign"], (params.values["lever_x_m"], params.values["lever_y_m"]))
                    if z is not None:
                        Z.append(z)
            p, _ = T.robust_center(np.array(Z))
        t0, t1 = run.span()
        at = t0 + (a.at if a.at is not None else 0.5 * (t1 - t0))
        res = {"run": run.name, "kind": run.kind, "p": p.tolist(), "mode": a.mode}
        if a.mode == "normal":
            recs, samples = replay(run, params)
            first = next((s[0] for s in samples if s[1] is not None), None)
            res["score"] = score_static(samples, recs, p, None if first is None else first + a.settle)
            # offline = live? (only meaningful with the same parameter set)
            live_hashes = {c.get("hash") for c in run.cfg if c.get("ok")}
            if run.est:
                live = [e for e in run.est if e.get("x") is not None]
                if live:
                    le = live[-1]
                    off = next((s for s in reversed(samples) if s[1] is not None and s[0] <= le["_t"]), None)
                    res["live_vs_offline"] = {
                        "live_hashes": sorted(h for h in live_hashes if h), "offline_hash": params.hash,
                        "same_params": params.hash in live_hashes,
                        "last_live_xy": [le["x"], le["y"]],
                        "offline_xy_then": None if off is None else [off[1], off[2]],
                        "diff_m": None if off is None else float(math.hypot(off[1] - le["x"], off[2] - le["y"])),
                        "live_score": score_static([(e["_t"], e["x"], e["y"], e["cov"], e["status"], e["r95"],
                                                     e.get("event")) for e in live], run.pfix, p,
                                                   None if first is None else first + a.settle)}
        elif a.mode == "brush":
            path = RobotPath(p, t0 + 5.0, t1, seed=a.seed)
            moved = move_target(run, params, p, path)
            recs, samples = replay(moved, params)
            first = next((s[0] for s in samples if s[1] is not None), None)
            res["fixes_moved"] = moved.moved
            res["robot_path_m"] = float(np.sum(np.hypot(*np.diff(path.xy, axis=0).T)))
            res["score"] = score_moving(samples, path, (first or t0) + a.settle)
            res["decisions"] = score_static(samples, recs, p)["decisions_pct"]
        elif a.mode == "jump":
            base_recs, base_samples = replay(run, params)
            false_jumps = [r["_t"] - t0 for r in base_recs if r.get("event") == "reacquired"]
            path = RobotPath.still(p, t0, t1, jump_at=at, jump_m=a.jump_m, seed=a.seed)
            moved = move_target(run, params, p, path)
            recs, samples = replay(moved, params)
            newp = p + path.jump
            ev = [r["_t"] for r in recs if r.get("event") == "reacquired" and r["_t"] >= at]
            arrive = next((s[0] for s in samples if s[0] >= at and s[1] is not None
                           and math.hypot(s[1] - newp[0], s[2] - newp[1]) <= a.near), None)
            res.update(jump_at_s=at - t0, jump_xy=path.jump.tolist(),
                       time_to_reacquire_s=None if not ev else ev[0] - at,
                       time_to_within_near_s=None if arrive is None else arrive - at,
                       near_m=a.near, false_jumps_on_still_data_s=false_jumps,
                       decisions_after=score_static([s for s in samples if s[0] >= at],
                                                    [r for r in recs if r["_t"] >= at], newp)["decisions_pct"])
        else:   # dropout
            recs, samples = replay(run, params, drop=(at, at + a.gap))
            before = [r for r in recs if r["_t"] < at and r["decision"] in ("accepted", "downweighted", "reinit")]
            last_upd = before[-1]["_t"] if before else None
            def first_status(name, after):
                return next((s[0] for s in samples if s[0] >= after and s[4] == name), None)
            co = first_status("coasting", at)
            stl = first_status("stale", at)
            after = [r for r in recs if r["_t"] >= at + a.gap]
            back = next((r["_t"] for r in after if r["decision"] in ("accepted", "downweighted", "reinit")), None)
            trk = first_status("tracking", at + a.gap)
            pre = score_static([s for s in samples if at - 60 <= s[0] < at], [], p)
            pre95 = pre.get("err95_m", a.near)
            rec_t = next((s[0] for s in samples if back and s[0] >= back and s[1] is not None
                          and math.hypot(s[1] - p[0], s[2] - p[1]) <= max(pre95, a.near)), None)
            pv = params.values
            res.update(gap=[at - t0, at - t0 + a.gap], last_update_before_s=None if last_upd is None else last_upd - t0,
                       coasting_after_last_update_s=None if (co is None or last_upd is None) else co - last_upd,
                       stale_after_last_update_s=None if (stl is None or last_upd is None) else stl - last_upd,
                       expected={"coast_after_s": pv["coast_after_s"], "stale_timeout_s": pv["stale_timeout_s"],
                                 "resolution_s": 0.1},
                       first_update_after_gap_s=None if back is None else back - (at + a.gap),
                       tracking_after_gap_s=None if trk is None else trk - (at + a.gap),
                       error_back_within_s=None if rec_t is None else rec_t - (at + a.gap),
                       pre_gap_err95_m=pre95)
        results.append(res)
        print(json.dumps(res, indent=1, default=float)[:3000])
    label = a.label or params.hash
    path = T.write_json(os.path.join(day, f"replay_{a.mode}_{label}.json"),
                        {"schema": "pinger_field_replay/1", "mode": a.mode, "param_hash": params.hash,
                         "preset": params.preset, "params": params.values, "results": results,
                         "provenance": T.provenance()})
    print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
