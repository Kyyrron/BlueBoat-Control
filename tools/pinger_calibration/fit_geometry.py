#!/usr/bin/env python3
"""Fit the USBL geometry from calibration runs around a STILL pinger.

    /usr/bin/python3 fit_geometry.py --day <day> RUN [RUN ...] [--fit-lever] [--boot 200]

Unknowns: latency_s, mount_yaw_deg, y_sign (both tried) and the pinger position
p (always free; one p per session frame, i.e. per origin sidecar). The lever
arm stays 0 unless --fit-lever. Each fix is placed with the library
(fix_from_json -> PingerFilter.map_fix, PoseBuffer.at at t_rx - latency); the
cost is a Huber sum of the distances of the world points to p (--delta, m).
A coarse grid first (latency x mount x y_sign), then Nelder-Mead. The grid and
the bootstrap use a numpy copy of the same maths, checked against the library
(max difference printed; must be < 1e-6 m).

Uncertainty: bootstrap over laps (a lap = 360 deg of accumulated turning;
60 s blocks when a run turns less than 3 laps), resampled within each run.

Turn check: the bearing offset seen from the boat (measured - predicted from
p), separately for fixes in left and right turns. Mean = mount rotation;
half-difference / turn rate = latency error of the latency used. Also a
regression on the predicted bearing rate (rotation + translation terms).

Use runs 2 (circle) and 3 (figure eight). A still boat (run 1) carries no
information on latency or mount and only adds the noise floor.
Writes <day>/pinger_fit.json and <day>/pinger_fit.png.
"""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pftools as T  # noqa: E402
import load as L     # noqa: E402

EARTH_R = 6378137.0


def select_fixes(run, params, trim_start, trim_end, latency_max):
    """Valid, de-duplicated raw fixes with a pose at every latency in the grid
    (the filter's own validity rules: position_valid, min_receivers, range)."""
    buf = run.pose_buffer()
    if len(buf.t) < 2:
        return buf, []
    t0, t1 = buf.t[0] + trim_start, buf.t[-1] - trim_end
    p = params.values
    filt = T.PF.PingerFilter(p)
    out, last = [], None
    for f in run.fixes(p["source"]):
        if f.invalid or f.key == last:
            continue
        last = f.key
        if p["require_position_valid"] and f.position_valid is False:
            continue
        if f.receivers_valid is not None and f.receivers_valid < p["min_receivers"]:
            continue
        rho = filt.map_fix(f.a)[3]
        if not (p["min_range_m"] <= rho <= p["max_range_m"]):
            continue
        if not (t0 + latency_max <= f.t_rx <= t1):
            continue
        if buf.at(f.t_rx - latency_max, 0.0, T.PF.MAX_POSE_GAP_S) is None or \
                buf.at(f.t_rx, T.PF.MAX_POSE_EXTRAP_S, T.PF.MAX_POSE_GAP_S) is None:
            continue
        out.append(f)
    return buf, out


def laps(buf, fixes, min_laps=3, block_s=60.0):
    """Lap index of each fix (360 deg of accumulated |turn|), or 60 s blocks."""
    t = np.asarray(buf.t)
    yaw = np.asarray(buf.yaw)
    turn = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(yaw)))])
    tf = np.array([f.t_rx for f in fixes])
    acc = np.interp(tf, t, turn)
    lap = np.floor(acc / (2 * np.pi)).astype(int)
    if lap.max(initial=0) + 1 >= min_laps:
        return lap, "lap (360 deg)"
    return np.floor((tf - tf[0]) / block_s).astype(int), f"{block_s:.0f} s block"


class Problem:
    """All selected fixes of all runs, arranged for fast cost evaluation."""

    def __init__(self, runs, params, args):
        self.groups = sorted({r.group for r in runs})
        self.items = []                 # per run: dict
        for r in runs:
            buf, fx = select_fixes(r, params, args.trim_start, args.trim_end, args.latency_max)
            if len(fx) < 20:
                print(f"  {r.name}: only {len(fx)} usable fixes, skipped")
                continue
            lap, lap_kind = laps(buf, fx)
            self.items.append({"run": r, "buf": buf, "P": T.pose_arrays(buf), "fixes": fx,
                               "A": np.array([f.a for f in fx]), "t": np.array([f.t_rx for f in fx]),
                               "g": self.groups.index(r.group), "lap": lap, "lap_kind": lap_kind})
        self.delta = args.delta

    def world(self, it, lat, mount, ys, lever, idx=None):
        A, t = (it["A"], it["t"]) if idx is None else (it["A"][idx], it["t"][idx])
        Z, ok = T.world_points_vec(it["P"], t, A, lat, mount, ys, lever)
        return Z

    def cost(self, lat, mount, ys, lever=(0.0, 0.0), sel=None, centres=None):
        """Huber cost (sum over groups) and the per-group centres."""
        Zg = {g: [] for g in range(len(self.groups))}
        for k, it in enumerate(self.items):
            idx = None if sel is None else sel[k]
            if idx is not None and len(idx) == 0:
                continue
            Zg[it["g"]].append(self.world(it, lat, mount, ys, lever, idx))
        total, cs = 0.0, {}
        for g, parts in Zg.items():
            if not parts:
                continue
            Z = np.vstack(parts)
            c, val = T.robust_center(Z, self.delta, start=None if centres is None else centres.get(g))
            total += val
            cs[g] = c
        return total, cs


def refine(prob, x0, ys, fit_lever, sel=None, centres=None):
    from scipy.optimize import minimize

    def f(x):
        lat, mount = x[0], float(T.wrap(np.radians(x[1])) * 180 / np.pi)
        if not (0.0 <= lat <= LAT_MAX[0]):
            return 1e12
        lever = (x[2], x[3]) if fit_lever else (0.0, 0.0)
        return prob.cost(lat, mount, ys, lever, sel, centres)[0]
    x0 = list(x0) + ([0.0, 0.0] if fit_lever and len(x0) == 2 else [])
    res = minimize(f, x0, method="Nelder-Mead",
                   options={"xatol": 1e-3, "fatol": 1e-6, "maxiter": 600,
                            "initial_simplex": None})
    x = np.array(res.x, float)
    x[1] = float(np.degrees(T.wrap(np.radians(x[1]))))
    return x, res.fun


LAT_MAX = [5.0]


def residual_stats(prob, lat, mount, ys, lever, centres):
    d = []
    for it in prob.items:
        Z = prob.world(it, lat, mount, ys, lever)
        c = centres[it["g"]]
        d.append(np.hypot(Z[:, 0] - c[0], Z[:, 1] - c[1]))
    d = np.concatenate(d)
    return {"n": int(len(d)), "median_m": float(np.median(d)), "p68_m": float(np.percentile(d, 68)),
            "p95_m": float(np.percentile(d, 95)), "rms_m": float(np.sqrt(np.mean(d ** 2)))}


def turn_check(prob, lat_used, mount_fit, ys, lever, centres, omega_min):
    """Bearing offset (measured raw acoustic bearing - predicted from p) in
    left / right turns, with the pose at t_rx - lat_used."""
    rows = []
    for it in prob.items:
        P, A, t = it["P"], it["A"], it["t"]
        c = centres[it["g"]]
        bx, by = T.body_vec(A, 0.0, ys, lever)          # mount 0: raw acoustic bearing
        beta_m = np.arctan2(by, bx)

        def beta_pred(tt):
            x, y, w, _ = T.poses_at_vec(P, tt)
            dx, dy = c[0] - x, c[1] - y
            return np.arctan2(-np.sin(w) * dx + np.cos(w) * dy, np.cos(w) * dx + np.sin(w) * dy), w
        tu = t - lat_used
        bp, _ = beta_pred(tu)
        h = 0.25
        bp1, w1 = beta_pred(tu + h)
        bp0, w0 = beta_pred(tu - h)
        g = T.wrap(bp1 - bp0) / (2 * h)                  # predicted bearing rate
        om = (w1 - w0) / (2 * h)                        # yaw rate
        # offset = predicted - raw: + mount, + latency_error * g  (g ~ -yaw rate)
        rows.append(np.column_stack([T.wrap(bp - beta_m), g, om]))
    R = np.vstack(rows)
    d, g, om = R[:, 0], R[:, 1], R[:, 2]
    keep = np.abs(d) < np.radians(60)                    # gross outliers out of the angle statistics
    out = {"latency_used_s": lat_used, "omega_min_rad_s": omega_min, "n": int(keep.sum())}
    cls = {}
    for name, m in (("left", (om > omega_min) & keep), ("right", (om < -omega_min) & keep),
                    ("straight", (np.abs(om) <= omega_min) & keep)):
        if m.sum() >= 5:
            cls[name] = {"n": int(m.sum()), "offset_deg_median": float(np.degrees(np.median(d[m]))),
                         "offset_deg_mean": float(np.degrees(np.mean(d[m]))),
                         "turn_rate_deg_s": float(np.degrees(np.mean(om[m])))}
    out.update(cls)
    if "left" in cls and "right" in cls:
        dl, dr = math.radians(cls["left"]["offset_deg_median"]), math.radians(cls["right"]["offset_deg_median"])
        wl, wr = math.radians(cls["left"]["turn_rate_deg_s"]), math.radians(cls["right"]["turn_rate_deg_s"])
        e = (dr - dl) / (wl - wr)          # offset = mount - e * yaw_rate
        out["mount_from_turns_deg"] = float(math.degrees((dl + dr) / 2))
        out["latency_error_from_turns_s"] = float(e)
        out["latency_from_turns_s"] = float(lat_used + e)
    else:
        out["note"] = "left and right turns are both needed (figure eight) for the half-difference"
    # regression d = m + e*g (rotation and translation terms together)
    if keep.sum() >= 20 and np.std(g[keep]) > 1e-3:
        X = np.column_stack([np.ones(keep.sum()), g[keep]])
        coef, *_ = np.linalg.lstsq(X, d[keep], rcond=None)
        out["regression"] = {"mount_deg": float(np.degrees(coef[0])), "latency_error_s": float(coef[1]),
                             "latency_s": float(lat_used + coef[1])}
    return out


def profiles(prob, lat, mount, ys, lever, lat_max):
    """Fine cost profiles through the fit: latency (mount at fit), mount (latency at fit)."""
    ls = np.arange(0.0, lat_max + 1e-9, 0.05)
    ms = mount + np.arange(-30.0, 30.0 + 1e-9, 0.5)
    return {"latency_s": ls.tolist(), "profile_latency": [prob.cost(v, mount, ys, lever)[0] for v in ls],
            "mount_yaw_deg": ms.tolist(), "profile_mount": [prob.cost(lat, v, ys, lever)[0] for v in ms]}


def to_latlon(origin, x, y):
    if not origin or origin.get("latitude") is None:
        return None
    lat0, lon0 = float(origin["latitude"]), float(origin["longitude"])
    return [lat0 + math.degrees(y / EARTH_R), lon0 + math.degrees(x / (EARTH_R * math.cos(math.radians(lat0))))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--day", required=True)
    ap.add_argument("runs", nargs="+", help="run folders, bags or with-pinger CSVs")
    ap.add_argument("--preset", default="slow_rov")
    ap.add_argument("--tuning", default=None, help="tuning file for the validity settings (default: none)")
    ap.add_argument("--set", action="append", help="name=value override of a validity setting")
    ap.add_argument("--fit-lever", action="store_true", help="also fit lever_x_m / lever_y_m")
    ap.add_argument("--delta", type=float, default=1.5, help="Huber scale, m")
    ap.add_argument("--latency-max", type=float, default=4.0)
    ap.add_argument("--latency-step", type=float, default=0.2)
    ap.add_argument("--mount-range", type=float, default=180.0, help="deg; 180 = the whole circle")
    ap.add_argument("--mount-step", type=float, default=3.0)
    ap.add_argument("--trim-start", type=float, default=20.0, help="s dropped after the run start")
    ap.add_argument("--trim-end", type=float, default=0.0)
    ap.add_argument("--boot", type=int, default=200)
    ap.add_argument("--omega-min", type=float, default=0.05, help="rad/s: |yaw rate| counted as a turn")
    ap.add_argument("--current", default=None, help="tuning file of the geometry in force (to compare)")
    ap.add_argument("--out", default="pinger_fit.json")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    day = T.day_dir(a.day)
    params = T.load_param_set(a.preset, a.tuning, T.parse_sets(a.set))
    runs = L.assign_groups([L.load(p) for p in a.runs])
    print(f"Loaded {len(runs)} run(s): " + ", ".join(f"{r.name} [{r.kind}]" for r in runs))
    prob = Problem(runs, params, a)
    if not prob.items:
        print("No usable run.")
        return 1
    n_fix = sum(len(it["fixes"]) for it in prob.items)
    print(f"{n_fix} fixes in {len(prob.groups)} frame group(s)")

    # ---- library check of the vectorised maths
    worst = max(T.check_vec_against_lib(it["buf"], it["fixes"], 1.3, 7.0, -1, (0.2, -0.1)) for it in prob.items)
    print(f"vectorised vs library world points: max difference {worst:.2e} m")
    if worst > 1e-6:
        print("ABORT: the numpy copy disagrees with pinger_filter.py")
        return 2

    # ---- coarse grid
    LAT_MAX[0] = a.latency_max
    lats = np.arange(0.0, a.latency_max + 1e-9, a.latency_step)
    mounts = np.arange(-a.mount_range, a.mount_range + 1e-9, a.mount_step)
    if a.mount_range >= 180:
        mounts = mounts[mounts < 180]
    grid = {}
    best = None
    for ys in (1, -1):
        G = np.full((len(lats), len(mounts)), np.nan)
        for i, lat in enumerate(lats):
            for j, m in enumerate(mounts):
                G[i, j] = prob.cost(lat, m, ys)[0]
        grid[ys] = G
        i, j = np.unravel_index(np.nanargmin(G), G.shape)
        if best is None or G[i, j] < best[0]:
            best = (G[i, j], lats[i], mounts[j], ys)
    if a.mount_range < 180 and abs(abs(best[2]) - a.mount_range) < a.mount_step / 2:
        print(f"WARNING: best mount at the edge of the grid (+-{a.mount_range} deg): widen --mount-range")
    other = min(np.nanmin(grid[1]), np.nanmin(grid[-1])) / max(np.nanmin(grid[1]), np.nanmin(grid[-1]))
    print(f"grid best: latency {best[1]:.2f} s, mount {best[2]:+.1f} deg, y_sign {best[3]:+d} "
          f"(cost of the other y_sign x{1 / other:.2f})")
    ys = best[3]
    x, fval = refine(prob, [best[1], best[2]], ys, a.fit_lever)
    lat, mount = float(x[0]), float(x[1])
    lever = (float(x[2]), float(x[3])) if a.fit_lever else (0.0, 0.0)
    _, centres = prob.cost(lat, mount, ys, lever)
    print(f"refined:   latency {lat:.3f} s, mount {mount:+.2f} deg, lever {lever}")

    # ---- the library's own world points at the result (the reported residuals)
    worst = max(T.check_vec_against_lib(it["buf"], it["fixes"], lat, mount, ys, lever) for it in prob.items)
    res_fit = residual_stats(prob, lat, mount, ys, lever, centres)
    cur = T.load_param_set(a.preset, a.current).values if a.current else T.load_param_set(a.preset).values
    c_lat, c_m, c_ys = cur["latency_s"], cur["mount_yaw_deg"], cur["y_sign"]
    _, c_cent = prob.cost(c_lat, c_m, c_ys, (cur["lever_x_m"], cur["lever_y_m"]))
    res_cur = residual_stats(prob, c_lat, c_m, c_ys, (cur["lever_x_m"], cur["lever_y_m"]), c_cent)

    # ---- bootstrap over laps
    rng = np.random.default_rng(1)
    boots = []
    for b in range(a.boot):
        sel = []
        for it in prob.items:
            ids = np.unique(it["lap"])
            pick = rng.choice(ids, size=len(ids), replace=True)
            sel.append(np.concatenate([np.nonzero(it["lap"] == k)[0] for k in pick]))
        xb, _ = refine(prob, [lat, mount], ys, a.fit_lever, sel, centres)
        _, cb = prob.cost(xb[0], xb[1], ys, (xb[2], xb[3]) if a.fit_lever else (0.0, 0.0), sel, centres)
        boots.append(list(xb) + [v for g in range(len(prob.groups)) for v in cb.get(g, [np.nan, np.nan])])
    boots = np.array(boots) if boots else np.zeros((0, 2))

    def ci(col):
        if len(boots) < 10:
            return None
        v = boots[:, col]
        v = v[np.isfinite(v)]
        return {"std": float(np.std(v)), "p2_5": float(np.percentile(v, 2.5)), "p97_5": float(np.percentile(v, 97.5))}

    npar = 4 if a.fit_lever else 2
    tc_fit = turn_check(prob, lat, mount, ys, lever, centres, a.omega_min)
    tc_cur = turn_check(prob, c_lat, mount, ys, lever, centres, a.omega_min)

    pingers = []
    for g, name in enumerate(prob.groups):
        if g not in centres:
            continue
        origin = next((it["run"].origin for it in prob.items if it["g"] == g), None)
        xy = centres[g]
        pingers.append({"group": name, "xy": [float(xy[0]), float(xy[1])],
                        "latlon": to_latlon(origin, xy[0], xy[1]),
                        "origin": origin,
                        "ci_x": ci(npar + 2 * g), "ci_y": ci(npar + 2 * g + 1),
                        "runs": [it["run"].name for it in prob.items if it["g"] == g]})
    geometry = {"latency_s": round(lat, 3), "mount_yaw_deg": round(mount, 2), "y_sign": int(ys),
                "lever_x_m": round(lever[0], 3), "lever_y_m": round(lever[1], 3)}
    out = {"schema": "pinger_field_fit/1", "geometry": geometry,
           "ci": {"latency_s": ci(0), "mount_yaw_deg": ci(1),
                  **({"lever_x_m": ci(2), "lever_y_m": ci(3)} if a.fit_lever else {})},
           "bootstrap": {"n": int(len(boots)),
                         "note": "lap bootstrap; on fake data it understated the seed-to-seed spread by ~25 % "
                                 "(latency 0.15 vs 0.19 s): read the ci as a lower bound",
                         "unit": sorted({it["lap_kind"] for it in prob.items}),
                         "laps_per_run": {it["run"].name: int(len(np.unique(it["lap"]))) for it in prob.items}},
           "y_sign_cost_ratio_other_over_best": float(1 / other),
           "pinger": pingers,
           "residuals_fit": res_fit, "residuals_current": res_cur,
           "current_geometry": {"latency_s": c_lat, "mount_yaw_deg": c_m, "y_sign": c_ys,
                                "lever_x_m": cur["lever_x_m"], "lever_y_m": cur["lever_y_m"]},
           "turn_check_at_fit": tc_fit, "turn_check_at_current_latency": tc_cur,
           "grid": profiles(prob, lat, mount, ys, lever, a.latency_max),
           "huber_delta_m": a.delta, "fixes": n_fix, "library_check_max_m": worst,
           "inputs": [{"name": it["run"].name, "kind": it["run"].kind, "path": it["run"].path,
                       "group": it["run"].group, "fixes": len(it["fixes"])} for it in prob.items],
           "settings": {k: params.values[k] for k in ("source", "require_position_valid", "min_receivers",
                                                      "min_range_m", "max_range_m")},
           "tuning_lines": [f"  {k}: {v}" for k, v in geometry.items()],
           "provenance": T.provenance()}
    path = T.write_json(os.path.join(day, a.out), out)
    print(f"\nlatency_s      {lat:.3f}   ci {out['ci']['latency_s']}")
    print(f"mount_yaw_deg  {mount:+.2f}   ci {out['ci']['mount_yaw_deg']}")
    print(f"y_sign         {ys:+d}      (other sign costs x{1 / other:.2f})")
    for pg in pingers:
        print(f"pinger [{pg['group']}]  xy {pg['xy'][0]:+.2f}, {pg['xy'][1]:+.2f}  latlon {pg['latlon']}")
    print(f"residual distance to p: fit median {res_fit['median_m']:.2f} m, 95 % {res_fit['p95_m']:.2f} m | "
          f"current geometry median {res_cur['median_m']:.2f} m, 95 % {res_cur['p95_m']:.2f} m")
    for k in ("left", "right", "straight"):
        if k in tc_fit:
            print(f"turn check ({k:8s}): offset {tc_fit[k]['offset_deg_median']:+6.2f} deg, "
                  f"rate {tc_fit[k]['turn_rate_deg_s']:+6.1f} deg/s, n {tc_fit[k]['n']}")
    for k in ("mount_from_turns_deg", "latency_from_turns_s", "note", "regression"):
        if k in tc_fit:
            print(f"  {k}: {tc_fit[k]}")
    print(f"wrote {path}")
    if not a.no_plot:
        plot(prob, out, (lat, mount, ys, lever), (c_lat, c_m, c_ys), centres, c_cent,
             os.path.join(day, os.path.splitext(a.out)[0] + ".png"))
    return 0


def plot(prob, out, fit, cur, centres, c_cent, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 4, figsize=(20, 5))
    for k, (geo, cen, title) in enumerate(((cur, c_cent, "current geometry"), (fit, centres, "fitted geometry"))):
        for it in prob.items:
            lever = geo[3] if len(geo) > 3 else (0.0, 0.0)
            Z = prob.world(it, geo[0], geo[1], geo[2], lever)
            c = cen[it["g"]]
            ax[k].plot(Z[:, 0] - c[0], Z[:, 1] - c[1], ".", ms=2, alpha=0.4, label=it["run"].name[:28])
        ax[k].set_aspect("equal")
        ax[k].set_xlim(-8, 8)
        ax[k].set_ylim(-8, 8)
        ax[k].grid(alpha=0.3)
        ax[k].set_title(f"{title}: L {geo[0]:.2f} s, mount {geo[1]:+.1f}, y {geo[2]:+d}")
        ax[k].set_xlabel("east - p (m)")
    ax[0].legend(fontsize=6)
    g = out["grid"]
    ax[2].plot(g["latency_s"], g["profile_latency"])
    ax[2].axvline(out["geometry"]["latency_s"], color="k", ls=":")
    ax[2].set_title("cost vs latency (mount at fit)")
    ax[3].plot(g["mount_yaw_deg"], g["profile_mount"])
    ax[3].axvline(out["geometry"]["mount_yaw_deg"], color="k", ls=":")
    ax[3].set_title("cost vs mount yaw (latency at fit)")
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    print(f"wrote {path}")


if __name__ == "__main__":
    sys.exit(main())
