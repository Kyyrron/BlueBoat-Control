#!/usr/bin/env python3
"""Measure the USBL noise with the geometry fixed (from pinger_fit.json).

    /usr/bin/python3 noise.py --day <day> RUN [RUN ...] [--fit <day>/pinger_fit.json]

Each fix is placed with the library (map_fix + PoseBuffer at t_rx - latency);
its residual to the still pinger p (the fit's p for that frame group, else a
robust centre of the run) is split along and across the line of sight. Fits:
  sigma_par  = a + b * rho            over range bins (robust sigma per bin)
  sigma_perp / rho, in degrees        overall and per range bin
  (sigma_perp/rho)^2 = s_ang^2 + sigma_time^2 * omega^2   over yaw-rate bins
Also: lag-1 autocorrelation and the effective number of independent fixes,
how well Water Linked's std predicts the real error, residuals by
receivers_valid and position_valid, and the share of wild fixes.
Writes <day>/noise.json (with suggested parameter values) and noise.png.
"""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pftools as T            # noqa: E402
import load as L               # noqa: E402
import fit_geometry as FG      # noqa: E402

MAD = 1.4826


def rstd(v):
    v = np.asarray(v)
    return float(MAD * np.median(np.abs(v - np.median(v)))) if len(v) else float("nan")


def residuals(run, params, geo, p_xy, trim_start, relaxed):
    """Per-fix residual table of one run (library mapping)."""
    vals = dict(params.values, **geo)
    if relaxed:
        vals.update(require_position_valid=False, min_receivers=0)
    prm = T.PP.Params(T.PP.validate(vals), "custom")
    buf, fixes = FG.select_fixes(run, prm, trim_start, 0.0, geo["latency_s"])
    filt = T.PF.PingerFilter(prm.values)
    rows = []
    for f in fixes:
        bx, by, depth, rho = filt.map_fix(f.a)
        pose = buf.at(f.t_rx - geo["latency_s"], T.PF.MAX_POSE_EXTRAP_S, T.PF.MAX_POSE_GAP_S)
        if pose is None:
            continue
        x, y, yaw, rate = pose
        c, s = math.cos(yaw), math.sin(yaw)
        z = np.array([x + c * bx - s * by, y + s * bx + c * by])
        rows.append((f.t_rx, x, y, yaw, rate, rho, z[0], z[1], f.std if f.std is not None else np.nan,
                     -1 if f.receivers_valid is None else f.receivers_valid,
                     -1 if f.position_valid is None else int(bool(f.position_valid))))
    R = np.array(rows) if rows else np.zeros((0, 11))
    if p_xy is None and len(R):
        p_xy, _ = T.robust_center(R[:, 6:8])
    if len(R):
        dx, dy = p_xy[0] - R[:, 1], p_xy[1] - R[:, 2]
        n = np.hypot(dx, dy)
        ux, uy = dx / n, dy / n
        ex, ey = R[:, 6] - p_xy[0], R[:, 7] - p_xy[1]
        par = ex * ux + ey * uy
        perp = -ex * uy + ey * ux
    else:
        par = perp = np.zeros(0)
    return {"t": R[:, 0], "rho": R[:, 5], "omega": R[:, 4], "par": par, "perp": perp,
            "std": R[:, 8], "rv": R[:, 9], "pv": R[:, 10], "p": p_xy, "run": run.name}


def lag1(v):
    v = np.asarray(v, float)
    if len(v) < 10:
        return float("nan")
    v = v - np.median(v)
    s = rstd(v)
    v = np.clip(v, -3 * s, 3 * s)
    return float(np.corrcoef(v[:-1], v[1:])[0, 1])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--day", required=True)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--fit", default=None, help="pinger_fit.json (default <day>/pinger_fit.json)")
    ap.add_argument("--preset", default="slow_rov")
    ap.add_argument("--set", action="append", help="name=value (geometry or validity) override")
    ap.add_argument("--trim-start", type=float, default=20.0)
    ap.add_argument("--bin-m", type=float, default=2.5)
    ap.add_argument("--min-bin", type=int, default=30)
    ap.add_argument("--wild-sigma", type=float, default=5.0)
    ap.add_argument("--out", default="noise.json")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    day = T.day_dir(a.day)
    fit = T.read_fit(a.fit or os.path.join(day, "pinger_fit.json"))
    params = T.load_param_set(a.preset, None, T.parse_sets(a.set), fit)
    geo = {k: params.values[k] for k in T.GEOMETRY}
    print(f"geometry: {geo}" + ("  (from the fit)" if fit else "  (NO fit file: defaults)"))
    runs = L.assign_groups([L.load(p) for p in a.runs])
    tabs, tabs_relaxed = [], []
    for r in runs:
        p_xy = T.fit_pinger_xy(fit, r.group) if fit and any(g["group"] == r.group for g in fit["pinger"]) else None
        tab = residuals(r, params, geo, p_xy, a.trim_start, relaxed=False)
        tabs.append(tab)
        tabs_relaxed.append(residuals(r, params, geo, tab["p"], a.trim_start, relaxed=True))
        print(f"  {r.name}: {len(tab['t'])} fixes, p = {np.round(tab['p'], 2).tolist()}"
              + ("" if p_xy is not None else " (robust centre of the run: no fit p for its frame)"))
    cat = {k: np.concatenate([t[k] for t in tabs]) for k in ("rho", "omega", "par", "perp", "std", "rv", "pv")}
    n = len(cat["rho"])
    if n < 50:
        print("too few fixes")
        return 1
    s_par_all, s_perp_all = rstd(cat["par"]), rstd(cat["perp"] / cat["rho"])
    rr = np.hypot(cat["par"] / max(s_par_all, 1e-6), cat["perp"] / np.maximum(cat["rho"] * s_perp_all, 1e-6))
    wild = rr > a.wild_sigma
    good = ~wild

    # ---- range bins
    edges = np.arange(0.0, cat["rho"].max() + a.bin_m, a.bin_m)
    bins = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = good & (cat["rho"] >= lo) & (cat["rho"] < hi)
        if m.sum() >= a.min_bin:
            bins.append({"rho_lo": float(lo), "rho_hi": float(hi), "n": int(m.sum()),
                         "rho_mean": float(cat["rho"][m].mean()),
                         "sigma_par_m": rstd(cat["par"][m]), "bias_par_m": float(np.median(cat["par"][m])),
                         "sigma_perp_m": rstd(cat["perp"][m]), "bias_perp_m": float(np.median(cat["perp"][m])),
                         "sigma_perp_deg": float(np.degrees(rstd(cat["perp"][m] / cat["rho"][m])))})
    lin = None
    if len(bins) >= 2:
        X = np.array([[1.0, b["rho_mean"]] for b in bins])
        y = np.array([b["sigma_par_m"] for b in bins])
        w = np.sqrt([b["n"] for b in bins])
        coef, *_ = np.linalg.lstsq(X * w[:, None], y * w, rcond=None)
        lin = {"range_floor_m": float(max(coef[0], 0.0)), "range_k": float(max(coef[1], 0.0)), "raw": coef.tolist()}
    elif len(bins) == 1:
        lin = {"range_floor_m": None, "range_k": float(bins[0]["sigma_par_m"] / bins[0]["rho_mean"]),
               "note": "one range bin only: sigma_par / rho given as range_k"}

    # ---- across-track angle against yaw rate
    om_edges = [0.0, 0.02, 0.05, 0.1, 0.15, 0.25, 10.0]
    om_bins = []
    ang = cat["perp"] / cat["rho"]
    for lo, hi in zip(om_edges[:-1], om_edges[1:]):
        m = good & (np.abs(cat["omega"]) >= lo) & (np.abs(cat["omega"]) < hi)
        if m.sum() >= a.min_bin:
            om_bins.append({"omega_lo": lo, "omega_hi": hi, "n": int(m.sum()),
                            "omega2_mean": float(np.mean(cat["omega"][m] ** 2)),
                            "var_angle": rstd(ang[m]) ** 2, "sigma_angle_deg": float(np.degrees(rstd(ang[m])))})
    # ---- correlation (needed for the uncertainty of the variances below)
    l1 = {"par": float(np.nanmean([lag1(t["par"]) for t in tabs])),
          "perp": float(np.nanmean([lag1(t["perp"]) for t in tabs]))}
    r1 = max(l1["par"], l1["perp"])
    corr = (1 - r1) / (1 + r1) if np.isfinite(r1) and -1 < r1 < 1 else 1.0
    timefit = None
    if len(om_bins) >= 2:
        # var of a robust variance estimate ~ 2 var^2 / n_eff; WLS with those weights
        X = np.array([[1.0, b["omega2_mean"]] for b in om_bins])
        y = np.array([b["var_angle"] for b in om_bins])
        se = np.array([b["var_angle"] * math.sqrt(2.0 / max(b["n"] * corr, 2.0)) for b in om_bins])
        W = 1.0 / se ** 2
        cov = np.linalg.inv(X.T @ (W[:, None] * X))
        coef = cov @ (X.T @ (W * y))
        slope, slope_se = float(coef[1]), float(math.sqrt(cov[1, 1]))
        timefit = {"sigma_angle_deg_at_rest": float(np.degrees(math.sqrt(max(coef[0], 0.0)))),
                   "slope": slope, "slope_se": slope_se, "resolved": bool(slope > 2 * slope_se),
                   "sigma_time_s": float(math.sqrt(max(slope, 0.0))) if slope > 2 * slope_se else None,
                   "sigma_time_s_upper95": float(math.sqrt(max(slope + 2 * slope_se, 0.0))),
                   "read": "resolved false: the spread does not grow measurably with the yaw rate; "
                           "sigma_time_s is below the upper bound (keep the current value if it is below it)"}
    else:
        timefit = {"note": "the yaw rate never varied enough (needs turns): sigma_time_s not measured"}

    n_eff = n * (1 - r1) / (1 + r1) if np.isfinite(r1) and r1 > -1 else float("nan")

    # ---- Water Linked std
    wl = {"note": "no std field in these fixes"}
    ms = good & np.isfinite(cat["std"])
    if ms.sum() >= 30:
        err = np.hypot(cat["par"][ms], cat["perp"][ms])
        sd = cat["std"][ms]
        q = np.quantile(sd, [0, 0.25, 0.5, 0.75, 1.0])
        rows = []
        for lo, hi in zip(q[:-1], q[1:]):
            m = (sd >= lo) & (sd <= hi)
            if m.sum() >= 10:
                rows.append({"std_lo": float(lo), "std_hi": float(hi), "n": int(m.sum()),
                             "std_mean": float(sd[m].mean()), "err_rms_2d_m": float(np.sqrt(np.mean(err[m] ** 2))),
                             "err_median_2d_m": float(np.median(err[m]))})
        from scipy.stats import spearmanr
        wl = {"spearman_err_vs_std": float(spearmanr(err, sd).correlation),
              "median_err_over_std": float(np.median(err / sd)),
              "rstd_perp_over_std": float(rstd(cat["perp"][ms] / sd)),
              "rstd_par_over_std": float(rstd(cat["par"][ms] / sd)),
              "by_std_quartile": rows,
              "read": "spearman near 0: std does not rank the errors; median err/std >> 1: std is optimistic"}

    # ---- by validity flags (relaxed selection: every fix the filter would see)
    rel = {k: np.concatenate([t[k] for t in tabs_relaxed]) for k in ("rho", "par", "perp", "rv", "pv")}
    flags = {}
    for key, col in (("receivers_valid", "rv"), ("position_valid", "pv")):
        out = {}
        for v in np.unique(rel[col]):
            m = rel[col] == v
            e = np.hypot(rel["par"][m], rel["perp"][m])
            out[str(int(v)) if v >= 0 else "absent"] = {
                "n": int(m.sum()), "median_err_m": float(np.median(e)), "p95_err_m": float(np.percentile(e, 95)),
                "wild_pct": float(100 * np.mean(e > a.wild_sigma * max(s_par_all, 0.3)))}
        flags[key] = out

    sh = params.values["sigma_heading_deg"]
    s_ang = timefit.get("sigma_angle_deg_at_rest", float(np.degrees(s_perp_all)))
    suggest = {"range_floor_m": lin and lin.get("range_floor_m"), "range_k": lin and lin.get("range_k"),
               "sigma_bearing_deg": float(math.sqrt(max(s_ang ** 2 - sh ** 2, 0.01))),
               "sigma_time_s": timefit.get("sigma_time_s"),
               "sigma_time_s_upper95": timefit.get("sigma_time_s_upper95"),
               "note": (f"sigma_bearing_deg = sqrt(angle^2 - sigma_heading_deg^2) with sigma_heading_deg {sh}. "
                        f"Fixes are correlated (lag-1 {r1:.2f}): a filter fed every fix is overconfident by about "
                        f"x{math.sqrt((1 + r1) / max(1 - r1, 1e-3)):.2f} in sigma unless the noise is inflated.")}
    out = {"schema": "pinger_field_noise/1", "geometry": geo, "fixes": n,
           "wild_pct": float(100 * wild.mean()), "wild_sigma": a.wild_sigma,
           "overall": {"sigma_par_m": s_par_all, "sigma_perp_deg": float(np.degrees(s_perp_all)),
                       "bias_par_m": float(np.median(cat["par"][good])), "bias_perp_m": float(np.median(cat["perp"][good]))},
           "range_bins": bins, "sigma_par_fit": lin, "yaw_rate_bins": om_bins, "sigma_time_fit": timefit,
           "lag1": l1, "n_effective": n_eff, "water_linked_std": wl, "by_flags": flags,
           "suggested": suggest, "runs": [t["run"] for t in tabs],
           "p_used": {t["run"]: np.round(t["p"], 3).tolist() for t in tabs}, "provenance": T.provenance()}
    path = T.write_json(os.path.join(day, a.out), out)

    print(f"\n{n} fixes, wild (> {a.wild_sigma:g} sigma) {100 * wild.mean():.1f} %")
    print(f"overall: sigma_par {s_par_all:.2f} m, sigma_perp {np.degrees(s_perp_all):.1f} deg, "
          f"bias par {out['overall']['bias_par_m']:+.2f} m, perp {out['overall']['bias_perp_m']:+.2f} m")
    print(" range bin     n   sigma_par  sigma_perp  (deg)")
    for b in bins:
        print(f" {b['rho_lo']:4.1f}-{b['rho_hi']:4.1f} {b['n']:5d}   {b['sigma_par_m']:6.2f} m  "
              f"{b['sigma_perp_m']:6.2f} m  {b['sigma_perp_deg']:5.1f}")
    print(f"sigma_par fit: {lin}")
    print(f"yaw-rate fit:  {timefit}")
    print(f"lag-1: {l1}, effective independent fixes {n_eff:.0f} of {n}")
    print(f"Water Linked std: { {k: v for k, v in wl.items() if k != 'by_std_quartile'} }")
    for k, v in flags.items():
        print(f"by {k}: " + ", ".join(f"{kk}: n {vv['n']} med {vv['median_err_m']:.2f} m p95 {vv['p95_err_m']:.2f} m"
                                      for kk, vv in v.items()))
    print(f"suggested: {suggest}")
    print(f"wrote {path}")
    if not a.no_plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
        ax[0].plot(cat["rho"][good], np.abs(cat["par"][good]), ".", ms=2, alpha=0.3)
        if bins:
            ax[0].plot([b["rho_mean"] for b in bins], [b["sigma_par_m"] for b in bins], "o-", label="robust sigma")
        if lin and lin.get("range_floor_m") is not None:
            rr_ = np.linspace(0, cat["rho"].max(), 50)
            ax[0].plot(rr_, lin["range_floor_m"] + lin["range_k"] * rr_, "k--", label="a + b rho")
        ax[0].set_ylim(0, max(3 * s_par_all, 1))
        ax[0].set_xlabel("range (m)")
        ax[0].set_title("|along-LOS residual|")
        ax[0].legend()
        ax[1].plot(cat["rho"][good], np.degrees(np.abs(ang[good])), ".", ms=2, alpha=0.3)
        if bins:
            ax[1].plot([b["rho_mean"] for b in bins], [b["sigma_perp_deg"] for b in bins], "o-")
        ax[1].set_ylim(0, 4 * np.degrees(s_perp_all))
        ax[1].set_xlabel("range (m)")
        ax[1].set_title("|across-LOS residual| (deg)")
        if om_bins:
            ax[2].plot([math.degrees(math.sqrt(b["omega2_mean"])) for b in om_bins],
                       [b["sigma_angle_deg"] for b in om_bins], "o-")
        ax[2].set_xlabel("|yaw rate| (deg/s)")
        ax[2].set_title("across-LOS sigma vs yaw rate")
        fig.tight_layout()
        fig.savefig(os.path.join(day, os.path.splitext(a.out)[0] + ".png"), dpi=90)
    return 0


if __name__ == "__main__":
    sys.exit(main())
