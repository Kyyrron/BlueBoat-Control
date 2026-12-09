#!/usr/bin/env python3
"""Shared helpers of the pinger calibration tools (written 2026-12-03, in the repository since 2026-12-06).

Every mapping and filter computation goes through the repository's own
pinger_filter.py and pinger_params.py: those of THIS checkout (two folders up;
PINGER_LIB overrides the folder). Nothing here re-implements the
filter. The vectorised helpers below (`world_points_vec`) are a numpy copy of
PoseBuffer.at + map_fix + the world rotation, used only where the library would
be called millions of times (grid search, bootstrap); `check_vec_against_lib`
proves the copy equal to the library on the data at hand before it is trusted.
"""

import hashlib
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

CONTROL = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
LIB =os.environ.get("PINGER_LIB", os.path.join(CONTROL, "blueboat_control", "src", "_custom_libraries"))
if LIB not in sys.path:
    sys.path.insert(0, LIB)

import pinger_filter as PF          # noqa: E402  the repository's filter
import pinger_params as PP          # noqa: E402  the repository's parameters

DEFAULT_TUNING = os.path.expanduser("~/.config/blueboat_control/pinger_tuning.yaml")
GEOMETRY = ("latency_s", "mount_yaw_deg", "y_sign", "lever_x_m", "lever_y_m")


def day_dir(path):
    """The field day's folder, created if missing."""
    path = os.path.abspath(os.path.expanduser(path))
    os.makedirs(path, exist_ok=True)
    return path


def provenance():
    """Commits and library file hashes, written into every output."""
    def head(d):
        try:
            return subprocess.run(["git", "-C", d, "rev-parse", "--short", "HEAD"], capture_output=True,
                                  text=True, timeout=5).stdout.strip()
        except Exception:                                   # noqa: BLE001
            return None

    def sha(p):
        try:
            return hashlib.sha256(open(p, "rb").read()).hexdigest()[:12]
        except OSError:
            return None
    return {"control_commit": head(CONTROL), "lib": LIB,
            "pinger_filter_sha": sha(PF.__file__), "pinger_params_sha": sha(PP.__file__),
            "schema_sha": sha(PP.schema_path()), "written": time.strftime("%Y-%m-%d %H:%M:%S")}


def write_json(path, obj):
    tmp = path + ".part"
    with open(tmp, "w") as fh:
        json.dump(obj, fh, indent=1, default=_jsonable)
    os.replace(tmp, path)
    return path


def _jsonable(v):
    if isinstance(v, (np.floating, np.integer)):
        return v.item()
    if isinstance(v, np.ndarray):
        return v.tolist()
    raise TypeError(type(v))


def parse_sets(items):
    """['name=value', ...] -> {name: value} (YAML-typed)."""
    import yaml
    out = {}
    for it in items or []:
        k, _, v = it.partition("=")
        out[k.strip()] = yaml.safe_load(v)
    return out


def load_param_set(preset="slow_rov", tuning=None, overrides=None, fit=None):
    """defaults <- preset <- tuning file <- fit geometry <- overrides, through
    pinger_params.load_params (validated whole)."""
    ov = {}
    if fit:
        ov.update(fit_geometry_values(fit))
    ov.update(overrides or {})
    return PP.load_params(preset=preset, overrides=ov, yaml_path=tuning)


def read_fit(path):
    if path and os.path.isfile(path):
        with open(path) as fh:
            return json.load(fh)
    return None


def fit_geometry_values(fit):
    g = fit.get("geometry", fit)
    return {k: g[k] for k in GEOMETRY if k in g}


def fit_pinger_xy(fit, group=None):
    """The fitted pinger position (of `group`, else the last group)."""
    groups = fit.get("pinger", [])
    if not groups:
        return None
    if group is not None:
        for g in groups:
            if g["group"] == group:
                return np.array(g["xy"])
    return np.array(groups[-1]["xy"])


# ---------------------------------------------------------------------------
# geometry, vectorised (checked against the library)
# ---------------------------------------------------------------------------

def pose_arrays(buf):
    return (np.asarray(buf.t), np.asarray(buf.x), np.asarray(buf.y), np.asarray(buf.yaw))


def poses_at_vec(P, t):
    """Vector PoseBuffer.at for times inside the buffer (no extrapolation used
    here: callers drop fixes the library would refuse). Returns x, y, yaw, ok."""
    T, X, Y, W = P
    t = np.asarray(t, float)
    i1 = np.searchsorted(T, t, side="right")
    ok = (i1 >= 1) & (i1 < len(T))
    i1c = np.clip(i1, 1, len(T) - 1)
    i0 = i1c - 1
    span = T[i1c] - T[i0]
    ok &= span <= PF.MAX_POSE_GAP_S
    u = np.where(span > 0, (t - T[i0]) / np.where(span > 0, span, 1.0), 0.0)
    x = X[i0] + u * (X[i1c] - X[i0])
    y = Y[i0] + u * (Y[i1c] - Y[i0])
    w = W[i0] + u * (W[i1c] - W[i0])
    return x, y, w, ok


def body_vec(A, mount_deg, y_sign, lever=(0.0, 0.0)):
    d = math.radians(mount_deg)
    c, s = math.cos(d), math.sin(d)
    bx0, by0 = A[:, 0], y_sign * A[:, 1]
    return c * bx0 - s * by0 + lever[0], s * bx0 + c * by0 + lever[1]


def world_points_vec(P, t_rx, A, latency, mount_deg, y_sign, lever=(0.0, 0.0)):
    x, y, w, ok = poses_at_vec(P, t_rx - latency)
    bx, by = body_vec(A, mount_deg, y_sign, lever)
    c, s = np.cos(w), np.sin(w)
    return np.column_stack([x + c * bx - s * by, y + s * bx + c * by]), ok


def world_point_lib(filt, buf, fix, latency, mount_deg, y_sign, lever=(0.0, 0.0)):
    """One fix through the library: PingerFilter.map_fix + PoseBuffer.at."""
    filt.p.update(latency_s=latency, mount_yaw_deg=mount_deg, y_sign=y_sign,
                  lever_x_m=lever[0], lever_y_m=lever[1])
    bx, by, _depth, _rho = filt.map_fix(fix.a)
    pose = buf.at(fix.t_rx - latency, PF.MAX_POSE_EXTRAP_S, PF.MAX_POSE_GAP_S)
    if pose is None:
        return None
    x, y, yaw, _ = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([x + c * bx - s * by, y + s * bx + c * by])


def check_vec_against_lib(buf, fixes, latency, mount_deg, y_sign, lever=(0.0, 0.0), n=300):
    """Max |vectorised - library| world point over up to n fixes (metres)."""
    filt = PF.PingerFilter(PP.load_params().values)
    P = pose_arrays(buf)
    idx = np.linspace(0, len(fixes) - 1, min(n, len(fixes))).astype(int)
    A = np.array([fixes[i].a for i in idx])
    t = np.array([fixes[i].t_rx for i in idx])
    Z, ok = world_points_vec(P, t, A, latency, mount_deg, y_sign, lever)
    worst = 0.0
    for j, i in enumerate(idx):
        zl = world_point_lib(filt, buf, fixes[i], latency, mount_deg, y_sign, lever)
        if zl is None or not ok[j]:
            continue
        worst = max(worst, float(np.hypot(*(zl - Z[j]))))
    return worst


def robust_center(Z, delta=1.5, w=None, iters=30, start=None):
    """Huber M-estimate of a 2-D location (IRLS) and its cost."""
    if len(Z) == 0:
        return np.array([np.nan, np.nan]), np.inf
    p = np.median(Z, axis=0) if start is None else np.array(start, float)
    base = np.ones(len(Z)) if w is None else w
    for _ in range(iters):
        r = np.hypot(Z[:, 0] - p[0], Z[:, 1] - p[1])
        ww = base * np.minimum(1.0, delta / np.maximum(r, 1e-9))
        p_new = (ww[:, None] * Z).sum(0) / ww.sum()
        if np.hypot(*(p_new - p)) < 1e-6:
            p = p_new
            break
        p = p_new
    r = np.hypot(Z[:, 0] - p[0], Z[:, 1] - p[1])
    cost = np.where(r <= delta, 0.5 * r * r, delta * (r - 0.5 * delta))
    return p, float((base * cost).sum())


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi
