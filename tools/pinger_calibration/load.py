#!/usr/bin/env python3
"""Load one run into arrays: the raw /uw_gps/fix JSON with its receive time,
the odometry, and the estimator's /blueboat/pinger/fix, /estimate and
/filter_config records. Times are the bag's receive time (MCAP log_time), the
clock pinger_estimator itself uses.

    /usr/bin/python3 load.py --day <day> <run folder | bag folder | .mcap | poslog .csv> [...]

A run folder is Robot_data/<stem>/ (its <date>-<note>-bag/ inside is found);
its <stem>-origin.yaml names the session frame. Fallbacks for older data:
  * a bag without /uw_gps/fix (before 2026-11-24): /uw_gps_data (the legacy 2 Hz
    packet) is turned into /uw_gps/fix-shaped JSON (raw = [7:10], filtered =
    [16:19]; all-zero = a failed request), flagged kind 'bag-legacy';
  * a with-pinger poslog CSV (e.g. report_Kagoshima): the row time and pose,
    aco_x/y/z as the raw fix, kind 'csv' (pose and fix only at the 3 Hz row rate).
Prints a summary per run and writes <day>/runs/<name>.summary.json.
"""

import argparse
import csv
import datetime as dt
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pftools as T  # noqa: E402

TOPICS = ("/uw_gps/fix", "/uw_gps_data", "/blueboat/odom", "/blueboat/pinger/fix",
          "/blueboat/pinger/estimate", "/blueboat/pinger/filter_config", "/blueboat/run_state",
          "/mavros/imu/data")


class Run:
    """One run's data. uwfix: [(t, json text)]; odom: dict of arrays (t, x, y,
    yaw, u, v, r: body twist); pfix / est / cfg: [dict] each with '_t'."""

    def __init__(self, name, path, kind):
        self.name, self.path, self.kind = name, path, kind
        self.uwfix, self.pfix, self.est, self.cfg, self.run_state = [], [], [], [], []
        self.odom = {k: np.zeros(0) for k in ("t", "x", "y", "yaw", "u", "v", "r")}
        self.origin = None
        self.group = None

    # ------------------------------------------------------------ derived
    def fixes(self, source="raw"):
        """The Fix objects (library fix_from_json) in receive order."""
        out = []
        for t, text in self.uwfix:
            f = T.PF.fix_from_json(t, text, source)
            if f is not None:
                out.append(f)
        return out

    def pose_buffer(self):
        """A PoseBuffer (library) holding the whole run."""
        buf = T.PF.PoseBuffer(1e9)
        o = self.odom
        for i in range(len(o["t"])):
            buf.add(o["t"][i], o["x"][i], o["y"][i], o["yaw"][i])
        return buf

    def span(self):
        ts = [x for x in (self.odom["t"][:1].tolist() + self.odom["t"][-1:].tolist()) if x]
        return (min(ts), max(ts)) if ts else (None, None)

    def summary(self):
        fx = self.fixes()
        valid = [f for f in fx if not f.invalid]
        keys, uniq = None, 0
        for f in valid:
            if f.key != keys:
                uniq += 1
                keys = f.key
        t0, t1 = self.span()
        dur = (t1 - t0) if t0 is not None else 0.0
        o = self.odom
        speed = None
        if len(o["t"]) > 2:
            sp = np.hypot(np.diff(o["x"]), np.diff(o["y"])) / np.maximum(np.diff(o["t"]), 1e-3)
            speed = float(np.median(sp))
        rho = [math.hypot(f.a[0], f.a[1]) for f in valid]
        return {"name": self.name, "kind": self.kind, "path": self.path, "group": self.group,
                "origin": self.origin, "duration_s": round(dur, 1),
                "uw_gps_fix_msgs": len(self.uwfix), "fixes_valid": len(valid), "fixes_unique": uniq,
                "unique_fix_rate_hz": round(uniq / dur, 3) if dur > 0 else None,
                "invalid": len(fx) - len(valid), "odom_msgs": int(len(o["t"])),
                "odom_rate_hz": round(len(o["t"]) / dur, 2) if dur > 0 else None,
                "median_speed_mps": speed,
                "range_median_m": float(np.median(rho)) if rho else None,
                "pinger_fix_records": len(self.pfix), "estimate_records": len(self.est),
                "filter_config_records": len(self.cfg),
                "filter_hash_at_start (sidecar)": (self.origin or {}).get("pinger_filter_hash"),
                "has_std": any(f.std is not None for f in valid),
                "has_receivers_valid": any(f.receivers_valid is not None for f in valid)}


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _legacy_json(seq, d):
    def ep(i):
        x, y, z = (float(v) for v in d[i:i + 3])
        ok = any(v != 0.0 for v in (x, y, z)) and all(math.isfinite(v) for v in (x, y, z))
        return {"ok": ok, "status": 200 if ok else None, "error": None if ok else "zeros (legacy packet)",
                "data": {"x": x, "y": y, "z": z} if ok else None}
    return json.dumps({"schema": T.PF.SCHEMA_UWGPS_FIX, "seq": seq, "cycle": "full", "legacy_packet": True,
                       "endpoints": {"raw": ep(7), "filtered": ep(16)}})


def find_bag(path):
    """The bag directory (holding metadata.yaml) for a run folder / bag / mcap."""
    path = os.path.abspath(os.path.expanduser(path))
    if os.path.isfile(path) and path.endswith(".mcap"):
        return os.path.dirname(path)
    if os.path.isfile(os.path.join(path, "metadata.yaml")):
        return path
    for d in sorted(glob.glob(os.path.join(path, "*-bag"))) + sorted(glob.glob(os.path.join(path, "*"))):
        if os.path.isdir(d) and os.path.isfile(os.path.join(d, "metadata.yaml")):
            return d
    return None


def find_origin(path):
    path = os.path.abspath(os.path.expanduser(path))
    folder = path if os.path.isdir(path) else os.path.dirname(path)
    for cand in (folder, os.path.dirname(folder)):
        for f in glob.glob(os.path.join(cand, "*-origin.yaml")):
            try:
                import yaml
                d = yaml.safe_load(open(f)) or {}
                out = {"latitude": d.get("latitude"), "longitude": d.get("longitude"), "file": f}
                # the filter set in force when the run's first row was logged (a run bag
                # does NOT hold it: the latched filter_config arrives while the recorder is paused)
                for k in ("pinger_mode", "pinger_source", "pinger_filter_preset", "pinger_filter_hash",
                          "pinger_filter_params"):
                    if k in d:
                        out[k] = d[k]
                return out
            except Exception:                           # noqa: BLE001
                return None
    return None


def load_bag(path, name=None):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    bag = find_bag(path)
    if bag is None:
        raise FileNotFoundError(f"no bag (metadata.yaml) under {path}")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = [t for t in TOPICS if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=want))
    native = "/uw_gps/fix" in types
    run = Run(name or os.path.basename(os.path.dirname(bag)) or os.path.basename(bag), bag,
              "bag-native" if native else "bag-legacy")
    cls = {t: get_message(types[t]) for t in want}
    od = {k: [] for k in run.odom}
    seq = 0
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        msg = deserialize_message(data, cls[topic])
        if topic == "/uw_gps/fix":
            run.uwfix.append((t, msg.data))
        elif topic == "/uw_gps_data" and not native:
            if len(msg.data) >= 19:
                seq += 1
                run.uwfix.append((t, _legacy_json(seq, list(msg.data))))
        elif topic == "/blueboat/odom":
            p, q, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
            for k, v in (("t", t), ("x", p.x), ("y", p.y), ("yaw", _yaw(q)), ("u", tw.linear.x),
                         ("v", tw.linear.y), ("r", tw.angular.z)):
                od[k].append(v)
        elif topic in ("/blueboat/pinger/fix", "/blueboat/pinger/estimate",
                       "/blueboat/pinger/filter_config", "/blueboat/run_state"):
            try:
                rec = json.loads(msg.data)
            except ValueError:
                continue
            rec["_t"] = t
            {"/blueboat/pinger/fix": run.pfix, "/blueboat/pinger/estimate": run.est,
             "/blueboat/pinger/filter_config": run.cfg, "/blueboat/run_state": run.run_state}[topic].append(rec)
    run.odom = {k: np.asarray(v, float) for k, v in od.items()}
    run.origin = find_origin(bag)
    return run


def load_csv(path, name=None):
    """A with-pinger poslog CSV (legend rows allowed): row time, pose, aco_*."""
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    hi = next(i for i, r in enumerate(rows) if "relative_x" in r)
    h = rows[hi]
    ix = {k: h.index(k) for k in h}
    run = Run(name or os.path.splitext(os.path.basename(path))[0], os.path.abspath(path), "csv")
    od = {k: [] for k in run.odom}
    seq = 0
    for r in rows[hi + 1:]:
        if len(r) < len(h):
            continue
        try:
            t = dt.datetime(int(float(r[0])), int(float(r[1])), int(float(r[2])), int(float(r[3])),
                            int(float(r[4])), int(float(r[5])), int(float(r[6]))).timestamp()
            x, y, yaw = float(r[ix["relative_x"]]), float(r[ix["relative_y"]]), float(r[ix["relative_psi"]])
        except (ValueError, KeyError):
            continue
        for k, v in (("t", t), ("x", x), ("y", y), ("yaw", yaw), ("u", np.nan), ("v", np.nan),
                     ("r", float(r[ix["ang_vel_z"]]) if "ang_vel_z" in ix else np.nan)):
            od[k].append(v)
        if "aco_x" in ix:
            seq += 1
            d = [0.0] * 19
            d[7:10] = [float(r[ix["aco_x"]]), float(r[ix["aco_y"]]), float(r[ix["aco_z"]])]
            if "filaco_x" in ix:
                d[16:19] = [float(r[ix["filaco_x"]]), float(r[ix["filaco_y"]]), float(r[ix["filaco_z"]])]
            run.uwfix.append((t, _legacy_json(seq, d)))
    run.odom = {k: np.asarray(v, float) for k, v in od.items()}
    run.origin = find_origin(path)
    return run


def load(path, name=None):
    p = os.path.expanduser(path)
    if p.endswith(".csv"):
        return load_csv(p, name)
    return load_bag(p, name)


def assign_groups(runs):
    """Runs share a pinger position when they share a session frame (same
    origin sidecar latitude/longitude); otherwise each run is its own group."""
    for r in runs:
        o = r.origin or {}
        if o.get("latitude") is not None:
            r.group = f"origin {float(o['latitude']):.7f},{float(o['longitude']):.7f}"
        else:
            r.group = f"run {r.name}"
    return runs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--day", required=True)
    ap.add_argument("paths", nargs="+")
    a = ap.parse_args()
    day = T.day_dir(a.day)
    os.makedirs(os.path.join(day, "runs"), exist_ok=True)
    runs = assign_groups([load(p) for p in a.paths])
    for r in runs:
        s = r.summary()
        T.write_json(os.path.join(day, "runs", f"{r.name}.summary.json"), s)
        print(json.dumps(s, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
