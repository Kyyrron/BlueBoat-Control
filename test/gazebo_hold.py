#!/usr/bin/env python3
"""
Gazebo test of keep-location (the Rover-LOITER port, loiter.py), per controller.

For each controller a headless Sim_launch (sim_config field_equivalent: the
identified plant, field odometry timing) idles on `station_keeping`; then a
manual target is sent DIST m away (behind-left, so the boat must pivot), and
after it is reached the boat must hold it. Measured, from the run's CSV:
  * the drive: time to come within --arrive m, peak speed, never further than
    the start distance + 1 m (no run-away);
  * the hold (from 10 s after arrival): distance mean / p95 / max, yaw-rate rms
    (`ang_vel_z`), share of ticks with a thruster at the limit and share of
    full-power spins (|diff| >= 19 N with |common| < 3 N: the old law's fault).
A run with the shared install at HEAD-before-2026-12-06 gives the old law's
numbers for comparison (`--label old`).

Isolation as gazebo_path_end.py: private ROS_DOMAIN_ID, GZ_PARTITION, ROS_HOME;
one process group per launch, one SIGINT; only this run's processes signalled.

    source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash   # or an overlay
    source ~/ros2_ws/.venv/bin/activate
    python3 test/gazebo_hold.py --controllers PID,LoS,MPC --out-dir /tmp/gz_hold
"""

# ROS isolation (2026-12-11): this tool (and every process it starts) joins ROS on this PC only,
# whatever the shell that started it says.
import os as _os

_os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
for _var in ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
    _os.environ.pop(_var, None)

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gazebo_path_end as gpe            # noqa: E402  (my_processes, CSV reading)
import robot_log_schema as rls           # noqa: E402  (on gpe's sys.path)

import csv                                # noqa: E402
import glob                               # noqa: E402

TARGET = (-12.0, 9.0)                    # 15 m away, behind-left of a boat heading east


def read_csv(data_dir):
    folders = [d for d in glob.glob(os.path.join(data_dir, "data", "Robot_data", "*")) if os.path.isdir(d)]
    if not folders:
        raise RuntimeError(f"no run filed under {data_dir}")
    path = glob.glob(os.path.join(max(folders, key=os.path.getmtime), "*-poslog.csv"))[0]
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    _, hi = rls.split_header(rows)
    header = rows[hi]
    out, t0 = [], None
    for r in rows[hi + 1:]:
        if not r:
            continue
        d = dict(zip(header, r))
        t = (float(d["Day"]) * 86400 + float(d["Hour"]) * 3600 + float(d["Minute"]) * 60
             + float(d["Second"]) + float(d["MicroSecond"]) * 1e-6)
        t0 = t if t0 is None else t0
        out.append(dict(t=t - t0, x=float(d["relative_x"]), y=float(d["relative_y"]),
                        tx=float(d["target_x"]), ty=float(d["target_y"]),
                        R=float(d["right_thr_in"]), L=float(d["left_thr_in"]),
                        r=float(d["ang_vel_z"])))
    return out


def run_one(ctrl, data_dir, env, log_path, warmup, drive, hold):
    cmd = ["ros2", "launch", "blueboat_control", "Sim_launch.py", "gui:=false", "rviz:=false",
           f"controller_type:={ctrl}", "trajectory:=station_keeping", f"data_dir:={data_dir}",
           "note:=hold"]
    with open(log_path, "w") as log:
        proc = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(warmup)
        pub = ["ros2", "topic", "pub", "--times", "5", "--rate", "1", "/blueboat/manual_target",
               "std_msgs/msg/Float32MultiArray", "{data: [%r, %r]}" % TARGET]
        subprocess.run(pub, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
        time.sleep(drive + hold)
        os.kill(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=90)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=20)
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for pid in gpe.my_processes(env["GZ_PARTITION"]):
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        time.sleep(2.0)
    return read_csv(data_dir)


def evaluate(ctrl, track, arrive, settle):
    on = [s for s in track if math.hypot(s["tx"] - TARGET[0], s["ty"] - TARGET[1]) < 1e-2]
    res = {"controller": ctrl}
    if not on:
        return dict(res, ok=False, why="the manual target never reached the controller")
    t_send = on[0]["t"]
    d0 = math.hypot(on[0]["x"] - TARGET[0], on[0]["y"] - TARGET[1])
    dist = [math.hypot(s["x"] - TARGET[0], s["y"] - TARGET[1]) for s in on]
    t_arr = next((s["t"] for s, d in zip(on, dist) if d <= arrive), None)
    speeds = []                          # over >= 1 s windows: the CSV rows are 0.33 s apart, jittery
    j = 0
    for i, a in enumerate(on):
        j = max(j, i)
        while j < len(on) and on[j]["t"] - a["t"] < 1.0:
            j += 1
        if j < len(on):
            speeds.append(math.hypot(on[j]["x"] - a["x"], on[j]["y"] - a["y"]) / (on[j]["t"] - a["t"]))
    res.update(start_dist_m=round(d0, 2), max_dist_m=round(max(dist), 2),
               peak_speed_ms=round(max(speeds), 2) if speeds else None,
               arrive_s=round(t_arr - t_send, 1) if t_arr is not None else None)
    if t_arr is None:
        return dict(res, ok=False, why=f"never came within {arrive} m")
    hold = [(s, d) for s, d in zip(on, dist) if s["t"] >= t_arr + settle]
    if len(hold) < 10:
        return dict(res, ok=False, why="no hold window")
    hd = sorted(d for _s, d in hold)
    rr = [s["r"] for s, _d in hold]
    sat = sum(1 for s, _d in hold if max(abs(s["R"]), abs(s["L"])) >= 19.99) / len(hold)
    spin = sum(1 for s, _d in hold if abs(s["R"] - s["L"]) / 2 >= 19 and abs(s["R"] + s["L"]) / 2 < 3) / len(hold)
    res.update(hold_s=round(hold[-1][0]["t"] - hold[0][0]["t"], 1),
               hold_mean_m=round(sum(hd) / len(hd), 2), hold_p95_m=round(hd[int(0.95 * (len(hd) - 1))], 2),
               hold_max_m=round(hd[-1], 2),
               yaw_rate_rms_dps=round(math.degrees(math.sqrt(sum(v * v for v in rr) / len(rr))), 2),
               saturated_pct=round(100 * sat, 1), full_spin_pct=round(100 * spin, 1))
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--controllers", default="PID,LoS,MPC")
    ap.add_argument("--out-dir", default="/tmp/gazebo_hold")
    ap.add_argument("--label", default="new", help="tag of this build in the summary (new / old)")
    ap.add_argument("--warmup", type=float, default=40.0, help="s before the target is sent")
    ap.add_argument("--drive", type=float, default=60.0)
    ap.add_argument("--hold", type=float, default=120.0)
    ap.add_argument("--arrive", type=float, default=1.5, help="m: 'reached'")
    ap.add_argument("--settle", type=float, default=10.0, help="s after arrival before the hold is scored")
    ap.add_argument("--radius", type=float, default=2.0, help="loiter_radius in force (the pass bound)")
    ap.add_argument("--check", action="store_true", help="exit non-zero unless every run passes")
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get("HOLD_DOMAIN", "93"),
               GZ_PARTITION=f"hold_{os.getpid()}", ROS_HOME=os.path.join(args.out_dir, "ros_home"),
               PYTHONDONTWRITEBYTECODE="1")
    results = []
    for ctrl in [c for c in args.controllers.split(",") if c]:
        data_dir = os.path.join(args.out_dir, f"{args.label}-{ctrl}")
        os.makedirs(data_dir, exist_ok=True)
        track = run_one(ctrl, data_dir, env, os.path.join(data_dir, "launch.log"),
                        args.warmup, args.drive, args.hold)
        res = evaluate(ctrl, track, args.arrive, args.settle)
        res["label"] = args.label
        if "ok" not in res:
            res["ok"] = (res["max_dist_m"] <= res["start_dist_m"] + 1.0
                         and res["hold_p95_m"] <= args.radius + 0.5 and res["full_spin_pct"] == 0.0)
        results.append(res)
        print(json.dumps(res), flush=True)
    with open(os.path.join(args.out_dir, f"hold_summary_{args.label}.json"), "w") as fh:
        json.dump(results, fh, indent=1)
    ok = all(r["ok"] for r in results)
    print("KEEP-LOCATION: " + ("ALL PASS" if ok else "FAILED"))
    return 0 if (ok or not args.check) else 1


if __name__ == "__main__":
    sys.exit(main())
