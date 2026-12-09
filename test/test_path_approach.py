#!/usr/bin/env python3
"""
Far from the path, and at its end (2026-12-06): regression test.

What was wrong. Started far from its reference (the 2026-11-26 Gazebo run: 57 m,
behind-left), MPC drove dead straight at +-20 N for 30 s and more: a 2.5 s
tracking horizon sees only that driving along the current heading shrinks the
position error fastest, so the boat ran past the reference line before it
turned. PID ran off too (63 m from a 33 m start). Not the saturation: MPC's
bounds are per thruster inside its QP, its output never exceeds them.

What master_control does now. Further than `path_approach_distance` (5 m) from
a MOVING reference, the keep-location drive (loiter.py: pivot, drive, stop)
takes the boat to it with tau frozen, then the path controller resumes with a
clean memory. A reference that stands still (the end of a non-loop path) is
held by keep-location (ArduPilot Rover LOITER) for every controller.

Checked for MPC, PID and LoS on mc_harness's identified plant (the real
master_control.py, tick by tick), a 25 m line east at 0.5 m/s:
  * far starts (the 2026-11-26 geometry, ahead facing back, abeam): no straight
    run at +-20 N longer than 1 s, never further than the start (+1 m), the
    reference reached, then followed, and the path's end held within
    loiter_radius (+0.5 m);
  * a near start (0.5 m off): no approach (tau advances from the first seconds).

Needs what the harness needs (ROS 2 sourced, the workspace install, the venv
with acados for MPC):

    source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
    source ~/ros2_ws/.venv/bin/activate
    python3 test/test_path_approach.py            # exit code 0 = pass
"""

import json
import math
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FIX = os.path.join(HERE, "fixtures")
HARNESS = os.path.join(HERE, "mc_harness.py")
sys.path.insert(0, os.path.join(HERE, "..", "blueboat_control", "src", "_custom_libraries"))

import loiter  # noqa: E402

SPEED, LENGTH = 0.5, 25.0
TICKS = 3600                                   # 180 s at 20 Hz
DT = 0.05
END = (LENGTH, 0.0)
FAR = {"behind-left (2026-11-26)": (-22.4, -54.3, -1.571),
       "ahead, facing back": (30.0, 15.0, 3.0),
       "abeam": (0.0, -40.0, 0.0)}
NEAR = (0.0, 0.5, 0.0)


def write_fixture():
    os.makedirs(FIX, exist_ok=True)
    path = os.path.join(FIX, "path_approach_line.yaml")
    lines = ["format: blueboat_trajectory/1", "name: path_approach_line", "loop: false", "points:"]
    for k in range(int(LENGTH / SPEED / 0.25) + 1):
        t = 0.25 * k
        lines.append("- [%r, %r, 0.0, 0.0]" % (t, SPEED * t))
    text = "\n".join(lines) + "\n"
    if not os.path.exists(path) or open(path).read() != text:
        with open(path, "w") as handle:
            handle.write(text)
    return path


def run(route, start, controller, out_dir):
    out = os.path.join(out_dir, "%s-%s.json" % (controller, "_".join("%g" % v for v in start)))
    env = dict(os.environ, MC_HARNESS_PLANT="identified",
               MC_HARNESS_ROUTE="%s:%d:%s" % (route, TICKS, ",".join(repr(v) for v in start)))
    proc = subprocess.run([sys.executable, HARNESS, "--one", "--scenario", "route",
                           "--controller", controller, "--out", out],
                          capture_output=True, text=True, env=env)
    if proc.returncode != 0:
        raise RuntimeError("%s %s failed:\n%s\n%s" % (controller, start, proc.stdout[-2000:],
                                                     proc.stderr[-2000:]))
    with open(out) as handle:
        return json.load(handle)


def longest_straight_saturated(thrust):
    best = run_ = 0
    for r, l in thrust:
        run_ = run_ + 1 if (abs(r) >= 19.99 and abs(l) >= 19.99 and r * l > 0) else 0
        best = max(best, run_)
    return best * DT


def main():
    route = write_fixture()
    controllers = sys.argv[1].split(",") if len(sys.argv) > 1 else ["PID", "LoS", "MPC"]
    tmp = tempfile.mkdtemp(prefix="path_approach_")
    radius = loiter.DEFAULTS["radius"]
    passed = failed = 0

    def check(name, ok, detail):
        nonlocal passed, failed
        print("%-5s %s (%s)" % ("ok" if ok else "FAIL", name, detail))
        passed += bool(ok)
        failed += not ok

    for ctrl in controllers:
        for label, start in FAR.items():
            tr = run(route, start, ctrl, tmp)
            mon = [m for m in tr["monitoring"] if m]
            d = [math.hypot(m[4] - m[1], m[5] - m[2]) for m in mon]
            d0 = d[0]
            name = "%s %s" % (ctrl, label)
            straight = longest_straight_saturated(tr["thrust"])
            check(name + ": no straight run at +-20 N", straight <= 1.0, "longest %.1f s" % straight)
            check(name + ": never further than the start", max(d) <= d0 + 1.0,
                  "max %.1f m, start %.1f m" % (max(d), d0))
            reach = next((k for k, v in enumerate(d) if v < 1.5), None)
            check(name + ": reaches the reference", reach is not None and reach * DT <= d0 / 0.8 + 20.0,
                  "at %s s" % (None if reach is None else round(reach * DT, 1)))
            if reach is not None:
                follow = d[reach + 200:]               # 10 s after reaching it, to the end
                check(name + ": then follows the path", max(follow) <= 2.5, "max %.2f m" % max(follow))
            last = [math.hypot(m[1] - END[0], m[2] - END[1]) for m in mon[-600:]]
            ended = abs(mon[-1][4] - END[0]) < 1e-3 and abs(mon[-1][5] - END[1]) < 1e-3
            check(name + ": path end reached and held (keep-location)",
                  ended and max(last) <= radius + 0.5, "last 30 s max %.2f m" % max(last))
            thr = max(max(abs(r), abs(l)) for r, l in tr["thrust"])
            check(name + ": thrust within the limit", thr <= 20.0 + 1e-6, "max %.2f N" % thr)
        tr = run(route, NEAR, ctrl, tmp)
        tau5 = tr["tau"][int(5.0 / DT)]
        check("%s near start (0.5 m): no approach, tau advances at once" % ctrl, tau5 > 1.0,
              "tau at 5 s %.2f" % tau5)

    print("\n%d passed, %d failed" % (passed, failed))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
