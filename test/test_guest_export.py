#!/usr/bin/env python3
"""
Guest export, without ROS: the anchor is MCS's bit for bit, the ellipse polygon, the
covariances, NaN / null, the refusals of both programs, the network profile and the
isolation check.

    /usr/bin/python3 test/test_guest_export.py
"""

import json
import math
import os
import random
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "blueboat_control", "src")
sys.path.insert(0, os.path.join(SRC, "_custom_libraries"))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))

import check_ros_isolation as iso                   # noqa: E402
import guest_export_lib as gx                       # noqa: E402

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(("ok    " if cond else "FAIL  ") + name + ("" if cond else f"  {detail}"))


# ------------------------------------------------------- the copy of MCS's georeferencing
MCS = os.path.join(HERE, "..", "..", "BlueBoat-MCS")
if os.path.isdir(os.path.join(MCS, "mcs")):
    _env = dict(os.environ)
    sys.path.insert(0, MCS)
    from mcs.config.settings import GeoConfig as McsConfig
    from mcs.core import geo as mcs_geo
    os.environ.clear()
    os.environ.update(_env)                         # `mcs` pins LOCALHOST on import
    cells = [(e, n, la, lo) for e in (-5000.0, -3.3, 0.0, 1e-3, 812.7) for n in (-777.7, 0.0, 4321.0)
             for la in (-60.0, 0.0, 31.2639365, 48.4) for lo in (-179.9, 0.0, 130.2989003)]
    same = all(gx.local_en_to_latlon(*c) == mcs_geo.local_en_to_latlon(*c) for c in cells)
    back = all(gx.latlon_to_local_en(la + e * 1e-6, lo + n * 1e-6, la, lo)
               == mcs_geo.latlon_to_local_en(la + e * 1e-6, lo + n * 1e-6, la, lo) for e, n, la, lo in cells)
    check("conversions bit-identical to MCS on a grid", same and back)
    check("same quality gate and fit window as MCS", vars(gx.GeoConfig()) == vars(McsConfig()),
          (vars(gx.GeoConfig()), vars(McsConfig())))
    rng = random.Random(7)
    ours, theirs = gx.GeoReferencer(gx.GeoConfig()), mcs_geo.GeoReferencer(McsConfig())
    ok, valid = True, 0
    for k in range(6000):                           # 400 s at 15 Hz: refits, the window, the buffer's growth
        t = k / 15.0
        x, y = 30 * math.cos(t / 9), 20 * math.sin(t / 7)
        lat, lon = mcs_geo.local_en_to_latlon(x + 4 + rng.gauss(0, .5), y - 9 + rng.gauss(0, .5), 31.26, 130.29)
        if k % 400 == 399:
            lat, lon = (0.0, 0.0) if k % 800 == 799 else (lat + 1e-3, lon)      # no fix; a glitch
        for g in (ours, theirs):
            g.add_pair(t, x, y, lat, lon)
        a, b = ours.fit, theirs.fit
        ok = ok and ours.is_valid == theirs.is_valid and (
            a is None and b is None or vars(a) == vars(b) and a.world_to_latlon(x, y) == b.world_to_latlon(x, y))
        valid += ours.is_valid
    check("the fit is bit-identical to MCS over a 6000-fix run", ok and valid > 5000, valid)
else:
    print("SKIP  BlueBoat-MCS is not beside this repository: the copy is not compared")

# ------------------------------------------------------------------------ the anchor
A = gx.Anchor()
A.on_gps(0.0, 31.0, 130.0)
check("a fix without odometry is not a pair", A.geo.fit is None)
for k in range(4):
    A.on_odom(k, 0.0, 0.0)
    A.on_gps(k + 0.1, 31.0, 130.0)
check("four pairs are not an anchor", A.fit is None and A.geo.fit is not None)
A.on_gps(99.0, 31.0, 130.0)
check("a fix with an old odometry is not a pair", A.geo.fit.n_pairs == 4)
A.on_gps(3.2, math.nan, 130.0)
check("a NaN fix is not a pair", A.geo.fit.n_pairs == 4)
A.on_odom(4.0, 0.0, 0.0)
A.on_gps(4.1, 31.0, 130.0)
check("five pairs are an anchor", A.fit is not None)
FIT = A.fit
check("no frame_origin without an anchor", gx.frame_origin(1.0, None) is None)
o = gx.frame_origin(12.25, FIT)
check("frame_origin: the latitude and longitude of (0, 0)",
      abs(o["lat"] - 31.0) < 1e-12 and abs(o["lon"] - 130.0) < 1e-12 and o["stamp"] == (12, 250000000), o)

# ---------------------------------------------------------------------- the estimate
EST = {"t": 1796362429.5018978, "status": "tracking", "x": -25.39, "y": -4.9, "depth": 1.98, "fix_age": 0.4,
       "cov": [1.7552, 0.38467, 0.36715], "ellipse": {"a": 3.3335, "b": 1.2664, "theta": -2.8885}}
msgs = {m["topic"]: m for m in gx.from_estimate(json.dumps(EST), 0.0, FIT)}
check("one estimate gives the three pinger topics",
      set(msgs) == {"pinger/local", "pinger/position", "pinger/ellipse"}, set(msgs))
check("stamp = the estimate's t", msgs["pinger/local"]["stamp"] == msgs["pinger/position"]["stamp"]
      and abs(sum(v * s for v, s in zip(msgs["pinger/local"]["stamp"], (1, 1e-9))) - EST["t"]) < 1e-6)
e = msgs["pinger/ellipse"]["json"]
check("the ellipse is the estimate's own", (e["semi_major_m"], e["semi_minor_m"], e["theta_rad_ccw_from_east"],
      e["cov_en_m2"], e["fix_age_s"], e["status"]) == (3.3335, 1.2664, -2.8885, EST["cov"], 0.4, "tracking"))
check("every field of the order is there", set(e) == {
    "schema", "stamp_utc", "stamp_epoch_s", "status", "fix_age_s", "confidence", "chi2_2dof", "center_local",
    "center_latlon", "semi_major_m", "semi_minor_m", "theta_rad_ccw_from_east",
    "major_axis_azimuth_deg_from_north", "cov_en_m2", "polygon_latlon"}, set(e))
check("the UTC time reads back", e["stamp_utc"].endswith("Z") and e["stamp_utc"].startswith("2026-12-04T"), e["stamp_utc"])
check("azimuth: an east axis is 90, a north axis 0, north-east 45", [
    round(gx.pinger_ellipse(dict(EST, ellipse={"a": 2, "b": 1, "theta": th}), 0.0, FIT)["json"]
          ["major_axis_azimuth_deg_from_north"], 9) for th in (0.0, math.pi / 2, math.pi / 4, -math.pi)]
      == [90.0, 0.0, 45.0, 90.0])
poly = e["polygon_latlon"]
worst = 0.0
c, s = math.cos(EST["ellipse"]["theta"]), math.sin(EST["ellipse"]["theta"])
for lat, lon in poly:
    en = gx.latlon_to_local_en(lat, lon, FIT.lat0, FIT.lon0)
    dx, dy = en[0] - FIT.tx - EST["x"], en[1] - FIT.ty - EST["y"]
    u, v = c * dx + s * dy, -s * dx + c * dy
    r = math.hypot(u / EST["ellipse"]["a"], v / EST["ellipse"]["b"])
    worst = max(worst, abs(r - 1.0) * math.hypot(dx, dy))
check(f"72 polygon points on the ellipse within 1 mm ({worst * 1e6:.2f} um)", len(poly) == 72 and worst < 1e-3, worst)
lat, lon = gx.local_en_to_latlon(EST["x"] + FIT.tx, EST["y"] + FIT.ty, FIT.lat0, FIT.lon0)
p = msgs["pinger/position"]
check("position: the estimate through the anchor", p["fix"] and (p["lat"], p["lon"]) == (lat, lon)
      and e["center_latlon"] == [lat, lon])
cov = msgs["pinger/local"]["cov"]
check("pose covariance: x/y block, the rest large", (cov[0], cov[1], cov[6], cov[7]) == (1.7552, .38467, .38467, .36715)
      and all(cov[7 * k] == gx.LARGE_VAR for k in range(2, 6)) and sum(v != 0 for v in cov) == 8)
check("fix covariance: east/north block, up large",
      p["cov"] == [1.7552, .38467, 0, .38467, .36715, 0, 0, 0, gx.LARGE_VAR])

# ------------------------------------------------------------------- null, NaN, no fix
none = {m["topic"]: m for m in gx.from_estimate(json.dumps(
    {"t": 5.0, "status": "no_data", "x": None, "y": None, "cov": None, "ellipse": None}), 0.0, FIT)}
check("no position: no pinger/local", "pinger/local" not in none)
check("no position: NO_FIX with null coordinates",
      (none["pinger/position"]["fix"], none["pinger/position"]["lat"]) == (False, None))
check("no position: an ellipse message of nulls", none["pinger/ellipse"]["json"]["center_local"] is None
      and none["pinger/ellipse"]["json"]["polygon_latlon"] is None)
for status, fix in (("tracking", True), ("coasting", True), ("stale", False), ("no_data", False), (None, False)):
    q = gx.pinger_position(dict(EST, status=status), 1.0, FIT)
    check(f"status {status}: {'FIX' if fix else 'NO_FIX'}", q["fix"] is fix and (q["lat"] is not None) is fix)
early = {m["topic"]: m for m in gx.from_estimate(json.dumps(EST), 0.0, None)}
check("no anchor: no pinger/position; the ellipse has no latitude or longitude",
      "pinger/position" not in early and "pinger/local" in early
      and early["pinger/ellipse"]["json"]["center_latlon"] is None
      and early["pinger/ellipse"]["json"]["polygon_latlon"] is None)
for m in list(msgs.values()) + list(none.values()):
    json.loads(gx.dumps(m), parse_constant=lambda v: FAIL.append(f"non-strict JSON {v}"))
check("strict JSON: NaN and infinity become null",
      json.loads(gx.dumps({"a": [math.nan, 1.5], "b": math.inf})) == {"a": [None, 1.5], "b": None})
check("null becomes NaN in a message", math.isnan(gx.nan(None)) and gx.nan(2) == 2.0)
check("a NaN in the estimate's text is handled", "pinger/local" not in
      {m["topic"] for m in gx.from_estimate('{"t": 1.0, "x": NaN, "y": 2.0}', 0.0, FIT)})
check("an estimate without a time takes the receive time",
      gx.from_estimate('{"x": 1.0, "y": 2.0}', 7.0, FIT)[0]["stamp"] == (7, 0))

# -------------------------------------------------------------------------- refusals
L, S = {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}, {"ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}
check("collector: LOCALHOST in our domain", gx.collector_env_error(L, 0) is None)
check("collector: refused on SUBNET / unset / domain 40", all(
    (gx.collector_env_error(S, 0), gx.collector_env_error({}, 0), gx.collector_env_error(L, 40))))
check("publisher: domain 40 on SUBNET", gx.publisher_env_error(S, 40) is None)
check("publisher: refused elsewhere", all(
    (gx.publisher_env_error(S, 0), gx.publisher_env_error(L, 40), gx.publisher_env_error({}, 40))))
check("publisher --domain 96: that domain, on LOCALHOST only", gx.publisher_env_error(L, 96, 96) is None
      and gx.publisher_env_error(S, 96, 96) and gx.publisher_env_error(L, 40, 96))
try:
    import rclpy                                    # noqa: F401
except ImportError:
    print("SKIP  rclpy is not here: the collector program is not started")
else:
    for label, change in (("SUBNET", {"ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}),
                          ("domain 40", {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "ROS_DOMAIN_ID": "40"})):
        r = subprocess.run([sys.executable, os.path.join(SRC, "robot_interaction", "guest_export_collector.py")],
                           env=dict(os.environ, **change), capture_output=True, text=True, timeout=30)
        check(f"the collector program refuses {label}", r.returncode != 0 and "refused" in r.stderr, r.stderr)

# --------------------------------------------------------------------------- network
IP = json.dumps([{"addr_info": [{"local": "127.0.0.1"}]}, {"addr_info": [{"local": "192.168.11.7"}]},
                 {"addr_info": [{"local": "192.168.2.20"}]}])
check("the Base Station address is picked", gx.pick_address(IP) == "192.168.2.20")
check("no Base Station address: none", gx.pick_address('[{"addr_info": [{"local": "192.168.11.7"}]}]') is None)
check("the Fast DDS profile is XML with that address",
      "192.168.2.20" in [n.text for n in ET.fromstring(gx.fastdds_profile("192.168.2.20").encode()).iter()])

# --------------------------------------------------------------------- isolation check
NODE, PUB = ["python3", "/x/robot_interface.py"], ["python3", "/x/guest_export_publisher.py"]
D40 = {"ROS_DOMAIN_ID": "40"}
for name, argv, env, joined, want in (
        ("a node on LOCALHOST", NODE, L, True, "ok"), ("a node on SUBNET", NODE, S, True, "bad"),
        ("a node with no range", NODE, {}, True, "bad"),
        ("a node with static peers", NODE, {**L, "ROS_STATIC_PEERS": "1.2.3.4"}, True, "bad"),
        ("a node in domain 40 on SUBNET", NODE, {**S, **D40}, True, "bad"),
        ("a shell on SUBNET", ["bash"], S, False, "note"), ("a shell on LOCALHOST", ["bash"], L, False, "ok"),
        ("a program without ROS", ["firefox"], {}, False, None),
        ("the publisher", PUB, {**S, **D40}, True, "ok"),
        ("the publisher on LOCALHOST", PUB, {**L, **D40}, True, "bad"),
        ("the publisher in domain 0", PUB, S, True, "bad"),
        ("the publisher waiting in domain 0", PUB, S, False, "bad"),
        ("`ros2 run` of the publisher on SUBNET", ["python3", "/opt/ros2", "run", "x", PUB[1]], S, True, "bad")):
    got = iso.judge(argv, env, joined)
    check(f"isolation check: {name}: {want}", (got and got[0]) == want, got)
with tempfile.TemporaryDirectory() as d:
    def fake(pid, argv, env, maps):
        os.mkdir(f"{d}/{pid}")
        for name, data in (("cmdline", "\0".join(argv)), ("maps", maps),
                           ("environ", "\0".join(f"{k}={v}" for k, v in env.items()))):
            open(f"{d}/{pid}/{name}", "w").write(data)
    fake(999901, NODE, L, "7f /opt/ros/jazzy/lib/librcl.so\n")
    fake(999902, PUB, {**S, **D40}, "7f /opt/ros/jazzy/lib/librcl.so\n")
    fake(999903, ["bash"], S, "")
    code = iso.main(d)
    check("isolation check: exit code 0 when isolated", code == 0, code)
    fake(999904, NODE, S, "7f /opt/ros/jazzy/lib/librcl.so\n")
    code = iso.main(d)
    check("isolation check: exit code 1 when not", code == 1, code)

print(f"{len(PASS)} passed, {len(FAIL)} failed")
sys.exit(1 if FAIL else 0)
