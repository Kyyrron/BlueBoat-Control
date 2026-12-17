#!/usr/bin/env python3
"""
End-to-end check of the guest export on two real ROS graphs:

  domain 95 ("ours"): fake /blueboat/odom, GPS and pinger estimate -> guest_export_collector
    -> 127.0.0.1 (a private port) -> guest_export_publisher -> domain 96 ("the guest's")

Each topic's type, QoS and content; neither domain sees the other's topics; the
publisher has no subscription and no service; a killed collector silences the export
and a restarted one brings it back.

    source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
    python3 test/guest_export_integration.py

Private domains, LOCALHOST, a private port; only its own processes are signalled.
Exit 0 when every check passes.
"""

# ROS isolation (2026-12-11): this tool (and every process it starts) joins ROS on this PC only,
# whatever the shell that started it says.
import os as _os

_os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
for _var in ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
    _os.environ.pop(_var, None)

import json
import math
import os
import signal
import subprocess
import sys
import time

OURS, GUEST, PORT = 95, 96, 41941
LAT0, LON0 = 31.2639365, 130.2989003
X, Y = 12.0, -7.5                           # the pinger, local metres
PREFIX = "/blueboat/export/"

import rclpy                                                                    # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped                         # noqa: E402
from nav_msgs.msg import Odometry                                               # noqa: E402
from rclpy.context import Context                                               # noqa: E402
from rclpy.executors import SingleThreadedExecutor                              # noqa: E402
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)         # noqa: E402
from sensor_msgs.msg import NavSatFix                                           # noqa: E402
from std_msgs.msg import String                                                 # noqa: E402

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(("ok    " if cond else "FAIL  ") + name + ("" if cond else f"  {detail}"), flush=True)


class Side:
    """A node in its own domain."""

    def __init__(self, domain, name):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain, args=[])
        self.node = rclpy.create_node(name, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

    def topics(self):
        return {n for n, _ in self.node.get_topic_names_and_types()}


def start(script, env, *args):
    return subprocess.Popen(["ros2", "run", "blueboat_control", script, *args], env=env, start_new_session=True)


def stop(proc):
    for sig, wait in ((signal.SIGINT, 15), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=wait)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def main():
    ours, guest = Side(OURS, "guest_export_feeder"), Side(GUEST, "guest_export_guest")
    be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    odom_pub = ours.node.create_publisher(Odometry, "/blueboat/odom", 10)
    gps_pub = ours.node.create_publisher(NavSatFix, "/mavros/global_position/global", be)
    est_pub = ours.node.create_publisher(String, "/blueboat/pinger/estimate", 10)

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    TOPICS = {"odom": (Odometry, 10), "gps": (NavSatFix, 10), "frame_origin": (NavSatFix, latched),
              "pinger/local": (PoseWithCovarianceStamped, 10), "pinger/position": (NavSatFix, be),   # best effort too
              "pinger/ellipse": (String, 10)}
    got = {k: [] for k in TOPICS}
    for k, (typ, qos) in TOPICS.items():
        guest.node.create_subscription(typ, PREFIX + k, lambda m, k=k: got[k].append(m), qos)

    state = {"gps": False, "status": "tracking", "xy": (X, Y), "next": 0.0, "nan": False}

    def run(seconds):
        end = time.time() + seconds
        while time.time() < end:
            now = time.time()
            if now >= state["next"]:
                state["next"] = now + 0.1
                o = Odometry()
                o.header.frame_id, o.child_frame_id = "map", "base_link"
                o.pose.pose.position.x, o.pose.pose.position.y = 3.0, 4.0
                o.pose.pose.orientation.w = 1.0
                o.twist.twist.linear.x = 0.7
                o.pose.covariance[0] = math.nan if state["nan"] else 0.25
                odom_pub.publish(o)
                ours.executor.spin_once(timeout_sec=0)
                if state["gps"]:
                    g = NavSatFix()                             # stamp 0, as MAVROS on the boat
                    g.header.frame_id = "base_link"
                    g.latitude = LAT0 + math.degrees(4.0 / 6378137.0)
                    g.longitude = LON0 + math.degrees(3.0 / (6378137.0 * math.cos(math.radians(LAT0))))
                    g.altitude = 30.0
                    gps_pub.publish(g)
                x, y = state["xy"] or (None, None)
                ell = None if x is None else {"a": 3.0, "b": 1.0, "theta": 0.5}
                state["t"] = now
                est_pub.publish(String(data=json.dumps({
                    "t": now, "status": state["status"], "x": x, "y": y, "depth": 2.0, "fix_age": 0.3,
                    "cov": None if x is None else [1.2, 0.4, 0.5], "ellipse": ell})))
            guest.executor.spin_once(timeout_sec=0.02)
            ours.executor.spin_once(timeout_sec=0)

    def clear():
        for v in got.values():
            v.clear()

    env = dict(os.environ, ROS_DOMAIN_ID=str(OURS), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    collector_args = ("--ros-args", "-p", f"port:={PORT}")
    collector = start("guest_export_collector.py", env, *collector_args)
    publisher = start("guest_export_publisher.py", env, "--domain", str(GUEST), "--port", str(PORT))
    try:
        run(8.0)
        check("without GPS: odom, pinger/local and the ellipse go out",
              all(got[k] for k in ("odom", "pinger/local", "pinger/ellipse")), {k: len(v) for k, v in got.items()})
        check("without an anchor: no frame_origin, no pinger/position, no latitude in the ellipse",
              not got["frame_origin"] and not got["pinger/position"] and got["pinger/ellipse"]
              and json.loads(got["pinger/ellipse"][-1].data)["center_latlon"] is None)
        state["gps"] = True
        run(4.0)
        clear()
        run(4.0)
        check("with GPS: every topic arrives", all(got.values()), {k: len(v) for k, v in got.items()})

        o, g, f, p, q = (got[k][-1] for k in ("odom", "gps", "frame_origin", "pinger/local", "pinger/position"))
        e = json.loads(got["pinger/ellipse"][-1].data)
        check("odom: the boat, in odom_local_enu", (o.pose.pose.position.x, o.pose.pose.position.y,
              o.twist.twist.linear.x, o.header.frame_id, o.child_frame_id) == (3.0, 4.0, 0.7, "odom_local_enu", "base_link"))
        check("gps: the fix, to the last bit", g.latitude == LAT0 + math.degrees(4.0 / 6378137.0) and g.altitude == 30.0)
        check("frame_origin: the latitude and longitude of (0, 0)",
              abs(f.latitude - LAT0) < 1e-9 and abs(f.longitude - LON0) < 1e-9, (f.latitude, f.longitude))
        check("frame_origin: about once a second", 3 <= len(got["frame_origin"]) <= 5, len(got["frame_origin"]))
        check("pinger/local: position, depth, covariance",
              (p.pose.pose.position.x, p.pose.pose.position.y, p.pose.pose.position.z, p.header.frame_id) == (X, Y, 2.0, "odom_local_enu")
              and list(p.pose.covariance[:2]) + list(p.pose.covariance[6:8]) == [1.2, 0.4, 0.4, 0.5])
        north, east = math.radians(q.latitude - LAT0) * 6378137.0, math.radians(q.longitude - LON0) * 6378137.0 * math.cos(math.radians(LAT0))
        check("pinger/position: a FIX at the pinger", q.status.status == 0 and math.hypot(east - X, north - Y) < 1e-3
              and list(q.position_covariance[:5]) == [1.2, 0.4, 0.0, 0.4, 0.5], (east, north))
        check("pinger/ellipse: 72 points, the estimate's a and b", e["schema"] == "blueboat_export_ellipse/1"
              and len(e["polygon_latlon"]) == 72 and (e["semi_major_m"], e["semi_minor_m"]) == (3.0, 1.0))
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in (o, g, f, p, q)]
        check("every stamp is UTC now", all(abs(s - time.time()) < 3.0 for s in stamps), stamps)

        pubs = {k: guest.node.get_publishers_info_by_topic(PREFIX + k) for k in TOPICS}
        check("one publisher per topic, of the right type", all(
            len(v) == 1 and v[0].topic_type == f"{TOPICS[k][0].__module__.split('.')[0]}/msg/{TOPICS[k][0].__name__}"
            for k, v in pubs.items()), {k: [i.topic_type for i in v] for k, v in pubs.items()})
        check("QoS: reliable; volatile, except frame_origin: transient local", all(
            i.qos_profile.reliability == ReliabilityPolicy.RELIABLE and i.qos_profile.durability == (
                DurabilityPolicy.TRANSIENT_LOCAL if k == "frame_origin" else DurabilityPolicy.VOLATILE)
            for k, v in pubs.items() for i in v))
        late = []
        guest.node.create_subscription(NavSatFix, PREFIX + "frame_origin", late.append, latched)
        run(0.6)
        check("a late frame_origin subscriber gets it at once", bool(late))

        check("our domain sees no export topic", not any(t.startswith(PREFIX) for t in ours.topics()))
        check("our domain sees no guest node", "blueboat_export" not in ours.node.get_node_names())
        seen = guest.topics()
        check("the guest's domain sees the export topics and no other of ours",
              {PREFIX + k for k in TOPICS} <= seen and not any(
                  t.startswith(("/blueboat/", "/mavros/")) and not t.startswith(PREFIX) for t in seen), sorted(seen))
        check("the guest's domain sees one node of ours",
              set(guest.node.get_node_names()) == {"guest_export_guest", "blueboat_export"}, guest.node.get_node_names())
        subs = guest.node.get_subscriber_names_and_types_by_node("blueboat_export", "/")
        srvs = guest.node.get_service_names_and_types_by_node("blueboat_export", "/")
        check("the publisher subscribes to nothing", subs == [], subs)
        check("the publisher offers no service", srvs == [], srvs)

        state["nan"] = True
        state["status"] = "stale"
        clear()
        run(2.0)
        q = got["pinger/position"][-1]
        check("status stale: NO_FIX, NaN coordinates", q.status.status == -1 and math.isnan(q.latitude) and math.isnan(q.longitude))
        check("a NaN of ours arrives as NaN", math.isnan(got["odom"][-1].pose.covariance[0]))
        state["xy"], state["status"] = None, "no_data"
        run(1.0)
        clear()
        run(2.0)
        check("no estimate: no pinger/local, NO_FIX, an ellipse of nulls", not got["pinger/local"]
              and got["pinger/position"][-1].status.status == -1
              and json.loads(got["pinger/ellipse"][-1].data)["center_local"] is None)
        state.update(xy=(X, Y), status="tracking", nan=False)

        os.killpg(collector.pid, signal.SIGKILL)
        collector.wait(timeout=10)
        run(1.0)
        clear()
        run(5.0)
        check("a killed collector silences the export", not any(got.values()), {k: len(v) for k, v in got.items()})
        collector = start("guest_export_collector.py", env, *collector_args)
        run(8.0)
        check("a restarted collector brings it back", all(got.values()), {k: len(v) for k, v in got.items()})
    finally:
        stop(collector)
        stop(publisher)
        for s in (ours, guest):
            s.executor.shutdown()
            s.node.destroy_node()
            rclpy.shutdown(context=s.context)
    print(f"{len(PASS)} passed, {len(FAIL)} failed")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
