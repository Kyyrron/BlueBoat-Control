#!/usr/bin/env python3
"""
guest_export_publisher (node `blueboat_export`): the one program of ours the guest
can see (owner order, 2026-12-11; the guest's page is docs/GUEST_EXPORT.md). It
publishes /blueboat/export/* in ROS domain 40 with SUBNET discovery, from the JSON
datagrams guest_export_collector sends to 127.0.0.1.

It never joins our domain, subscribes to nothing and offers no service (the ROS
defaults of a node -- parameter services, /rosout -- are turned off). It repeats
nothing by itself: when the collector stops, the export stops.

Network: only the interface that holds this PC's 192.168.2.x address is used (a
Fast DDS profile); until there is one it waits, and when the address changes it
exits (its launch file starts it again).

    --domain N   tests only: a private domain, on LOCALHOST, any interface
    --port P     the collector's port (41040)
    --interface auto | any
"""

import argparse
import os
import socket
import sys
import tempfile
import time

# Flat beside this file in lib/blueboat_control (installed), or the source tree.
# Never ros_pin here: this is the one program that is not on LOCALHOST.
_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.join(_HERE, "..", "_custom_libraries")):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import json                                         # noqa: E402

import guest_export_lib as gx                       # noqa: E402

ADDRESS_CHECK_S = 5.0


def set_environment(domain, test):
    """This process's ROS environment. Started by hand from another one, the program
    restarts itself once, so that check_ros_isolation.py (which reads the environment
    at start) sees it."""
    want = {"ROS_DOMAIN_ID": str(domain),
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST" if test else "SUBNET"}
    changed = any(os.environ.get(k) != v for k, v in want.items())
    os.environ.update(want)
    for var in ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
        changed = os.environ.pop(var, None) is not None or changed
    if changed:
        sys.stdout.flush()
        os.execv(sys.executable, [sys.executable] + sys.orig_argv[1:])


def restrict_to_guest_interface():
    """Wait for the Base Station network; Fast DDS then uses its interface alone."""
    address = gx.guest_address()
    if address is None:
        print(f"guest_export_publisher: no address in {gx.GUEST_NETWORK} yet: waiting, nothing is published",
              flush=True)
    while address is None:
        time.sleep(2.0)
        address = gx.guest_address()
    with tempfile.NamedTemporaryFile("w", prefix="guest_export_", suffix=".xml", delete=False) as f:
        f.write(gx.fastdds_profile(address))
    for var in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ[var] = f.name
    return address, f.name


def main():
    ap = argparse.ArgumentParser(description="guest export publisher")
    ap.add_argument("--domain", type=int, default=gx.GUEST_DOMAIN)
    ap.add_argument("--port", type=int, default=gx.DEFAULT_PORT)
    ap.add_argument("--interface", choices=("auto", "any"), default="auto")
    args, _ros_args = ap.parse_known_args()
    test = args.domain != gx.GUEST_DOMAIN

    set_environment(args.domain, test)
    address = profile = None
    if args.interface == "auto" and not test:
        address, profile = restrict_to_guest_interface()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", args.port))
    except OSError as exc:
        sys.exit(f"guest_export_publisher: cannot listen on 127.0.0.1:{args.port}: {exc}")
    sock.settimeout(0.5)

    import rclpy
    rclpy.init(args=[])
    error = gx.publisher_env_error(os.environ, rclpy.get_default_context().get_domain_id(),
                                   args.domain if test else None)
    if error:
        sys.exit(f"guest_export_publisher refused: {error}")
    node = make_node()
    if profile:
        os.unlink(profile)              # read when the node was created
    node.get_logger().info(f"Guest export: publishing in domain {args.domain}"
                           + (f" on {address}" if address else ""))
    checked = time.monotonic()
    code = 0
    while rclpy.ok():
        try:
            node.on_datagram(sock.recv(65535))
        except socket.timeout:
            pass
        except KeyboardInterrupt:
            break
        if address and time.monotonic() - checked > ADDRESS_CHECK_S:
            checked = time.monotonic()
            if gx.guest_address() != address:
                print(f"guest_export_publisher: {address} is gone: restarting", flush=True)
                code = 1
                break
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return code


def make_node():
    """The node. Built here, so that rclpy is imported after the environment is set."""
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import String

    class GuestExportPublisher(Node):

        def __init__(self):
            super().__init__(
                'blueboat_export', use_global_arguments=False, enable_rosout=False,
                start_parameter_services=False,
                parameter_overrides=[Parameter('start_type_description_service', value=False)])
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.odom_pub = self.create_publisher(Odometry, '/blueboat/export/odom', qos)
            self.gps_pub = self.create_publisher(NavSatFix, '/blueboat/export/gps', qos)
            self.origin_pub = self.create_publisher(NavSatFix, '/blueboat/export/frame_origin', latched)
            self.local_pub = self.create_publisher(
                PoseWithCovarianceStamped, '/blueboat/export/pinger/local', qos)
            self.position_pub = self.create_publisher(NavSatFix, '/blueboat/export/pinger/position', qos)
            self.ellipse_pub = self.create_publisher(String, '/blueboat/export/pinger/ellipse', qos)
            self.handlers = {"odom": self.odom, "gps": self.gps, "frame_origin": self.origin,
                             "pinger/local": self.local, "pinger/position": self.position,
                             "pinger/ellipse": self.ellipse}

        def on_datagram(self, data):
            try:
                d = json.loads(data)
                self.handlers[d["topic"]](d)
            except (ValueError, KeyError, TypeError, AssertionError) as exc:
                self.get_logger().error(f"datagram dropped: {type(exc).__name__}: {exc}",
                                        throttle_duration_sec=5.0)

        @staticmethod
        def stamp(header, d):
            header.stamp.sec, header.stamp.nanosec = d["stamp"]

        def odom(self, d):
            m = Odometry()
            self.stamp(m.header, d)
            m.header.frame_id, m.child_frame_id = gx.LOCAL_FRAME, d["child_frame_id"]
            p, q = m.pose.pose.position, m.pose.pose.orientation
            v, w = m.twist.twist.linear, m.twist.twist.angular
            p.x, p.y, p.z = map(gx.nan, d["position"])
            q.x, q.y, q.z, q.w = map(gx.nan, d["orientation"])
            v.x, v.y, v.z = map(gx.nan, d["linear"])
            w.x, w.y, w.z = map(gx.nan, d["angular"])
            m.pose.covariance = [gx.nan(c) for c in d["pose_cov"]]
            m.twist.covariance = [gx.nan(c) for c in d["twist_cov"]]
            self.odom_pub.publish(m)

        def gps(self, d):
            m = NavSatFix()
            self.stamp(m.header, d)
            m.header.frame_id = d["frame_id"]
            m.latitude, m.longitude, m.altitude = gx.nan(d["lat"]), gx.nan(d["lon"]), gx.nan(d["alt"])
            m.status.status, m.status.service = d["status"], d["service"]
            m.position_covariance = [gx.nan(c) for c in d["cov"]]
            m.position_covariance_type = d["cov_type"]
            self.gps_pub.publish(m)

        def origin(self, d):
            m = NavSatFix()
            self.stamp(m.header, d)
            m.header.frame_id = gx.LOCAL_FRAME
            m.status.status = NavSatStatus.STATUS_FIX
            m.latitude, m.longitude, m.altitude = gx.nan(d["lat"]), gx.nan(d["lon"]), gx.nan(None)
            self.origin_pub.publish(m)

        def local(self, d):
            m = PoseWithCovarianceStamped()
            self.stamp(m.header, d)
            m.header.frame_id = gx.LOCAL_FRAME
            p = m.pose.pose.position
            p.x, p.y, p.z = gx.nan(d["x"]), gx.nan(d["y"]), gx.nan(d["z"])
            m.pose.pose.orientation.w = 1.0
            m.pose.covariance = [gx.nan(c) for c in d["cov"]]
            self.local_pub.publish(m)

        def position(self, d):
            m = NavSatFix()
            self.stamp(m.header, d)
            m.header.frame_id = gx.LOCAL_FRAME
            m.status.status = NavSatStatus.STATUS_FIX if d["fix"] else NavSatStatus.STATUS_NO_FIX
            m.latitude, m.longitude, m.altitude = gx.nan(d["lat"]), gx.nan(d["lon"]), gx.nan(None)
            m.position_covariance = [gx.nan(c) for c in d["cov"]]
            m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_KNOWN
            self.position_pub.publish(m)

        def ellipse(self, d):
            m = String()
            m.data = gx.dumps(d["json"])
            self.ellipse_pub.publish(m)

    return GuestExportPublisher()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
