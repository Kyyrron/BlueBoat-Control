#!/usr/bin/env python3
"""
guest_export_collector (node `guest_export_collector`): reads the boat's position
and the filtered pinger in OUR ROS domain (LOCALHOST) and sends them, as JSON
datagrams on 127.0.0.1, to guest_export_publisher, which shows them to the guest
in domain 40 (owner order, 2026-12-11; the guest's page is docs/GUEST_EXPORT.md).

Two programs because the discovery range is per process. This one refuses to run
anywhere but on LOCALHOST, outside domain 40. It publishes nothing.

Parameter: port (41040).
"""

import os
import socket
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

# Flat beside this file in lib/blueboat_control (installed), or the source tree.
_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.join(_HERE, "..", "_custom_libraries")):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import guest_export_lib as gx                       # noqa: E402

ORIGIN_PERIOD_S = 1.0


class GuestExportCollector(Node):

    def __init__(self):
        super().__init__('guest_export_collector')
        self.target = ("127.0.0.1", int(self.declare_parameter('port', gx.DEFAULT_PORT).value))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.anchor = gx.Anchor()
        self.anchored = False
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, '/blueboat/odom', self.odom_callback, 10)
        self.create_subscription(NavSatFix, '/mavros/global_position/global', self.gps_callback, be)
        self.create_subscription(String, '/blueboat/pinger/estimate', self.estimate_callback, 10)
        self.create_timer(ORIGIN_PERIOD_S, self.origin_callback)
        self.get_logger().info(f"Guest export: sending to {self.target[0]}:{self.target[1]}")

    def send(self, msg):
        if msg is None:
            return
        try:
            self.sock.sendto(gx.dumps(msg).encode(), self.target)
        except OSError:
            pass                        # no publisher listening: nothing to export

    # Stamps of odom and gps: the receive time (MAVROS stamps read 0 on the real boat).
    def odom_callback(self, m: Odometry):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        v, w = m.twist.twist.linear, m.twist.twist.angular
        self.anchor.on_odom(time.monotonic(), p.x, p.y)
        self.send({"topic": "odom", "stamp": gx.stamp_of(time.time()), "child_frame_id": m.child_frame_id,
                   "position": [p.x, p.y, p.z], "orientation": [q.x, q.y, q.z, q.w],
                   "linear": [v.x, v.y, v.z], "angular": [w.x, w.y, w.z],
                   "pose_cov": [float(c) for c in m.pose.covariance],
                   "twist_cov": [float(c) for c in m.twist.covariance]})

    def gps_callback(self, m: NavSatFix):
        self.anchor.on_gps(time.monotonic(), m.latitude, m.longitude)
        self.send({"topic": "gps", "stamp": gx.stamp_of(time.time()), "frame_id": m.header.frame_id,
                   "lat": m.latitude, "lon": m.longitude, "alt": m.altitude,
                   "status": int(m.status.status), "service": int(m.status.service),
                   "cov": [float(c) for c in m.position_covariance],
                   "cov_type": int(m.position_covariance_type)})

    def estimate_callback(self, m: String):
        try:
            out = gx.from_estimate(m.data, time.time(), self.anchor.fit)
        except (ValueError, TypeError, AttributeError) as exc:
            self.get_logger().error(f"pinger estimate dropped: {exc}", throttle_duration_sec=5.0)
            return
        for msg in out:
            self.send(msg)

    def origin_callback(self):
        fit = self.anchor.fit
        if (fit is not None) != self.anchored:
            self.anchored = fit is not None
            self.get_logger().info("Guest export: " + (
                f"GPS anchor valid (rms {fit.rms_m:.2f} m)" if self.anchored else "GPS anchor lost"))
        self.send(gx.frame_origin(time.time(), fit))


def main():
    error = gx.collector_env_error(os.environ, gx.domain_of(os.environ))
    if error:
        sys.exit(f"guest_export_collector refused: {error}")
    rclpy.init()
    error = gx.collector_env_error(os.environ, rclpy.get_default_context().get_domain_id())
    if error:
        sys.exit(f"guest_export_collector refused: {error}")
    node = GuestExportCollector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
