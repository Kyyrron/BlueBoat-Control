"""
ROS isolation (owner order, 2026-12-11): every process of ours joins ROS on this
PC only (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST), whatever the shell that started
it says. ROS_DOMAIN_ID is never touched. The one exception is
guest_export_publisher.py, which must not import this module.

    import ros_pin; ros_pin.pin(__name__)       # before rclpy.init

ROS-free, standard library only.
"""

import os
import sys

RANGE = "ROS_AUTOMATIC_DISCOVERY_RANGE"


def started_pinned():
    """True when this process was STARTED with LOCALHOST. /proc/<pid>/environ shows
    only the environment at start, and it is what check_ros_isolation.py reads."""
    try:
        with open("/proc/self/environ", "rb") as f:
            return f"{RANGE}=LOCALHOST".encode() in f.read().split(b"\0")
    except OSError:
        return True                             # cannot tell: no restart


def pin(module_name=""):
    """Pin this process. A program (`__main__`) started without the pin restarts
    itself once with it, so that the check tool sees what is true."""
    os.environ[RANGE] = "LOCALHOST"
    for var in ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
        os.environ.pop(var, None)
    if module_name == "__main__" and not started_pinned():
        sys.stdout.flush()
        os.execv(sys.executable, [sys.executable] + sys.orig_argv[1:])
