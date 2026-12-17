"""The guest export (owner order, 2026-12-11): the collector in our ROS domain, and
the publisher in domain 40, the one process of ours not on LOCALHOST. Included by
BlueBoat_launch.py (guest_export, default true), Sim_launch.py and Replay_launch.py
(default false).

    ros2 launch blueboat_control guest_export_launch.py      # beside a running mission
"""

# ROS isolation (2026-12-11): every process of this launch joins ROS on this PC only,
# whatever the shell that started it says -- except the publisher, below.
import os as _os

_os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
for _var in ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
    _os.environ.pop(_var, None)

from simple_launch import SimpleLauncher

sl = SimpleLauncher(use_sim_time = False)


def launch_setup():
    sl.node('blueboat_control', 'guest_export_collector.py',
            respawn=True, respawn_delay=5.0)
    sl.node('blueboat_control', 'guest_export_publisher.py',
            output='screen', respawn=True, respawn_delay=5.0,
            additional_env={'ROS_DOMAIN_ID': '40', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'})
    return sl.launch_description()


generate_launch_description = sl.launch_description(opaque_function = launch_setup)
