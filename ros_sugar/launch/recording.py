"""The ROS recorders of a recipe"""

from __future__ import annotations

import os
import re
from typing import Iterable

import yaml
from launch.actions import ExecuteProcess
from rclpy.qos import ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

# Length of each file, in seconds
FILE_DURATION = 10

# Recorder names. Messages carrying raw bytes go to the second one
STATE, SENSORS = "state", "sensors"

# Messages a recorder can fall behind on a topic before it loses any
_QUEUE_SIZE = {STATE: 2000, SENSORS: 60}


def carries_raw_bytes(ros_type: type) -> bool:
    """Whether a message has a byte array at any depth, as images, point clouds etc

    :param ros_type: ROS message type
    :type ros_type: type
    """
    for field_type in ros_type.get_fields_and_field_types().values():
        if re.match(r"sequence<(uint8|int8|octet)\b", field_type):
            return True
        nested = re.search(r"(\w+)/(\w+)", field_type)
        if nested and carries_raw_bytes(
            get_message("{}/msg/{}".format(*nested.groups()))
        ):
            return True
    return False


def recorder_process(
    name: str, topics: Iterable[str], directory: str
) -> ExecuteProcess:
    """A ROS recorder in its own process, writing to ``<directory>/<name>``

    :param name: `STATE` or `SENSORS`
    :type name: str
    :param topics: Full names of the topics to record
    :type topics: Iterable[str]
    :param directory: Existing directory of the recording
    :type directory: str
    """
    topics = list(topics)
    cmd = ["ros2", "bag", "record", "--storage", "mcap", "--log-level", "warn"]
    cmd += ["--max-bag-duration", str(FILE_DURATION)]
    cmd += ["--output", os.path.join(directory, name)]

    # NOTE: Humble cannot say whatever the publisher offers in an override, so there
    # the recorder keeps its own queue size
    if hasattr(ReliabilityPolicy, "BEST_AVAILABLE"):
        profile = {
            "history": "keep_last",
            "depth": _QUEUE_SIZE[name],
            "reliability": "best_available",
            "durability": "best_available",
        }
        qos_file = os.path.join(directory, f"{name}_qos.yaml")
        with open(qos_file, "w") as file:
            yaml.safe_dump({topic: dict(profile) for topic in topics}, file)
        cmd += ["--qos-profile-overrides-path", qos_file]

    if os.environ.get("ROS_DISTRO", "").lower() == "humble":
        cmd += topics
    else:
        cmd += ["--node-name", f"{name}_recorder", "--disable-keyboard-controls"]
        cmd += ["--topics", *topics]

    # NOTE: A recorder started from a background process can ignore SIGINT, so it gets
    # SIGTERM soon after
    return ExecuteProcess(
        cmd=cmd, name=f"{name}_recorder", output="screen", sigterm_timeout="1"
    )
