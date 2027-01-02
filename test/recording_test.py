"""Tests for `Launcher.enable_recording` and the episode actions."""

import json
import os
import shutil
import signal
import subprocess
import sys
import textwrap
import threading
import time
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import rosbag2_py
import yaml
from launch.actions import RegisterEventHandler
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, Image, JointState, LaserScan, PointCloud2
from std_msgs.msg import ByteMultiArray, String
from tf2_msgs.action import LookupTransform
from tf2_msgs.msg import TFMessage
from unique_identifier_msgs.msg import UUID

from ros_sugar import Launcher
from ros_sugar.actions import save_recording, start_recording, stop_recording
from ros_sugar.config import ComponentRunType, QoSConfig
from ros_sugar.core import BaseComponent, Monitor
from ros_sugar.core import component as component_module
from ros_sugar.io import Topic, supported_types
from ros_sugar.launch import recording
from ros_sugar.launch.recording import PluginRecorder, Recording, carries_raw_bytes
from ros_sugar.robot import (
    Feedback,
    Plugin,
    PluginMetadata,
    PluginShmManager,
    RobotCommand,
    RobotPlugin,
    RobotPluginHost,
    RosTopicTransport,
    SdkCallbackTransport,
    SocketFeedbackBus,
)
from ros_sugar.robot.adapters import RobotCommandPublisher


@pytest.mark.parametrize(
    "ros_type", [Image, CompressedImage, PointCloud2, OccupancyGrid, ByteMultiArray]
)
def test_messages_with_raw_bytes(ros_type):
    assert carries_raw_bytes(ros_type)


@pytest.mark.parametrize(
    "ros_type", [JointState, LaserScan, Odometry, String, TFMessage]
)
def test_messages_without_raw_bytes(ros_type):
    assert not carries_raw_bytes(ros_type)


@pytest.fixture
def recorded(monkeypatch, tmp_path):
    """Sets a launcher's recorders up and returns the topics of each"""
    monkeypatch.setattr(recording, "MEMORY", str(tmp_path))
    monkeypatch.setattr(recording, "RECORDINGS", str(tmp_path / "recordings"))

    def setup(launcher):
        # Attach the plugins to a bus, as their hosts do
        for plugin in launcher._plugins.values():
            plugin.set_bus(SocketFeedbackBus("bus_of_the_test"))
        launcher._setup_recorders()
        launcher._recording.close()
        topics = {}
        for process in launcher._launch_group:
            cmd = [
                getattr(part[0], "text", "") for part in process.process_description.cmd
            ]
            # A recorder of the plugin bus is told what to record as JSON
            if cmd[-1].startswith("{"):
                recorder = json.loads(cmd[-1])
                assert recorder["bus_endpoint"] == "bus_of_the_test"
                assert recorder["directory"] == str(launcher._recording.directory)
                topics[recorder["name"]] = {
                    "feedbacks": recorder["feedbacks"],
                    "commands": recorder["commands"],
                }
                continue
            recorder = cmd[cmd.index("--output") + 1].rsplit("/", 1)[1]
            topics[recorder] = [
                arg
                for arg in cmd
                if arg.startswith("/")
                and str(tmp_path) not in arg
                and arg != recording.TICK_TOPIC
            ]
        return topics

    return setup


def test_records_what_is_named_and_transforms(recorded):
    component = BaseComponent(
        component_name="vision",
        inputs=[Topic(name="camera", msg_type="Image")],
        outputs=[Topic(name="/pose", msg_type="Pose")],
    )
    launcher = Launcher()
    launcher.enable_recording(
        components=[component],
        topics=[
            Topic(name="recorded_odom", msg_type="Odometry"),
            Topic(name="pose", msg_type="Pose"),
        ],
    )
    assert recorded(launcher) == {
        "state": ["/tf", "/tf_static", "/recorded_odom", "/pose"],
        "sensors": ["/camera"],
    }
    assert launcher._recording._topics == ["/recorded_odom", "/pose", "/camera"]


def test_the_recording_is_told_of_a_recorder_that_ended_by_itself(recorded):
    launcher = Launcher(robot_plugin=_RecordedRobot())
    launcher.enable_recording(
        topics=[
            Topic(name="pose", msg_type="Pose"),
            Topic(name="front", msg_type="Image"),
            Topic(name="odometry", msg_type="Odometry", use_plugin=True),
            Topic(name="camera", msg_type="Image", use_plugin=True),
        ]
    )
    recorders = ["state", "sensors", "plugin_state", "plugin_sensors"]
    assert list(recorded(launcher)) == recorders
    # Each recorder has a handler for the end of its process
    handlers = [
        entity.event_handler
        for entity in launcher._description.entities
        if isinstance(entity, RegisterEventHandler)
    ]
    assert len(handlers) == len(recorders)

    # Not when it ends cleanly, or by Ctrl-C or SIGTERM
    for code in (None, 0, -2, -15, 130, 143):
        launcher._on_recorder_exit("state", SimpleNamespace(returncode=code), None)
    assert launcher._recording._ended == {}
    launcher._on_recorder_exit("plugin_sensors", SimpleNamespace(returncode=-9), None)
    launcher._on_recorder_exit("state", SimpleNamespace(returncode=1), None)
    assert launcher._recording._ended == {"plugin_sensors": -9, "state": 1}


def test_a_recorder_that_ends_with_the_recipe_is_not_reported(recorded):
    launcher = Launcher()
    launcher.enable_recording(topics=[Topic(name="pose", msg_type="Pose")])
    recorded(launcher)
    launcher._is_shutting_down = True
    launcher._on_recorder_exit("state", SimpleNamespace(returncode=-9), None)
    assert launcher._recording._ended == {}


def test_no_second_recorder_without_large_topics(recorded):
    launcher = Launcher(namespace="robot")
    launcher.enable_recording(topics=[Topic(name="recorded_odom", msg_type="Odometry")])
    assert recorded(launcher) == {
        "state": ["/tf", "/tf_static", "/robot/recorded_odom"]
    }


def test_sound_is_recorded_only_when_named(recorded):
    sound = Topic(name="mic", msg_type="Audio")
    component = BaseComponent(component_name="speech", inputs=[sound])

    launcher = Launcher()
    launcher.enable_recording(components=[component])
    assert "sensors" not in recorded(launcher)

    launcher = Launcher()
    launcher.enable_recording(components=[component], topics=[sound])
    assert recorded(launcher)["sensors"] == ["/mic"]


def test_topics_of_an_absent_plugin_and_fixed_inputs_are_left_out(recorded):
    class FixedInput(Topic):
        """As in embodied-agents: read from a file, never published"""

        fixed = "picture.png"

    component = BaseComponent(component_name="vision")
    component.in_topics = [FixedInput(name="picture", msg_type="Image")]

    launcher = Launcher()
    launcher.enable_recording(
        components=[component],
        topics=[Topic(name="lidar", msg_type="PointCloud2", use_plugin=True)],
    )
    assert recorded(launcher) == {"state": ["/tf", "/tf_static"]}


class _RecordedRobot(RobotPlugin):
    """A robot with entries on ROS topics and others on another transport"""

    def __init__(self):
        self.metadata = PluginMetadata(name="RecordedRobot", vendor="test")
        lidar = RosTopicTransport(
            "lidar",
            topic_name="recorded_robot/points",
            msg_type=supported_types.PointCloud2,
        )
        imu = RosTopicTransport(
            "imu", topic_name="/recorded_robot_imu", msg_type=supported_types.Imu
        )
        states = RosTopicTransport(
            "states",
            topic_name="recorded_robot/joint_states",
            msg_type=supported_types.JointState,
        )
        commands = RosTopicTransport(
            "commands",
            topic_name="recorded_robot/joint_cmd",
            msg_type=supported_types.JointState,
        )
        sdk = SdkCallbackTransport("sdk")
        self.transports = {
            "lidar": lidar,
            "imu": imu,
            "states": states,
            "commands": commands,
            "sdk": sdk,
        }
        self.feedbacks = {
            "lidar": Feedback(
                key="lidar", msg_type=supported_types.PointCloud2, transport=lidar
            ),
            "imu": Feedback(key="imu", msg_type=supported_types.Imu, transport=imu),
            "joint_states": Feedback(
                key="joint_states",
                msg_type=supported_types.JointState,
                transport=states,
            ),
            "odometry": Feedback(
                key="odometry",
                msg_type=supported_types.Odometry,
                transport=sdk,
                decoder=lambda message: message,
            ),
            "camera": Feedback(
                key="camera",
                msg_type=supported_types.Image,
                transport=sdk,
                decoder=lambda message: message,
            ),
        }
        self.commands = {
            "joint_cmd": RobotCommand(
                key="joint_cmd",
                msg_type=supported_types.JointState,
                transport=commands,
                encoder=lambda output: output,
            ),
            "velocity": RobotCommand(
                key="velocity", transport=sdk, encoder=lambda output: output
            ),
        }


def test_plugin_topics_on_ros_are_recorded(recorded):
    component = BaseComponent(
        component_name="recorded_reader",
        inputs=[
            Topic(name="lidar", msg_type="PointCloud2", use_plugin=True),
            Topic(name="imu", msg_type="Imu", use_plugin=True),
            Topic(name="joint_states", msg_type="JointState", use_plugin=True),
        ],
        # Found by its type among the commands
        outputs=[Topic(name="command", msg_type="JointState", use_plugin=True)],
    )
    launcher = Launcher(namespace="robot", robot_plugin=_RecordedRobot())
    launcher.add_pkg([component])
    launcher.enable_recording(components=[component])
    assert recorded(launcher) == {
        "state": [
            "/tf",
            "/tf_static",
            "/recorded_robot_imu",
            "/robot/recorded_robot/joint_states",
            "/robot/recorded_robot/joint_cmd",
        ],
        "sensors": ["/robot/recorded_robot/points"],
    }


def test_a_plugin_topic_read_under_two_names_is_recorded_once(recorded):
    first = BaseComponent(
        component_name="recorded_first_reader",
        inputs=[Topic(name="lidar", msg_type="PointCloud2", use_plugin=True)],
    )
    second = BaseComponent(
        component_name="recorded_second_reader",
        inputs=[Topic(name="cloud", msg_type="PointCloud2", use_plugin=True)],
    )
    launcher = Launcher(robot_plugin=_RecordedRobot())
    launcher.add_pkg([first, second])
    launcher.enable_recording(components=[first, second])
    assert recorded(launcher)["sensors"] == ["/recorded_robot/points"]


def test_a_named_plugin_topic_of_a_publisher_is_recorded_as_a_command(recorded):
    command = Topic(name="command", msg_type="JointState", use_plugin=True)
    component = BaseComponent(component_name="recorded_mover", outputs=[command])
    launcher = Launcher(robot_plugin=_RecordedRobot())
    launcher.add_pkg([component])
    launcher.enable_recording(topics=[command])
    assert recorded(launcher)["state"][2:] == ["/recorded_robot/joint_cmd"]


def test_a_plugin_topic_without_an_entry_is_left_out_with_a_warning(recorded, capfd):
    launcher = Launcher(robot_plugin=_RecordedRobot())
    launcher.enable_recording(
        topics=[
            # Named as an entry of another type
            Topic(name="lidar", msg_type="Imu", use_plugin=True),
            Topic(name="sonar", msg_type="Range", use_plugin=True),
            Topic(name="thermal", msg_type="Image", use_plugin="absent_camera"),
        ]
    )
    assert recorded(launcher) == {"state": ["/tf", "/tf_static"]}
    warnings = capfd.readouterr().out
    assert "Not recording 'lidar': Plugin 'RecordedRobot' feedback" in warnings
    assert "Not recording 'sonar': plugin 'RecordedRobot' has no entry" in warnings
    assert "Not recording 'thermal': the plugin it uses is not attached" in warnings


def test_plugin_feedback_that_is_not_on_ros_is_recorded_from_the_bus(recorded):
    reader = BaseComponent(
        component_name="recorded_bus_reader",
        inputs=[Topic(name="odometry", msg_type="Odometry", use_plugin=True)],
    )
    launcher = Launcher(robot_plugin=_RecordedRobot())
    launcher.add_pkg([reader])
    launcher.enable_recording(
        components=[reader],
        topics=[
            # The same feedback under another name
            Topic(name="robot_odometry", msg_type="Odometry", use_plugin=True),
            Topic(name="camera", msg_type="Image", use_plugin=True),
        ],
    )
    assert recorded(launcher) == {
        "state": ["/tf", "/tf_static"],
        "plugin_state": {
            "feedbacks": {"recordedrobot": ["odometry"]},
            "commands": {},
        },
        "plugin_sensors": {
            "feedbacks": {"recordedrobot": ["camera"]},
            "commands": {},
        },
    }
    assert launcher._recording._topics == [
        "/plugin/recordedrobot/feedback/odometry",
        "/plugin/recordedrobot/feedback/camera",
    ]


@pytest.mark.parametrize("named_by", ["component", "topic"])
def test_a_plugin_command_that_is_not_on_ros_is_recorded_from_the_bus(
    recorded, named_by
):
    command = Topic(name="velocity", msg_type="Twist", use_plugin=True)
    component = BaseComponent(component_name="recorded_driver", outputs=[command])
    plugin = _RecordedRobot()
    launcher = Launcher(robot_plugin=plugin)
    launcher.add_pkg([component])
    if named_by == "component":
        launcher.enable_recording(components=[component])
    else:
        launcher.enable_recording(topics=[command])
    assert recorded(launcher) == {
        "state": ["/tf", "/tf_static"],
        "plugin_state": {
            "feedbacks": {},
            "commands": {"recordedrobot": {"velocity": "geometry_msgs/msg/Twist"}},
        },
    }
    # Check that a component is told, also in a process of its own
    assert plugin.recorded_commands == {"velocity"}
    assert Plugin.from_spec(plugin.to_spec()).recorded_commands == {"velocity"}


def test_a_plugin_is_told_of_no_recorded_command_on_ros(recorded):
    command = Topic(name="command", msg_type="JointState", use_plugin=True)
    component = BaseComponent(component_name="recorded_ros_mover", outputs=[command])
    plugin = _RecordedRobot()
    launcher = Launcher(robot_plugin=plugin)
    launcher.add_pkg([component])
    launcher.enable_recording(components=[component])
    assert "plugin_state" not in recorded(launcher)
    assert plugin.recorded_commands == frozenset()


def test_a_latched_topic_is_recorded_as_sent_once(recorded):
    latched = QoSConfig(durability=DurabilityPolicy.TRANSIENT_LOCAL)
    launcher = Launcher()
    launcher.enable_recording(
        topics=[
            Topic(name="recorded_map", msg_type="OccupancyGrid", qos_profile=latched),
            Topic(name="recorded_costmap", msg_type="OccupancyGrid"),
        ]
    )
    assert recorded(launcher) == {
        "state": ["/tf", "/tf_static", "/recorded_map"],
        "sensors": ["/recorded_costmap"],
    }
    assert launcher._recording._sent_once == {"state": {"/tf_static", "/recorded_map"}}


@pytest.mark.parametrize(
    "distro, names_the_action",
    [("humble", False), ("jazzy", False), ("kilted", True), ("lyrical", False)],
)
def test_the_action_of_a_component_is_recorded(
    recorded, monkeypatch, distro, names_the_action
):
    monkeypatch.setenv("ROS_DISTRO", distro)
    component = BaseComponent(
        component_name="recorded_arm", main_action_type=LookupTransform
    )
    component.run_type = ComponentRunType.ACTION_SERVER
    launcher = Launcher(namespace="robot")
    launcher.enable_recording(components=[component])

    action = "/robot/recorded_arm/lookup_transform"
    topics = [
        "/tf",
        "/tf_static",
        f"{action}/goal",
        f"{action}/_action/feedback",
        f"{action}/_action/status",
    ]
    if names_the_action:
        topics.append(action)
    assert recorded(launcher) == {"state": topics}
    assert launcher._recorded_actions == {action: LookupTransform}
    cmd = [part[0].text for part in launcher._launch_group[0].process_description.cmd]
    assert "--include-hidden-topics" in cmd
    assert ("--actions" in cmd) == names_the_action


def test_no_action_is_recorded_of_a_component_that_serves_none(recorded):
    # Give the component an action type, without running it as an action server
    component = BaseComponent(
        component_name="recorded_arm", main_action_type=LookupTransform
    )
    launcher = Launcher()
    launcher.enable_recording(components=[component])
    assert recorded(launcher) == {"state": ["/tf", "/tf_static"]}
    assert launcher._recorded_actions == {}
    cmd = [part[0].text for part in launcher._launch_group[0].process_description.cmd]
    assert "--include-hidden-topics" not in cmd


@pytest.mark.parametrize("is_recorded", [True, False])
def test_only_a_recorded_action_server_publishes_its_goals(monkeypatch, is_recorded):
    class Stub:
        def __init__(self, *args, **_):
            self.args, self.sent = args, []

        def publish(self, msg):
            self.sent.append(msg)

    arm = BaseComponent(component_name="recorded_arm", main_action_type=LookupTransform)
    arm.run_type = ComponentRunType.ACTION_SERVER
    arm.config._recorded = is_recorded
    monkeypatch.setattr(component_module, "ActionServer", Stub)
    for name in ("create_client", "create_service", "create_publisher"):
        monkeypatch.setattr(arm, name, Stub)
    monkeypatch.setattr(arm, "get_name", lambda: "recorded_arm")
    monkeypatch.setattr(arm, "get_logger", lambda: SimpleNamespace(info=print))
    arm.create_all_action_servers()

    # Accept a goal
    goal = SimpleNamespace(
        goal_id=UUID(uuid=list(range(16))),
        request=LookupTransform.Goal(target_frame="cup"),
        execute=lambda: None,
    )
    arm._main_action_handle_accepted_callback(goal)

    publisher = arm._main_goals_publisher
    if not is_recorded:
        assert publisher is None
        return
    assert publisher.args[1] == "recorded_arm/lookup_transform/goal"
    (sent,) = publisher.sent
    assert bytes(sent.goal_id.uuid) == bytes(range(16))
    assert sent.goal.target_frame == "cup"


def test_a_recorded_component_is_told_and_names_more_topics(recorded):
    class Planner(BaseComponent):
        @property
        def recording_topics(self):
            return [Topic(name="planner/steps", msg_type="String")]

    component = Planner(component_name="recorded_planner")
    other = BaseComponent(component_name="other")
    launcher = Launcher()
    launcher.enable_recording(components=[component])
    assert recorded(launcher) == {"state": ["/tf", "/tf_static", "/planner/steps"]}
    assert not other.config._recorded
    # Check that the process of the component gets to know it
    config = type(component.config)()
    config.from_json(component._config_json)
    assert config._recorded


def test_something_has_to_be_named():
    with pytest.raises(ValueError):
        Launcher().enable_recording()


@pytest.fixture
def running(monkeypatch, tmp_path):
    """A recording whose recorders are played by the test"""
    monkeypatch.setattr(recording, "MEMORY", str(tmp_path))
    monkeypatch.setattr(recording, "RECORDINGS", str(tmp_path / "recordings"))
    monkeypatch.setattr(recording, "_CHECK_PERIOD", 0.02)

    class Played(Recording):
        files = 0

        def write(self, size=1000, seconds=0.1, sent_once=()):
            """One file of both recorders, written for some time, then closed. A
            recorder with topics that are sent once writes a real file, with the
            given messages of them as (topic, message)"""
            paths = []
            for name in ("state", "sensors"):
                (self.directory / name).mkdir(exist_ok=True)
                paths.append(self.directory / name / f"{name}_{self.files}.mcap")
                content = recording._MCAP_MAGIC + bytes(size) + recording._MCAP_MAGIC
                if name in self._sent_once:
                    content = real_file(tmp_path / "bag", sent_once)
                paths[-1].write_bytes(content[: -len(recording._MCAP_MAGIC)])
            self.files += 1
            time.sleep(seconds)
            for path in paths:
                with open(path, "ab") as file:
                    file.write(recording._MCAP_MAGIC)
            checked(self)

        def sent_once(self, number):
            """The messages in the file an episode names for what was sent once"""
            path = self.episodes_directory / self.episode(number)["sent_once"]
            return messages_in(path)

        def in_memory(self):
            return sorted(path.name for path in self.directory.glob("*/*.mcap"))

        def episode(self, number):
            path = self.episodes_directory / f"episode_{number}.json"
            return json.loads(path.read_text())

        def on_disk(self):
            return sorted(path.name for path in self.episodes_directory.glob("*.mcap"))

    started = []

    def start(keep_before=30.0, max_memory=1.0, max_disk=20.0, sent_once=()):
        played = Played(keep_before, max_memory, max_disk)
        started.append(played)
        played.recorder("state", [], sent_once)
        played.recorder("sensors", [])
        return played

    yield start
    for played in started:
        if played.directory.exists():
            played.close()


def checked(played):
    """Waits for a check of the thread that starts from now, and for its end"""
    deadline = time.monotonic() + 30
    # Wait for the check after it too, which starts when it has ended
    for _ in range(2):
        since = time.monotonic()
        while played._thread.is_alive() and played._last_check <= since:
            assert time.monotonic() < deadline
            time.sleep(0.005)


def both(*numbers):
    return sorted(f"{name}_{i}.mcap" for i in numbers for name in ("state", "sensors"))


def real_file(bag, messages):
    """The bytes of a file as a recorder writes it, with (topic, message) pairs"""
    shutil.rmtree(bag, ignore_errors=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    for number, (topic, message) in enumerate(messages):
        package = type(message).__module__.split(".")[0]
        about = {
            "name": topic,
            "type": f"{package}/msg/{type(message).__name__}",
            "serialization_format": "cdr",
        }
        try:
            writer.create_topic(rosbag2_py.TopicMetadata(**about))
        except TypeError:
            writer.create_topic(rosbag2_py.TopicMetadata(id=number, **about))
        writer.write(topic, serialize_message(message), time.time_ns())
    writer.close()
    return next(bag.glob("*.mcap")).read_bytes()


def messages_in(path):
    """The messages of the map and the fixed transforms in a file, by topic"""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {"/map": OccupancyGrid, "/tf_static": TFMessage}
    messages = {}
    while reader.has_next():
        topic, data = reader.read_next()[:2]
        messages.setdefault(topic, []).append(deserialize_message(data, types[topic]))
    return messages


def test_an_episode_is_moved_to_disk_and_the_rest_deleted(running):
    played = running(keep_before=0.0)
    played.write()
    played.write()
    assert played.in_memory() == []

    assert played.start_episode({"task": "pick up the cup"})[0]
    played.write()
    assert played.episode(1)["status"] == "recording"
    assert played.episode(1)["end"] is None
    played.write()
    assert played.stop_episode()[0]
    played.write()
    played.write()

    episode = played.episode(1)
    assert episode["task"] == "pick up the cup"
    assert episode["status"] == "saved"
    assert datetime.fromisoformat(episode["start"]) < datetime.fromisoformat(
        episode["end"]
    )
    assert set(both(2, 3, 4)) <= set(episode["files"])
    assert "state_0.mcap" not in episode["files"]
    assert played.on_disk() == sorted(episode["files"])
    assert played.in_memory() == []


def test_an_episode_names_the_topics_of_the_recipe(running):
    played = running()
    played.recorder("state", ["/tf", "/tf_static", "/odom"])
    played.recorder("sensors", ["/camera"])
    assert played.start_episode({"task": "pick up the cup"})[0]
    played.write()
    assert played.episode(1)["topics"] == ["/odom", "/camera"]


def test_an_event_keeps_what_was_before_it_and_shares_files(running):
    played = running()
    for _ in range(5):
        played.write()
    assert played.keep_episode(before=0.2, after=0.1, reason="person")[0]
    assert played.keep_episode(before=0.4, after=0.1, reason="stop")[0]
    played.write()
    played.write()

    first, second = played.episode(1), played.episode(2)
    assert first["status"] == second["status"] == "saved"
    assert (first["reason"], second["reason"]) == ("person", "stop")
    assert set(both(4, 5)) <= set(first["files"]) < set(second["files"])
    assert "state_0.mcap" not in second["files"]
    # Once each, and nothing that no episode needs
    assert played.on_disk() == sorted(second["files"])
    assert "state_0.mcap" in played.in_memory()


def test_a_started_episode_holds_what_came_just_before_it(running):
    played = running()
    played.write()
    called = datetime.now().astimezone()
    assert played.start_episode({"task": ""})[0]
    played.write()

    episode = played.episode(1)
    assert datetime.fromisoformat(episode["start"]) < called
    assert set(both(0)) <= set(episode["files"])


def test_a_started_episode_does_not_claim_what_was_deleted(running):
    created = datetime.now().astimezone()
    played = running(keep_before=0.0)
    played.write()
    assert played.in_memory() == []
    assert played.start_episode({"task": ""})[0]
    played.write()
    assert datetime.fromisoformat(played.episode(1)["start"]) > created


def test_one_started_episode_at_a_time(running):
    played = running()
    assert not played.stop_episode()[0]
    assert played.start_episode({"task": ""})[0]
    assert not played.start_episode({"task": ""})[0]
    assert played.keep_episode(before=1, after=1)[0]
    assert played.stop_episode()[0]
    assert not played.stop_episode()[0]
    assert played.start_episode({"task": ""})[0]


def test_every_goal_has_an_episode_of_its_own(running):
    played = running()
    played.write()
    task = {"action": "/planner/task", "goal_id": "a1", "goal": {"task": "tidy up"}}
    step = {"action": "/arm/move", "goal_id": "b2", "goal": {"mode": "pose"}}
    assert played.start_episode({"task": "by the recipe"})[0]
    assert played.start_episode(task)[0]
    assert played.start_episode(step)[0]
    # Not a second one for the same goal
    assert not played.start_episode(step)[0]
    played.write()
    assert played.stop_episode("b2", "aborted")[0]
    assert not played.stop_episode("b2", "aborted")[0]
    played.write()
    # The episode of the recipe ends without the ones of the goals
    assert played.stop_episode()[0]
    assert not played.stop_episode()[0]
    assert played.stop_episode("a1", "succeeded")[0]
    played.write()
    played.write()

    first, second, third = (played.episode(number) for number in (1, 2, 3))
    assert first["task"] == "by the recipe" and "result" not in first
    assert (second["action"], second["goal_id"]) == ("/planner/task", "a1")
    assert (second["goal"], second["result"]) == ({"task": "tidy up"}, "succeeded")
    assert (third["goal"], third["result"]) == ({"mode": "pose"}, "aborted")
    assert first["status"] == second["status"] == third["status"] == "saved"
    # The goal inside the other ends first, and no file is saved twice
    assert datetime.fromisoformat(third["end"]) < datetime.fromisoformat(second["end"])
    assert set(third["files"]) < set(second["files"])
    assert played.on_disk() == sorted(second["files"])


def test_a_topic_sent_once_is_left_out_of_the_recorder_settings(running):
    played = running()
    played.recorder("state", ["/tf", "/tf_static"], ["/tf_static"])
    settings = played.directory / "state_qos.yaml"
    # Expect no settings on Humble
    if not hasattr(ReliabilityPolicy, "BEST_AVAILABLE"):
        assert not settings.exists()
        return
    assert set(yaml.safe_load(settings.read_text())) == {recording.TICK_TOPIC, "/tf"}


def test_what_is_sent_once_is_saved_with_every_episode(running):
    played = running(keep_before=0.0, sent_once=["/map", "/tf_static"])
    grid = OccupancyGrid()
    grid.info.width = 3
    camera = TFMessage(transforms=[TransformStamped(child_frame_id="camera")])

    # Start before the file with them is closed
    assert played.start_episode({"task": ""})[0]
    played.write(sent_once=[("/map", grid), ("/tf_static", camera)])
    assert played.stop_episode()[0]
    played.write()
    played.write()
    # Start when that file is long deleted
    assert played.start_episode({"task": ""})[0]
    played.write()
    assert played.stop_episode()[0]
    played.write()
    played.write()

    for number in (1, 2):
        episode = played.episode(number)
        assert episode["status"] == "saved"
        assert episode["sent_once"] == "sent_once_0.mcap"
        assert "sent_once_0.mcap" not in episode["files"]
    assert "state_0.mcap" not in played.episode(2)["files"]
    assert played.in_memory() == []
    (saved,) = played.sent_once(2)["/map"]
    assert saved.info.width == 3
    (saved,) = played.sent_once(2)["/tf_static"]
    assert [transform.child_frame_id for transform in saved.transforms] == ["camera"]


def test_fixed_transforms_of_all_nodes_are_saved_as_one_message(running):
    played = running(keep_before=0.0, sent_once=["/tf_static"])
    camera = TFMessage(transforms=[TransformStamped(child_frame_id="camera")])
    lidar = TFMessage(transforms=[TransformStamped(child_frame_id="lidar")])
    played.write(sent_once=[("/tf_static", camera)])
    played.write(sent_once=[("/tf_static", lidar)])

    assert played.keep_episode(before=0, after=0)[0]
    played.write()
    played.write()
    (saved,) = played.sent_once(1)["/tf_static"]
    assert [transform.child_frame_id for transform in saved.transforms] == [
        "camera",
        "lidar",
    ]


def test_a_new_file_is_written_only_for_a_message_that_differs(running):
    played = running(keep_before=0.0, sent_once=["/map"])
    old, new = OccupancyGrid(), OccupancyGrid()
    new.info.width = 5
    for grid in (old, old, new):
        played.write(sent_once=[("/map", grid)])
        assert played.keep_episode(before=0, after=0)[0]
        played.write()
        played.write()

    assert [played.episode(number)["sent_once"] for number in (1, 2, 3)] == [
        "sent_once_0.mcap",
        "sent_once_0.mcap",
        "sent_once_1.mcap",
    ]
    (saved,) = played.sent_once(3)["/map"]
    assert saved.info.width == 5


def test_the_same_message_in_other_bytes_gets_no_new_file(running, monkeypatch):
    played = running(keep_before=0.0, sent_once=["/map"])
    grid = serialize_message(OccupancyGrid())
    # Set the bytes that pad the empty frame name
    padded = [grid[:17] + bytes([value] * 3) + grid[20:] for value in (0, 0xAB)]
    assert deserialize_message(padded[1], OccupancyGrid) == OccupancyGrid()
    for data in padded:
        monkeypatch.setattr(
            sys.modules[__name__], "serialize_message", lambda _, data=data: data
        )
        played.write(sent_once=[("/map", OccupancyGrid())])
        assert played.keep_episode(before=0, after=0)[0]
        played.write()
        played.write()

    assert [played.episode(number)["sent_once"] for number in (1, 2)] == [
        "sent_once_0.mcap",
        "sent_once_0.mcap",
    ]


def test_a_damaged_file_is_skipped_for_what_is_sent_once(running):
    played = running(keep_before=0.0, sent_once=["/map"])
    (played.directory / "state").mkdir()
    damaged = recording._MCAP_MAGIC + bytes(1000) + recording._MCAP_MAGIC
    (played.directory / "state" / "state_damaged.mcap").write_bytes(damaged)
    checked(played)

    assert played.keep_episode(before=0, after=0)[0]
    played.write()
    played.write()
    assert played.episode(1)["status"] == "saved"
    assert "sent_once" not in played.episode(1)


def test_an_error_in_one_check_does_not_end_the_recording(running, monkeypatch):
    played = running(keep_before=0.0)
    find, failed = played._find_finished_files, []

    def fail_once(recorders_ended):
        if not failed:
            failed.append(True)
            raise ValueError("unexpected")
        find(recorders_ended)

    monkeypatch.setattr(played, "_find_finished_files", fail_once)
    assert played.start_episode({"task": "pick up the cup"})[0]
    played.write()
    assert played.stop_episode()[0]
    played.write()
    played.write()

    assert failed
    assert played.episode(1)["status"] == "saved"
    assert played.in_memory() == []


def test_an_error_in_the_last_check_still_frees_the_memory(running, monkeypatch):
    played = running()
    played.start_episode({"task": "walk"})
    played.write()

    def fail(recorders_ended):
        raise ValueError("unexpected")

    monkeypatch.setattr(played, "_find_finished_files", fail)
    played.close()

    assert not played.directory.exists()


def test_an_episode_is_cut_short_when_the_recipe_ends(running):
    played = running()
    played.start_episode({"task": "walk"})
    played.write()
    # The recorder was ended while writing it
    (played.directory / "state" / "state_1.mcap").write_bytes(b"unfinished")
    played.close()

    episode = played.episode(1)
    assert episode["status"] == "cut_short"
    assert episode["end"] is not None
    assert played.on_disk() == sorted(episode["files"])
    assert "state_1.mcap" in episode["files"]
    assert not played.directory.exists()


def test_a_cut_short_episode_ends_where_its_files_end(running):
    played = running()
    played.start_episode({"task": "walk"})
    played.write()
    # The recipe takes long to end after the recorders
    time.sleep(0.4)
    assert played.keep_episode(before=0, after=1, reason="late")[0]
    closing = datetime.now().astimezone()
    played.close()

    first, late = played.episode(1), played.episode(2)
    assert first["status"] == late["status"] == "cut_short"
    assert datetime.fromisoformat(first["end"]) < closing - timedelta(seconds=0.2)
    assert sorted(first["files"]) == both(0)
    # Nothing was recorded for the one that came after the files
    length = datetime.fromisoformat(late["end"]) - datetime.fromisoformat(late["start"])
    assert abs(length) < timedelta(seconds=0.01)
    assert late["files"] == []


def test_memory_limit(running):
    played = running(max_memory=1e-4)  # 100 kB
    for _ in range(5):
        played.write(size=20_000)
    # The oldest ones made room
    assert played.in_memory() == both(3, 4)

    # An episode does not claim the time that was deleted
    asked = datetime.now().astimezone() - timedelta(seconds=30)
    assert played.keep_episode(before=30, after=0)[0]
    played.write()
    played.write()
    episode = played.episode(1)
    assert episode["status"] == "saved"
    assert datetime.fromisoformat(episode["start"]) > asked + timedelta(seconds=29)


def test_files_of_an_episode_wait_for_a_disk_with_room(running, monkeypatch):
    copy = shutil.copyfile

    def full(*_):
        raise OSError("No space left on device")

    played = running(max_memory=1e-4)
    played.start_episode({"task": ""})
    monkeypatch.setattr(shutil, "copyfile", full)
    played.write(size=20_000)
    assert played.in_memory() == both(0)
    monkeypatch.setattr(shutil, "copyfile", copy)
    played.write(size=20_000)
    assert played.on_disk() == both(0, 1)

    monkeypatch.setattr(shutil, "copyfile", full)
    for _ in range(4):
        played.write(size=20_000)
    monkeypatch.setattr(shutil, "copyfile", copy)
    played.stop_episode()
    played.write()
    played.write()
    episode = played.episode(1)
    assert episode["status"] == "incomplete"
    assert episode["lost_files"]
    assert set(episode["lost_files"]) <= set(both(2, 3))
    assert played.on_disk() == sorted(episode["files"])


def test_recording_stops_at_the_limit_on_disk(running, capfd):
    # Room for 200 kB on disk, next to the 100 kB that the memory can hold
    played = running(keep_before=0.0, max_memory=1e-4, max_disk=3e-4)
    assert played.start_episode({"task": "walk"})[0]
    for _ in range(8):
        played.write(size=20_000)

    # The episode ended after the fifth pair of files, with what was in memory
    assert played.on_disk() == both(0, 1, 2, 3, 4, 5)
    on_disk = sum(path.stat().st_size for path in played.episodes_directory.iterdir())
    assert on_disk <= 300_000
    episode = played.episode(1)
    assert episode["status"] == "cut_short"
    assert sorted(episode["files"]) == both(0, 1, 2, 3, 4, 5)
    assert datetime.fromisoformat(episode["end"]) < datetime.now().astimezone()

    # Nothing more is recorded, and it is said once
    started, why = played.start_episode({"task": "walk on"})
    assert not started and "limit of 0.0003 GB" in why
    assert not played.keep_episode(before=0, after=1)[0]
    assert not played.stop_episode()[0]
    played.write(size=20_000)
    assert played.on_disk() == both(0, 1, 2, 3, 4, 5)
    assert not (played.episodes_directory / "episode_2.json").exists()
    assert capfd.readouterr().out.count("no room under their limit of 0.0003 GB") == 1


def test_recording_goes_on_when_space_is_freed_on_disk(running, monkeypatch, capfd):
    monkeypatch.setattr(recording, "_DISK_CHECK_PERIOD", 0.05)
    # Room for 800 kB on disk, next to the 200 kB that the memory can hold
    played = running(keep_before=0.0, max_memory=2e-4, max_disk=1e-3)
    played.start_episode({"task": "walk"})
    for _ in range(10):
        played.write(size=50_000)
    assert played.on_disk() == both(*range(9))
    assert not played.start_episode({"task": "walk on"})[0]

    # Free less than the memory can hold
    for name in both(0):
        (played.episodes_directory / name).unlink()
    played.write(size=50_000)
    assert not played.start_episode({"task": "walk on"})[0]

    for name in both(1, 2, 3, 4, 5):
        (played.episodes_directory / name).unlink()
    played.write(size=50_000)
    assert played.start_episode({"task": "walk on"})[0]
    played.write(size=50_000)
    played.stop_episode()
    played.write(size=50_000)
    played.write(size=50_000)
    assert played.episode(2)["status"] == "saved"
    assert set(played.episode(2)["files"]) <= set(played.on_disk())
    said = capfd.readouterr().out
    assert said.count("no room under their limit") == 1
    assert said.count("recording goes on") == 1


def test_the_limit_on_disk_counts_the_recordings_of_all_recipes(
    running, tmp_path, capfd
):
    earlier = tmp_path / "recordings" / "patrol_20261201_080000"
    earlier.mkdir(parents=True)
    (earlier / "sensors_0.mcap").write_bytes(bytes(150_000))
    played = running(max_memory=1e-4, max_disk=2e-4)  # 100 kB and 200 kB

    assert "no room under their limit" in capfd.readouterr().out
    assert not played.start_episode({"task": "walk"})[0]
    played.write()
    assert not played.episodes_directory.exists()
    assert (earlier / "sensors_0.mcap").exists()


def test_memory_of_a_killed_recipe_is_freed(running, tmp_path):
    killed = tmp_path / "ros_sugar_recording_killed"
    killed.mkdir()
    (killed / "state_0.mcap").write_bytes(b"")
    first = running()
    second = running()
    assert not killed.exists()
    assert first.directory.exists() and second.directory.exists()


def kill(played):
    """Ends a recording as a killed recipe does: nothing is saved or freed"""
    played._closing.set()
    played._thread.join()
    os.close(played._directory_lock)
    if played._run_lock is not None:
        os.close(played._run_lock)


def closed_file(played, name, closed_at):
    """A file that a recorder closed at the given time, as the thread finds it"""
    recorder = name.rsplit("_", 1)[0]
    written = played.directory / recorder / f"{name}.written"
    written.parent.mkdir(exist_ok=True)
    written.write_bytes(recording._MCAP_MAGIC + bytes(1000) + recording._MCAP_MAGIC)
    os.utime(written, (closed_at, closed_at))
    written.rename(written.with_suffix(".mcap"))


def test_a_killed_recipe_leaves_its_episodes_for_a_repair(running, capfd):
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    played.write()
    # The state recorder closed its last file three seconds after the other
    now = time.time()
    closed_file(played, "sensors_1", now + 2)
    closed_file(played, "state_1", now + 5)
    # An episode that was stopped before the kill, but not saved yet
    played.keep_episode(before=0, after=1, reason="mark")
    checked(played)
    assert played.on_disk() == both(0, 1)
    stopped = played.episode(2)["end"]
    assert played.episode(2)["status"] == "recording"
    half = played.episodes_directory / "sensors_2.part"
    half.write_bytes(b"half a file")
    kill(played)
    lock = played.episodes_directory / "recording.lock"
    assert lock.read_text().split() == ["state", "sensors"]
    capfd.readouterr()

    # The next recipe only tells of it
    again = running()
    said = capfd.readouterr().out
    assert (
        f"unfinished in {recording.RECORDINGS}: {played.episodes_directory.name}"
        in said
    )
    assert "recordings repair" in said
    assert not played.directory.exists()
    assert played.episode(1)["status"] == "recording"
    assert played.episode(1)["end"] is None

    assert Recording.repair() == {played.episodes_directory.name: (2, 0)}
    episode = played.episode(1)
    assert episode["status"] == "cut_short"
    assert sorted(episode["files"]) == both(0, 1)
    # It ends where the files of both recorders end
    end = datetime.fromisoformat(episode["end"]).timestamp()
    assert end == pytest.approx(now + 2, abs=0.001)
    assert episode["task"] == "walk"
    # The stopped one keeps its end
    marked = played.episode(2)
    assert marked["status"] == "cut_short"
    assert datetime.fromisoformat(marked["end"]) == datetime.fromisoformat(stopped)
    assert not half.exists() and not lock.exists()

    assert Recording.repair() == {}
    running()
    assert "unfinished" not in capfd.readouterr().out
    assert again.directory.exists()


def test_a_run_folder_has_its_lock_file_while_an_episode_is_not_on_disk(running, capfd):
    played = running(keep_before=0.0)
    lock = played.episodes_directory / "recording.lock"
    played.write()
    assert not lock.exists()
    played.start_episode({"task": "walk"})
    played.write()
    assert lock.exists()

    # Another recipe leaves a running one alone
    capfd.readouterr()
    running()
    assert "unfinished" not in capfd.readouterr().out
    assert Recording.repair() == {}
    assert played.episode(1)["status"] == "recording"

    played.stop_episode()
    played.write()
    played.write()
    assert played.episode(1)["status"] == "saved"
    assert not lock.exists()

    # A recipe killed between two episodes leaves nothing to repair
    kill(played)
    running()
    assert "unfinished" not in capfd.readouterr().out


def test_a_repair_names_only_the_files_that_are_on_disk(running):
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    played.write()
    played.write()
    # A file was removed by hand before the kill
    (played.episodes_directory / "sensors_1.mcap").unlink()
    closed_at = os.path.getmtime(played.episodes_directory / "sensors_0.mcap")
    kill(played)
    running()

    assert Recording.repair() == {played.episodes_directory.name: (1, 0)}
    episode = played.episode(1)
    assert sorted(episode["files"]) == [
        "sensors_0.mcap",
        "state_0.mcap",
        "state_1.mcap",
    ]
    end = datetime.fromisoformat(episode["end"]).timestamp()
    assert end == pytest.approx(closed_at, abs=0.001)


def test_a_repair_ends_an_episode_at_its_start_without_a_file_of_each_recorder(
    running,
):
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    # Only one recorder got a file to disk before the kill
    closed_file(played, "state_0", time.time())
    checked(played)
    assert played.on_disk() == ["state_0.mcap"]
    kill(played)
    running()

    assert Recording.repair() == {played.episodes_directory.name: (1, 0)}
    episode = played.episode(1)
    assert episode["status"] == "cut_short"
    assert episode["files"] == ["state_0.mcap"]
    length = datetime.fromisoformat(episode["end"]) - datetime.fromisoformat(
        episode["start"]
    )
    assert abs(length) < timedelta(seconds=0.001)


def test_a_repair_removes_an_episode_with_no_file_on_disk(running):
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    played.write()
    played.stop_episode()
    played.write()
    played.write()
    # An episode that got no file to disk before the kill
    played.start_episode({"task": "turn"})
    checked(played)
    assert played.episode(2)["files"] == []
    kill(played)
    running()

    run = played.episodes_directory
    assert Recording.repair() == {run.name: (0, 1)}
    assert [path.name for path in run.glob("episode_*.json")] == ["episode_1.json"]
    assert played.episode(1)["status"] == "saved"
    assert played.on_disk() == sorted(played.episode(1)["files"])


def test_a_repair_removes_a_run_whose_only_episode_has_no_file_on_disk(running):
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    checked(played)
    kill(played)
    running()

    assert Recording.repair() == {played.episodes_directory.name: (0, 1)}
    assert not played.episodes_directory.exists()
    assert Recording.repair() == {}


def test_the_recordings_tool_closes_the_episodes_of_a_killed_recipe(
    running, monkeypatch, tmp_path
):
    home = tmp_path / "home"
    monkeypatch.setattr(recording, "RECORDINGS", str(home / "emos" / "recordings"))
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    played.write()
    # An episode that got no file to disk before the kill
    played.keep_episode(before=0, after=1, reason="mark")
    checked(played)
    kill(played)
    running()

    run = played.episodes_directory
    for said in (
        f"{run.name}: closed 1 recording episodes, removed 1 with no data on disk",
        "Nothing to repair in ~/emos/recordings",
    ):
        done = recordings_tool(home, "repair")
        assert done.returncode == 0, done.stderr
        assert said in done.stdout
    assert played.episode(1)["status"] == "cut_short"
    assert not (run / "episode_2.json").exists()


def recordings_tool(home, *arguments):
    """Runs the recordings tool with the recordings of a home folder"""
    tool = Path(__file__).parent.parent / "scripts" / "recordings"
    return subprocess.run(
        [sys.executable, str(tool), *arguments],
        env={**os.environ, "HOME": str(home)},
        capture_output=True,
        text=True,
        timeout=60,
    )


def two_episodes(played):
    """Two saved episodes that share files, the second with more of them"""
    for _ in range(5):
        played.write()
    played.keep_episode(before=0.2, after=0.1, reason="person")
    played.keep_episode(before=0.4, after=0.1, reason="stop")
    played.write()
    played.write()
    first, second = played.episode(1), played.episode(2)
    assert set(first["files"]) < set(second["files"])
    return first, second


def test_an_episode_is_removed_with_the_files_that_only_it_needs(running):
    played = running()
    first, _ = two_episodes(played)
    run = played.episodes_directory

    Recording.remove(run.name, 2)
    assert not (run / "episode_2.json").exists()
    assert played.on_disk() == sorted(first["files"])
    assert played.episode(1) == first

    # The last episode takes the folder along
    Recording.remove(run.name, 1)
    assert not run.exists()


def test_an_episode_leaves_the_files_that_another_needs(running):
    played = running()
    _, second = two_episodes(played)

    Recording.remove(played.episodes_directory.name, 1)
    assert played.on_disk() == sorted(second["files"])
    assert played.episode(2) == second


def test_a_run_is_removed_whole(running):
    played = running()
    two_episodes(played)

    Recording.remove(played.episodes_directory.name)
    assert not played.episodes_directory.exists()
    assert Path(recording.RECORDINGS).exists()


def test_a_run_is_not_removed_while_an_episode_of_it_is_recorded(running):
    played = running(keep_before=0.0)
    played.keep_episode(before=0, after=0.05, reason="mark")
    played.write()
    played.write()
    assert played.episode(1)["status"] == "saved"
    played.start_episode({"task": "walk"})
    played.write()
    run = played.episodes_directory

    for episode in (None, 1):
        with pytest.raises(ValueError, match="is being recorded"):
            Recording.remove(run.name, episode)
    assert (run / "episode_1.json").exists()

    played.stop_episode()
    played.write()
    played.write()
    Recording.remove(run.name, 1)
    assert not (run / "episode_1.json").exists()


def test_an_unfinished_episode_of_a_killed_recipe_is_removed(running):
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    played.write()
    kill(played)
    running()

    Recording.remove(played.episodes_directory.name, 1)
    assert not played.episodes_directory.exists()


def test_only_a_run_and_an_episode_that_exist_are_removed(running, tmp_path):
    played = running()
    two_episodes(played)
    run = played.episodes_directory
    other = tmp_path / "other"
    other.mkdir()

    for name in ("nothing", "../other", str(other), "", ".", f"{run.name}/.."):
        with pytest.raises(ValueError, match="No run"):
            Recording.remove(name)
    (run.parent / "a_file").write_text("")
    with pytest.raises(ValueError, match="No run"):
        Recording.remove("a_file")
    with pytest.raises(ValueError, match="No episode 3"):
        Recording.remove(run.name, 3)
    assert other.exists()
    assert len(list(run.glob("episode_*.json"))) == 2


def test_what_is_sent_once_is_written_again_after_its_file_is_removed(running):
    played = running(keep_before=0.0, sent_once=["/map"])
    grid = OccupancyGrid()
    grid.info.width = 3
    for number in (1, 2):
        assert played.start_episode({"task": ""})[0]
        played.write(sent_once=[("/map", grid)] if number == 1 else ())
        assert played.stop_episode()[0]
        played.write()
        played.write()
        assert played.episode(number)["status"] == "saved"
        if number == 1:
            assert played.episode(1)["sent_once"] == "sent_once_0.mcap"
            Recording.remove(played.episodes_directory.name, 1)
            assert not played.episodes_directory.exists()

    assert played.episode(2)["sent_once"] == "sent_once_1.mcap"
    (saved,) = played.sent_once(2)["/map"]
    assert saved.info.width == 3


def test_the_recordings_tool_removes_an_episode_and_a_run(
    running, monkeypatch, tmp_path
):
    home = tmp_path / "home"
    monkeypatch.setattr(recording, "RECORDINGS", str(home / "emos" / "recordings"))
    played = running()
    first, _ = two_episodes(played)
    run = played.episodes_directory

    done = recordings_tool(home, "rm", run.name, "2")
    assert done.returncode == 0, done.stderr
    assert played.on_disk() == sorted(first["files"])

    done = recordings_tool(home, "rm", run.name, "2")
    assert done.returncode == 1
    assert f"No episode 2 in run '{run.name}'" in done.stderr

    done = recordings_tool(home, "rm", run.name)
    assert done.returncode == 0, done.stderr
    assert not run.exists()


def test_recording_stops_when_a_recorder_ends_by_itself(running, capfd):
    played = running(keep_before=0.0)
    played.start_episode({"task": "walk"})
    played.write()
    played.write()
    before = datetime.now().astimezone()
    # The state recorder is killed while it writes its next file
    unfinished = played.directory / "state" / "state_2.mcap"
    unfinished.write_bytes(recording._MCAP_MAGIC + b"half a file")
    time.sleep(0.2)
    played.recorder_ended("state", -9)
    closed_file(played, "sensors_2", time.time())
    checked(played)

    # The episode ended where the last finished file of the recorder ends
    episode = played.episode(1)
    assert episode["status"] == "cut_short"
    assert datetime.fromisoformat(episode["end"]) < before
    assert [name for name in episode["files"] if name.startswith("state")] == [
        "state_0.mcap",
        "state_1.mcap",
    ]
    assert not unfinished.exists()
    assert "state_2.mcap" not in played.on_disk()

    # Nothing more is recorded in this run, and it is said once
    for refused in (
        played.start_episode({"task": "walk on"}),
        played.keep_episode(before=0, after=1),
    ):
        assert (
            not refused[0] and "'state' ended by itself with exit code -9" in refused[1]
        )
    closed_file(played, "sensors_3", time.time())
    checked(played)
    assert not (played.episodes_directory / "episode_2.json").exists()
    said = capfd.readouterr().out
    assert said.count("The recorder 'state' ended by itself with exit code -9") == 1
    assert not (played.episodes_directory / "recording.lock").exists()


def test_the_actions_run_on_the_monitor():
    monitor = Monitor(components_names=[])
    for action in (start_recording(task="walk"), stop_recording(), save_recording()):
        assert action._is_monitor_action
        run = getattr(monitor, action.monitor_method)
        # Nothing to keep when the recipe records nothing
        assert run(**action._kwargs)[0] is False


@pytest.mark.parametrize("end_comes_first", [False, True])
def test_the_monitor_records_an_episode_for_each_goal(running, end_comes_first):
    played = running()
    monitor = Monitor(components_names=[])
    monitor.set_recording(played, {"/arm/pick": LookupTransform})
    goal_id = UUID(uuid=list(range(16)))
    goal = LookupTransform.Impl.SendGoalService.Request(
        goal_id=goal_id, goal=LookupTransform.Goal(target_frame="cup")
    )

    def listed(state):
        status = GoalStatus(goal_info=GoalInfo(goal_id=goal_id), status=state)
        return GoalStatusArray(status_list=[status])

    played.write()
    monitor._stop_goal_recordings("/arm/pick", listed(GoalStatus.STATUS_EXECUTING))
    if end_comes_first:
        # The end of a goal that ends at once can come before the goal
        monitor._stop_goal_recordings("/arm/pick", listed(GoalStatus.STATUS_ABORTED))
        monitor._start_goal_recording("/arm/pick", goal)
    else:
        monitor._start_goal_recording("/arm/pick", goal)
        played.write()
        assert played.episode(1)["end"] is None
        monitor._stop_goal_recordings("/arm/pick", listed(GoalStatus.STATUS_ABORTED))
    # An ended goal stays listed with the later ones
    monitor._stop_goal_recordings("/arm/pick", listed(GoalStatus.STATUS_ABORTED))
    played.write()
    played.write()

    episode = played.episode(1)
    assert episode["action"] == "/arm/pick"
    assert episode["goal_id"] == bytes(range(16)).hex()
    assert episode["goal"]["target_frame"] == "cup"
    assert (episode["result"], episode["status"]) == ("aborted", "saved")
    assert not (played.episodes_directory / "episode_2.json").exists()


def all_messages_in(path):
    """Topic and data of every message in a file, in the order written"""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    messages = []
    while reader.has_next():
        messages.append(reader.read_next()[:2])
    return messages


def test_a_plugin_recorder_writes_what_comes_on_the_bus(tmp_path):
    bus = SocketFeedbackBus()
    bus.start()
    shared_memory = PluginShmManager()
    plugin = _RecordedRobot()
    plugin._bind_identity()
    host = RobotPluginHost(
        plugin, node=None, bus=bus, owns_bus=False, shm=shared_memory
    )
    host.open()
    recorder = {
        "name": "plugin_state",
        "plugins": [plugin.to_spec()],
        "bus_endpoint": bus.endpoint,
        "feedbacks": {plugin.id: ["odometry", "camera"]},
        "commands": {plugin.id: {"velocity": "geometry_msgs/msg/Twist"}},
        "directory": str(tmp_path),
        # Room for two frames
        "max_file_size": 1_000_000,
    }
    # Send commands as a component in a process of its own does
    plugin._set_recorded(["velocity"])
    sender = Plugin.from_spec(plugin.to_spec(), bus.endpoint)
    velocity = RobotCommandPublisher(
        sender,
        sender.commands["velocity"],
        Topic(name="recorded_velocity", msg_type="Twist"),
    )
    tests = Path(__file__).parent
    process = subprocess.Popen(
        [sys.executable, str(tests.parent / "scripts/plugin_recorder")]
        + [json.dumps(recorder)],
        # The recorder loads the plugin from this file
        env={**os.environ, "PYTHONPATH": f"{tests}:{os.environ['PYTHONPATH']}"},
    )
    try:
        # Wait for the recorder to listen and open its first file
        deadline = time.monotonic() + 60
        while not list(tmp_path.glob("plugin_state/*.mcap")):
            assert time.monotonic() < deadline and process.poll() is None
            time.sleep(0.1)
        time.sleep(0.5)
        for number in range(20):
            odometry = Odometry()
            odometry.pose.pose.position.x = float(number)
            host._dispatch_feedback(plugin.feedbacks["odometry"], odometry)
            velocity.publish([float(number), 0.0, 0.0])
        # Send frames large enough for the shared memory, of noise that JPEG keeps
        # large
        noise = np.random.default_rng(0).integers(0, 255, (600, 600, 3), np.uint8)
        for number in range(6):
            # Mark each frame with a corner of its own shade
            noise[:96, :96] = 40 * number
            frame = Image(height=600, width=600, encoding="rgb8", step=1800)
            frame.header.stamp.sec = number
            frame.data = noise.tobytes()
            host._dispatch_feedback(plugin.feedbacks["camera"], frame)
            time.sleep(0.1)
        # Send nothing for long enough for a tick
        time.sleep(1.5)
        process.send_signal(signal.SIGINT)
        assert process.wait(30) == 0
    finally:
        process.kill()
        sender.bus.close()
        host.close()
        bus.close()
        shared_memory.close()

    files = sorted(tmp_path.glob("plugin_state/*.mcap"), key=os.path.getmtime)
    assert len(files) > 1
    messages = {}
    for file in files:
        # Check that the recorder closed the file
        assert file.read_bytes().endswith(recording._MCAP_MAGIC)
        for topic, data in all_messages_in(file):
            messages.setdefault(topic, []).append(data)
    positions = [
        deserialize_message(data, Odometry).pose.pose.position.x
        for data in messages["/plugin/recordedrobot/feedback/odometry"]
    ]
    assert positions == [float(number) for number in range(20)]
    # Check that the raw frames were written as JPEG
    frames = [
        deserialize_message(data, CompressedImage)
        for data in messages["/plugin/recordedrobot/feedback/camera"]
    ]
    assert [frame.header.stamp.sec for frame in frames] == list(range(6))
    assert {frame.format for frame in frames} == {"rgb8; jpeg compressed bgr8"}
    pictures = [
        cv2.imdecode(np.frombuffer(frame.data, np.uint8), cv2.IMREAD_COLOR)
        for frame in frames
    ]
    corners = [picture[16:80, 16:80] for picture in pictures]
    assert [round(corner.mean() / 40) for corner in corners] == list(range(6))
    assert all(np.abs(corner - corner.mean()).max() <= 3 for corner in corners)
    speeds = [
        deserialize_message(data, Twist).linear.x
        for data in messages["/plugin/recordedrobot/command/velocity"]
    ]
    assert speeds == [float(number) for number in range(20)]
    assert messages[recording.TICK_TOPIC]


def test_a_plugin_recorder_that_falls_behind_loses_what_comes_next(tmp_path):
    bus = SocketFeedbackBus()
    bus.start()
    recorder = PluginRecorder(
        "plugin_sensors", [], bus.endpoint, {}, {}, str(tmp_path), 0
    )
    for _ in range(recording._QUEUE_SIZE["plugin_sensors"] + 2):
        recorder._take("/camera", b"frame")
    recorder._writer.close()
    bus.close()
    assert recorder._lost == 2


def test_a_plugin_recorder_writes_raw_a_picture_that_jpeg_cannot_hold(tmp_path):
    bus = SocketFeedbackBus()
    bus.start()
    recorder = PluginRecorder(
        "plugin_sensors", [], bus.endpoint, {}, {}, str(tmp_path), 0
    )
    depth = Image(height=2, width=2, encoding="16UC1", step=4)
    depth.data = bytes(range(8))
    colour = Image(height=2, width=2, encoding="bgr8", step=6)
    colour.data = bytes(12)
    for topic, picture in (("/depth", depth), ("/colour", colour), ("/depth", depth)):
        recorder._take(topic, picture)
    handlers = {
        number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM)
    }

    def end():
        # End the recorder as a signal would, once it took the pictures
        deadline = time.monotonic() + 30
        while not recorder._queue.empty() and time.monotonic() < deadline:
            time.sleep(0.05)
        signal.getsignal(signal.SIGINT)(signal.SIGINT, None)

    ender = threading.Thread(target=end)
    ender.start()
    try:
        recorder.run()
    finally:
        ender.join()
        # Put back the handlers that the recorder replaced
        for number, handler in handlers.items():
            signal.signal(number, handler)
        bus.close()

    (file,) = tmp_path.glob("plugin_sensors/*.mcap")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(file), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    kinds = {about.name: about.type for about in reader.get_all_topics_and_types()}
    assert kinds["/depth"] == "sensor_msgs/msg/Image"
    assert kinds["/colour"] == "sensor_msgs/msg/CompressedImage"
    depths = [
        deserialize_message(data, Image)
        for topic, data in all_messages_in(file)
        if topic == "/depth"
    ]
    assert depths == [depth, depth]


RECIPE = textwrap.dedent(
    """
    from tf2_msgs.action import LookupTransform

    from ros_sugar import Launcher
    from ros_sugar.actions import start_recording
    from ros_sugar.config import ComponentRunType
    from ros_sugar.core import BaseComponent, Event
    from ros_sugar.io import Topic
    from ros_sugar.launch import recording


    class Mover(BaseComponent):
        # Send one feedback message and succeed
        def main_action_callback(self, goal_handle):
            goal_handle.publish_feedback(LookupTransform.Feedback())
            goal_handle.succeed()
            return LookupTransform.Result()


    # Use short files, so that the first ones are too old for the episode
    recording.FILE_DURATION = 1
    task = Topic(name="recording_task", msg_type="String")
    mover = Mover(component_name="mover", main_action_type=LookupTransform)
    mover.run_type = ComponentRunType.ACTION_SERVER
    launcher = Launcher()
    launcher.add_pkg([mover])
    launcher.enable_recording(components=[mover], topics=[task], keep_before=1)
    launcher.on(Event(task, handle_once=True), start_recording(task=task.msg.data))
    launcher.bringup()
    """
)


def test_a_recipe_records_an_episode_on_an_event(tmp_path):
    """With SIGINT ignored, as in a recipe started from a background process: the
    recorder then never sees SIGINT, and has to be stopped without being killed"""
    from ament_index_python.packages import get_package_prefix
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

    script = tmp_path / "recipe.py"
    script.write_text(RECIPE)
    memory = Path("/dev/shm")
    buffers = set(memory.glob("ros_sugar_recording_*"))
    # Send a fixed transform once
    fixed = subprocess.Popen(
        [get_package_prefix("tf2_ros") + "/lib/tf2_ros/static_transform_publisher"]
        + ["--frame-id", "base", "--child-frame-id", "camera"],
        stderr=subprocess.DEVNULL,
    )
    recipe = subprocess.Popen(
        [sys.executable, str(script)],
        env={**os.environ, "HOME": str(tmp_path)},
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN),
    )
    publisher = None
    try:
        found, files = [], set()
        deadline = time.monotonic() + 60
        while not found and time.monotonic() < deadline:
            time.sleep(0.5)
            files.update(
                file
                for buffer in set(memory.glob("ros_sugar_recording_*")) - buffers
                for file in buffer.glob("state/*.mcap")
            )
            # Start the episode when the first files are too old for it
            if publisher is None and len(files) > 3:
                publisher = subprocess.Popen(
                    ["ros2", "topic", "pub", "--rate", "100", "/recording_task"]
                    + ["std_msgs/msg/String", "{data: hello}"],
                    stdout=subprocess.DEVNULL,
                )
            found = list(tmp_path.glob("emos/recordings/*/episode_1.json"))
        assert found
        # Send the component a goal inside the episode
        subprocess.run(
            ["ros2", "action", "send_goal", "/mover/lookup_transform"]
            + ["tf2_msgs/action/LookupTransform", "{target_frame: cup}"],
            stdout=subprocess.DEVNULL,
            timeout=30,
        )
        time.sleep(4)
        recipe.terminate()
        recipe.wait(30)
    finally:
        recipe.kill()
        fixed.kill()
        if publisher:
            publisher.kill()

    assert set(memory.glob("ros_sugar_recording_*")) <= buffers
    episode = json.loads(found[0].read_text())
    assert episode["task"] == "hello"
    assert episode["status"] == "cut_short"
    messages = {}
    for name in [*episode["files"], episode["sent_once"]]:
        reader = SequentialReader()
        reader.open(
            StorageOptions(uri=str(found[0].parent / name), storage_id="mcap"),
            ConverterOptions("", ""),
        )
        messages[name] = []
        while reader.has_next():
            messages[name].append(reader.read_next()[0])
    assert sum(topics.count("/recording_task") for topics in messages.values()) > 100
    # Check that the feedback and the status of the goal are in the episode
    recorded_topics = set().union(*messages.values())
    assert "/mover/lookup_transform/_action/feedback" in recorded_topics
    assert "/mover/lookup_transform/_action/status" in recorded_topics
    # Check that the goal has an episode of its own, with what was asked
    assert "/mover/lookup_transform/goal" in recorded_topics
    goal = json.loads((found[0].parent / "episode_2.json").read_text())
    assert goal["action"] == "/mover/lookup_transform"
    assert goal["goal"]["target_frame"] == "cup"
    assert goal["result"] == "succeeded"
    # Check that the fixed transform is saved in a file of its own
    assert messages[episode["sent_once"]] == ["/tf_static"]
    assert all("/tf_static" not in messages[name] for name in episode["files"])


BUS_ROBOT = textwrap.dedent(
    """
    import threading
    import time

    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image

    from ros_sugar.io import supported_types
    from ros_sugar.robot import (
        Feedback,
        PluginMetadata,
        RobotCommand,
        RobotPlugin,
        SdkCallbackTransport,
    )


    class BusRobot(RobotPlugin):
        # A robot whose odometry and camera come from an SDK, as its arm command goes

        def __init__(self):
            self.metadata = PluginMetadata(name="BusRobot", vendor="test")
            sdk = SdkCallbackTransport("sdk", register_fn=self._start)
            self.transports = {"sdk": sdk}
            self.feedbacks = {
                "odometry": Feedback(
                    key="odometry",
                    msg_type=supported_types.Odometry,
                    transport=sdk,
                    decoder=lambda m: m if isinstance(m, Odometry) else None,
                ),
                "camera": Feedback(
                    key="camera",
                    msg_type=supported_types.Image,
                    transport=sdk,
                    decoder=lambda m: m if isinstance(m, Image) else None,
                ),
            }
            self.commands = {
                "arm": RobotCommand(
                    key="arm", transport=sdk, encoder=lambda output: output
                ),
            }

        def _start(self, callback):
            def send():
                number = 0
                while True:
                    odometry = Odometry()
                    odometry.pose.pose.position.x = float(number)
                    callback(odometry)
                    # Send a frame with every tenth odometry
                    if number % 10 == 0:
                        frame = Image(height=200, width=200, encoding="rgb8", step=600)
                        frame.data = bytes(120_000)
                        callback(frame)
                    number += 1
                    time.sleep(0.02)

            threading.Thread(target=send, daemon=True).start()
    """
)

BUS_RECIPE = textwrap.dedent(
    """
    from bus_robot import BusRobot

    from ros_sugar import Launcher
    from ros_sugar.actions import start_recording
    from ros_sugar.core import BaseComponent, Event
    from ros_sugar.io import Topic



    class Reader(BaseComponent):
        # Send the number of the step to the arm
        def _execution_step(self):
            self.step = getattr(self, "step", -1) + 1
            self.publishers_dict["arm"].publish([float(self.step)])


    task = Topic(name="recording_task", msg_type="String")
    odometry = Topic(name="odometry", msg_type="Odometry", use_plugin=True)
    camera = Topic(name="camera", msg_type="Image", use_plugin=True)
    arm = Topic(name="arm", msg_type="JointState", use_plugin=True)
    reader = Reader(component_name="reader", inputs=[odometry], outputs=[arm])
    launcher = Launcher(robot_plugin=BusRobot())
    launcher.add_pkg([reader])
    launcher.enable_recording(components=[reader], topics=[camera])
    launcher.on(Event(task, handle_once=True), start_recording(task=task.msg.data))
    launcher.bringup()
    """
)


def test_a_recipe_records_what_a_plugin_gets_from_an_sdk(tmp_path):
    from ament_index_python.packages import get_package_prefix

    installed = Path(get_package_prefix("automatika_ros_sugar"))
    if not (installed / "lib/automatika_ros_sugar/plugin_recorder").exists():
        pytest.skip(
            "The recorder of the plugin bus is not installed, build the package"
        )

    (tmp_path / "bus_robot.py").write_text(BUS_ROBOT)
    script = tmp_path / "recipe.py"
    script.write_text(BUS_RECIPE)
    memory = Path("/dev/shm")
    buffers = set(memory.glob("ros_sugar_recording_*"))
    recipe = subprocess.Popen(
        [sys.executable, str(script)],
        env={
            **os.environ,
            "HOME": str(tmp_path),
            "PYTHONPATH": f"{tmp_path}:{os.environ['PYTHONPATH']}",
        },
    )
    publisher = None
    try:
        found = []
        deadline = time.monotonic() + 60
        while not found and time.monotonic() < deadline:
            time.sleep(0.5)
            files = {
                file.parent.name
                for buffer in set(memory.glob("ros_sugar_recording_*")) - buffers
                for file in buffer.glob("plugin_*/*.mcap")
            }
            # Start the episode when both recorders of the bus write
            if publisher is None and len(files) == 2:
                publisher = subprocess.Popen(
                    ["ros2", "topic", "pub", "--rate", "5", "/recording_task"]
                    + ["std_msgs/msg/String", "{data: hello}"],
                    stdout=subprocess.DEVNULL,
                )
            found = list(tmp_path.glob("emos/recordings/*/episode_1.json"))
        assert found
        time.sleep(4)
        recipe.terminate()
        recipe.wait(30)
    finally:
        recipe.kill()
        if publisher:
            publisher.kill()

    assert set(memory.glob("ros_sugar_recording_*")) <= buffers
    episode = json.loads(found[0].read_text())
    messages = {}
    for name in episode["files"]:
        for topic, data in all_messages_in(found[0].parent / name):
            messages.setdefault(topic, []).append(data)
    positions = [
        deserialize_message(data, Odometry).pose.pose.position.x
        for data in messages["/plugin/busrobot/feedback/odometry"]
    ]
    # Check that about four seconds of the odometry are there, with none missing
    assert len(positions) > 100
    assert positions == [positions[0] + number for number in range(len(positions))]
    assert len(messages["/plugin/busrobot/feedback/camera"]) > 10
    # Check that the commands of the component are there too, with none missing
    steps = [
        deserialize_message(data, JointState).position[0]
        for data in messages["/plugin/busrobot/command/arm"]
    ]
    assert len(steps) > 100
    assert steps == [steps[0] + number for number in range(len(steps))]
