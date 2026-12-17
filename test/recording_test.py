"""Tests for the recorders started by `Launcher.enable_recording`."""

import signal
import subprocess
import sys
import textwrap

import pytest
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CompressedImage, Image, JointState, LaserScan, PointCloud2
from std_msgs.msg import ByteMultiArray, String
from tf2_msgs.msg import TFMessage

from ros_sugar import Launcher
from ros_sugar.core import BaseComponent
from ros_sugar.io import Topic
from ros_sugar.launch import launcher as launcher_module
from ros_sugar.launch.recording import carries_raw_bytes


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
    monkeypatch.setattr(launcher_module, "mkdtemp", lambda **_: str(tmp_path))

    def setup(launcher):
        launcher._setup_recorders()
        topics = {}
        for process in launcher._launch_group:
            cmd = [part[0].text for part in process.process_description.cmd]
            recorder = cmd[cmd.index("--output") + 1].rsplit("/", 1)[1]
            topics[recorder] = [
                arg for arg in cmd if arg.startswith("/") and str(tmp_path) not in arg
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


def test_topics_of_a_plugin_and_fixed_inputs_are_left_out(recorded):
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


def test_something_has_to_be_named():
    with pytest.raises(ValueError):
        Launcher().enable_recording()


RECIPE = textwrap.dedent(
    """
    import sys
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess, Shutdown, TimerAction
    from ros_sugar.launch.recording import recorder_process

    publish = [
        "ros2", "topic", "pub", "--rate", "100", "/recording_test",
        "std_msgs/msg/String", "{data: hello}",
    ]
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        recorder_process("state", ["/recording_test"], sys.argv[1]),
        ExecuteProcess(cmd=publish),
        TimerAction(period=8.0, actions=[Shutdown()]),
    ]))
    sys.exit(service.run())
    """
)


def test_a_recording_is_complete_when_sigint_is_ignored(tmp_path):
    """As in a recipe started from a background process: the recorder then never
    sees SIGINT, and has to be stopped without being killed"""
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

    script = tmp_path / "recipe.py"
    script.write_text(RECIPE)
    subprocess.run(
        [sys.executable, str(script), str(tmp_path)],
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN),
        timeout=40,
        check=True,
    )

    # Written when the recorder closes its last file
    assert (tmp_path / "state" / "metadata.yaml").is_file()
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(tmp_path / "state"), storage_id="mcap"),
        ConverterOptions("", ""),
    )
    messages = 0
    while reader.has_next():
        assert reader.read_next()[0] == "/recording_test"
        messages += 1
    assert messages > 100
