"""Tests for `Launcher.enable_recording` and the episode actions."""

import json
import os
import shutil
import signal
import subprocess
import sys
import textwrap
import time
from datetime import datetime, timedelta
from pathlib import Path

import pytest
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CompressedImage, Image, JointState, LaserScan, PointCloud2
from std_msgs.msg import ByteMultiArray, String
from tf2_msgs.msg import TFMessage

from ros_sugar import Launcher
from ros_sugar.actions import save_recording, start_recording, stop_recording
from ros_sugar.core import BaseComponent, Monitor
from ros_sugar.io import Topic
from ros_sugar.launch import recording
from ros_sugar.launch.recording import Recording, carries_raw_bytes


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

    def setup(launcher):
        launcher._setup_recorders()
        launcher._recording.close()
        topics = {}
        for process in launcher._launch_group:
            cmd = [part[0].text for part in process.process_description.cmd]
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


@pytest.fixture
def running(monkeypatch, tmp_path):
    """A recording whose recorders are played by the test"""
    monkeypatch.setattr(recording, "MEMORY", str(tmp_path))
    monkeypatch.setattr(recording, "RECORDINGS", str(tmp_path / "recordings"))
    monkeypatch.setattr(recording, "_CHECK_PERIOD", 0.02)

    class Played(Recording):
        files = 0

        def write(self, size=1000, seconds=0.1):
            """One file of both recorders, written for some time, then closed"""
            paths = []
            for name in ("state", "sensors"):
                (self.directory / name).mkdir(exist_ok=True)
                paths.append(self.directory / name / f"{name}_{self.files}.mcap")
                paths[-1].write_bytes(recording._MCAP_MAGIC + bytes(size))
            self.files += 1
            time.sleep(seconds)
            for path in paths:
                with open(path, "ab") as file:
                    file.write(recording._MCAP_MAGIC)
            # Seen by the thread
            time.sleep(0.06)

        def in_memory(self):
            return sorted(path.name for path in self.directory.glob("*/*.mcap"))

        def episode(self, number):
            path = self.episodes_directory / f"episode_{number}.json"
            return json.loads(path.read_text())

        def on_disk(self):
            return sorted(path.name for path in self.episodes_directory.glob("*.mcap"))

    started = []

    def start(keep_before=30.0, max_memory=1.0):
        played = Played(keep_before, max_memory)
        started.append(played)
        for name in ("state", "sensors"):
            played.recorder(name, [])
        return played

    yield start
    for played in started:
        if played.directory.exists():
            played.close()


def both(*numbers):
    return sorted(f"{name}_{i}.mcap" for i in numbers for name in ("state", "sensors"))


def test_an_episode_is_moved_to_disk_and_the_rest_deleted(running):
    played = running(keep_before=0.0)
    played.write()
    played.write()
    assert played.in_memory() == []

    assert played.start_episode("pick up the cup")[0]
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


def test_one_started_episode_at_a_time(running):
    played = running()
    assert not played.stop_episode()[0]
    assert played.start_episode()[0]
    assert not played.start_episode()[0]
    assert played.keep_episode(before=1, after=1)[0]
    assert played.stop_episode()[0]
    assert not played.stop_episode()[0]
    assert played.start_episode()[0]


def test_an_episode_is_cut_short_when_the_recipe_ends(running):
    played = running()
    played.start_episode("walk")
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
    played.start_episode()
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


def test_memory_of_a_killed_recipe_is_freed(running, tmp_path):
    killed = tmp_path / "ros_sugar_recording_killed"
    killed.mkdir()
    (killed / "state_0.mcap").write_bytes(b"")
    first = running()
    second = running()
    assert not killed.exists()
    assert first.directory.exists() and second.directory.exists()


def test_the_actions_run_on_the_monitor():
    monitor = Monitor(components_names=[])
    for action in (start_recording(task="walk"), stop_recording(), save_recording()):
        assert action._is_monitor_action
        run = getattr(monitor, action.monitor_method)
        # Nothing to keep when the recipe records nothing
        assert run(**action._kwargs)[0] is False


RECIPE = textwrap.dedent(
    """
    from ros_sugar import Launcher
    from ros_sugar.actions import start_recording
    from ros_sugar.core import BaseComponent, Event
    from ros_sugar.io import Topic

    task = Topic(name="recording_task", msg_type="String")
    launcher = Launcher()
    launcher.add_pkg([BaseComponent(component_name="recorded_component")])
    launcher.enable_recording(topics=[task])
    launcher.on(Event(task, handle_once=True), start_recording(task=task.msg.data))
    launcher.bringup()
    """
)


def test_a_recipe_records_an_episode_on_an_event(tmp_path):
    """With SIGINT ignored, as in a recipe started from a background process: the
    recorder then never sees SIGINT, and has to be stopped without being killed"""
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

    script = tmp_path / "recipe.py"
    script.write_text(RECIPE)
    memory = Path("/dev/shm")
    buffers = set(memory.glob("ros_sugar_recording_*"))
    recipe = subprocess.Popen(
        [sys.executable, str(script)],
        env={**os.environ, "HOME": str(tmp_path)},
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN),
    )
    publisher = subprocess.Popen(
        ["ros2", "topic", "pub", "--rate", "100", "/recording_task"]
        + ["std_msgs/msg/String", "{data: hello}"],
        stdout=subprocess.DEVNULL,
    )
    try:
        found, recorders = [], []
        deadline = time.monotonic() + 60
        while not (found and recorders) and time.monotonic() < deadline:
            time.sleep(0.5)
            found = list(tmp_path.glob("emos/recordings/*/episode_1.json"))
            # The episode can start before the recorder does
            recorders = [
                buffer
                for buffer in set(memory.glob("ros_sugar_recording_*")) - buffers
                if list(buffer.glob("state/*.mcap"))
            ]
        assert found and recorders
        time.sleep(4)
        recipe.terminate()
        recipe.wait(30)
    finally:
        recipe.kill()
        publisher.kill()

    assert set(memory.glob("ros_sugar_recording_*")) <= buffers
    episode = json.loads(found[0].read_text())
    assert episode["task"] == "hello"
    assert episode["status"] == "cut_short"
    messages = 0
    for name in episode["files"]:
        reader = SequentialReader()
        reader.open(
            StorageOptions(uri=str(found[0].parent / name), storage_id="mcap"),
            ConverterOptions("", ""),
        )
        while reader.has_next():
            messages += reader.read_next()[0] == "/recording_task"
    assert messages > 100
