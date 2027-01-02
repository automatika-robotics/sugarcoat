"""Recording of a recipe: the recorders, and the episodes kept from them"""

from __future__ import annotations

import fcntl
import json
import os
import queue
import re
import shutil
import signal
import sys
import threading
import time
from contextlib import suppress
from datetime import datetime
from functools import partial
from pathlib import Path
from tempfile import mkdtemp
from typing import (
    Any,
    Dict,
    Iterable,
    Iterator,
    List,
    Literal,
    Optional,
    Set,
    Tuple,
    Union,
)

import yaml
from attrs import define, field
from launch.actions import ExecuteProcess
from launch_ros.substitutions import ExecutableInPackage
from rclpy.logging import get_logger
from rclpy.qos import ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from . import logger
from ..io.utils import JPEG_ENCODINGS, compress_image, ros_msg_type_name
from ..utils import ActionReturnType

# Length of each file, in seconds
FILE_DURATION = 10

# Where the files are until an episode needs them
MEMORY = "/dev/shm"
# Where episodes are kept
RECORDINGS = "~/emos/recordings"

# Published every second by the Monitor
TICK_TOPIC = "/recording_tick"

# Topic for a recorded action server to publish the goals it accepts
GOAL_TOPIC = "{}/goal"

# Topic of the fixed transforms
TF_STATIC = "/tf_static"

# Recorder names. Messages carrying raw bytes go to the second one
STATE, SENSORS = "state", "sensors"
# Names of the recorders of what robot plugins put on their bus
PLUGIN_STATE, PLUGIN_SENSORS = "plugin_state", "plugin_sensors"

# Messages a recorder can fall behind before it loses any. A ROS recorder counts
# them by topic
_QUEUE_SIZE = {STATE: 2000, SENSORS: 60, PLUGIN_STATE: 2000, PLUGIN_SENSORS: 60}

# Seconds between two looks at the files of the recorders
_CHECK_PERIOD = 0.5

# Seconds between two measurements of the recordings on disk while at their limit
_DISK_CHECK_PERIOD = 60.0

# Seconds a started episode begins before its action runs
_START_LEAD = 1.0

# An MCAP file starts and ends with these bytes
_MCAP_MAGIC = b"\x89MCAP0\r\n"

# File a run folder holds while an episode in it is not completely on disk
_LOCK_FILE = "recording.lock"

# JPEG quality of the pictures a plugin recorder compresses
_JPEG_QUALITY = 95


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
    name: str,
    topics: Iterable[str],
    directory: str,
    max_file_size: int,
    sent_once: Iterable[str] = (),
    actions: Iterable[str] = (),
) -> ExecuteProcess:
    """A ROS recorder in its own process, writing to ``<directory>/<name>``

    :param name: `STATE` or `SENSORS`
    :type name: str
    :param topics: Full names of the topics to record
    :type topics: Iterable[str]
    :param directory: Existing directory of the recording
    :type directory: str
    :param max_file_size: Bytes after which a file ends before its duration
    :type max_file_size: int
    :param sent_once: The topics among them that are sent once
    :type sent_once: Iterable[str]
    :param actions: Full names of the actions to record the goals, feedback and
        status of
    :type actions: Iterable[str]
    """
    topics, actions = list(topics), list(actions)
    sent_once = set(sent_once)
    # Add topics from action servers
    for action in actions:
        topics += [
            GOAL_TOPIC.format(action),
            f"{action}/_action/feedback",
            f"{action}/_action/status",
        ]
    # Ends with the launcher even if that is killed (not with SIGTERM)
    cmd = ["setpriv", "--pdeathsig", "KILL"]
    cmd += ["ros2", "bag", "record", "--storage", "mcap", "--log-level", "warn"]
    cmd += ["--max-bag-duration", str(FILE_DURATION)]
    cmd += ["--max-bag-size", str(max_file_size)]
    cmd += ["--output", os.path.join(directory, name)]
    # Allow the topics of an action, which are hidden
    if actions:
        cmd += ["--include-hidden-topics"]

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
        # NOTE: Leave out the topics sent once to keep them latched on Zenoh
        with open(qos_file, "w") as file:
            yaml.safe_dump(
                {topic: dict(profile) for topic in topics if topic not in sent_once},
                file,
            )
        cmd += ["--qos-profile-overrides-path", qos_file]

    distro = os.environ.get("ROS_DISTRO", "").lower()
    if distro == "humble":
        cmd += topics
    else:
        cmd += ["--node-name", f"{name}_recorder", "--disable-keyboard-controls"]
        cmd += ["--topics", *topics]
        # NOTE: Kilted records the topics of an action only when the action is named
        if actions and distro == "kilted":
            cmd += ["--actions", *actions]

    # NOTE: A recorder started from a background process can ignore SIGINT, so it gets
    # SIGTERM soon after
    return ExecuteProcess(
        cmd=cmd, name=f"{name}_recorder", output="screen", sigterm_timeout="1"
    )


def open_writer(
    path: str,
    topics: Dict[str, str],
    max_file_size: int = 0,
    max_file_duration: int = 0,
) -> Any:
    """Opens a ROS writer of MCAP files, for messages that are serialized already

    :param path: Directory to make for the files
    :type path: str
    :param topics: Types of the topics to write, by name
    :type topics: Dict[str, str]
    :param max_file_size: Bytes after which a new file is started, 0 for one file
    :type max_file_size: int
    :param max_file_duration: Seconds after which a new file is started, 0 for
        one file
    :type max_file_duration: int
    :return: The writer, with the topics added
    :rtype: rosbag2_py.SequentialWriter
    """
    # NOTE: Import here to keep rosbag2_py out of the component processes
    import rosbag2_py

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(
            uri=path,
            storage_id="mcap",
            max_bagfile_size=max_file_size,
            max_bagfile_duration=max_file_duration,
        ),
        rosbag2_py.ConverterOptions("", ""),
    )
    for number, (topic, kind) in enumerate(topics.items()):
        add_topic(writer, number, topic, kind)
    return writer


def add_topic(writer: Any, number: int, topic: str, kind: str) -> None:
    """Adds a topic to a ROS writer

    :param writer: The writer
    :type writer: rosbag2_py.SequentialWriter
    :param number: Number of the topic, not used by another topic of the writer
    :type number: int
    :param topic: Name of the topic
    :type topic: str
    :param kind: Type of its messages
    :type kind: str
    """
    # NOTE: Import here to keep rosbag2_py out of the component processes
    import rosbag2_py

    about = {"name": topic, "type": kind, "serialization_format": "cdr"}
    try:
        writer.create_topic(rosbag2_py.TopicMetadata(**about))
    except TypeError:
        # NOTE: A topic needs an id after Humble
        writer.create_topic(rosbag2_py.TopicMetadata(id=number, **about))


@define
class _File:
    """A file a recorder is done with. Times are monotonic, in seconds"""

    path: Path
    start: float
    end: float
    size: int


@define
class _Episode:
    """A stretch of the recording to keep. Times are monotonic, in seconds"""

    path: Path
    task: Dict[str, Any]
    start: float
    end: Optional[float]  # None until the episode is stopped
    start_date: str
    end_date: Optional[str]
    status: Literal["recording", "saved", "cut_short", "incomplete"] = "recording"
    files: List[str] = field(factory=list)
    lost_files: List[str] = field(factory=list)
    # Topics of the recipe to record
    topics: List[str] = field(factory=list)
    # File with what was sent once before the episode
    sent_once: Optional[str] = None
    _written: Optional[Dict] = None

    def needs(self, file: _File) -> bool:
        return file.end >= self.start and (self.end is None or file.start <= self.end)

    def write(self) -> None:
        """Writes the episode file if anything changed, replacing it in one go"""
        content = {
            **self.task,
            "start": self.start_date,
            "end": self.end_date,
            "status": self.status,
            "files": self.files,
            "topics": self.topics,
        }
        if self.lost_files:
            content["lost_files"] = list(self.lost_files)
        if self.sent_once:
            content["sent_once"] = self.sent_once
        if content == self._written:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        partial = self.path.with_suffix(".part")
        with open(partial, "w") as file:
            json.dump(content, file, indent=2, ensure_ascii=False)
            file.flush()
            os.fsync(file.fileno())
        os.replace(partial, self.path)
        self._written = content


class Recording:
    """Keeps what the recorders write for the episodes of a recipe.

    The recorders write short files to memory. A thread moves the ones an episode
    needs to disk, and deletes the others when they are too old for a new episode.
    Messages that are sent once are kept apart, and saved in a file of their own
    with every episode. No new episode is kept while the recordings of all recipes
    are at their limit on disk, or after a recorder has ended by itself. A recipe
    that is killed leaves the lock file of its run folder behind, and `repair`
    closes its episodes.
    """

    def __init__(self, keep_before: float, max_memory: float, max_disk: float) -> None:
        """
        :param keep_before: Seconds to keep in memory for an episode that starts
            in the past
        :type keep_before: float
        :param max_memory: Most memory to use, in GB
        :type max_memory: float
        :param max_disk: Most disk space for the recordings of all recipes, in GB
        :type max_disk: float
        """
        self._keep_before = keep_before
        self._max_disk = int(max_disk * 1e9)  # in GBs
        self._free_memory_of_killed_recipes()
        # Check and warn about any recordings that killed recipes left unfinished
        killed = [run.name for run, _ in self._killed_recipes()]
        if killed:
            logger.warning(
                f"Previously run recipes left recordings unfinished in {RECORDINGS}: "
                f"{', '.join(killed)}. Repair them with 'ros2 run "
                "automatika_ros_sugar recordings repair'"
            )
        # max_memory can be less than asked for (containers have 64 MB by default)
        self._max_memory = int(
            min(max_memory * 1e9, 0.8 * shutil.disk_usage(MEMORY).free)
        )
        self.directory = Path(mkdtemp(prefix="ros_sugar_recording_", dir=MEMORY))

        # Held while this process lives
        self._directory_lock = os.open(self.directory, os.O_RDONLY)
        fcntl.flock(self._directory_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)

        # Named similar to the log of the recipe in EMOS if run as recipe
        script = Path(sys.argv[0]).resolve()
        recipe = script.parent.name if script.stem == "recipe" else script.stem
        self.episodes_directory = Path(RECORDINGS).expanduser() / (
            f"{recipe}_{datetime.now():%Y%m%d_%H%M%S}"
        )

        # Nothing from before this time is in memory any more
        self._available_from = time.monotonic()
        self._last_check = self._available_from
        # When the file a recorder is writing was started, at the earliest
        self._open_since: Dict[str, float] = {}

        # Topics of the recipe to record, named in every episode file
        self._topics: List[str] = []
        # Topics sent once, by recorder
        self._sent_once: Dict[str, Set[str]] = {}
        # Newest message of each of them, as type, data and time
        self._sent_once_messages: Dict[str, Tuple[str, bytes, int]] = {}
        # Fixed transforms of all nodes, by frame
        self._fixed_transforms: Dict[str, Any] = {}
        # File on disk with these messages. None after a new message
        self._sent_once_file: Optional[str] = None
        self._sent_once_files = 0

        self._in_memory: List[_File] = []
        self._on_disk: List[_File] = []
        self._memory_warning_given = False
        self._disk_warning_given = False

        # Number of episodes so far, and the ones that are not on disk yet
        self._episodes = 0
        self._unsaved: List[_Episode] = []
        # Lock for _episodes and _unsaved
        self._lock = threading.Lock()
        # Lock file of the run folder, held while an episode is not on disk
        self._run_lock: Optional[int] = None
        # Exit codes of the recorders that ended by themselves, by name
        self._ended: Dict[str, int] = {}

        # Whether the recordings of all recipes are at their limit on disk
        self._disk_full = False
        self._measure_disk()
        self._check_disk_limit()

        # Thread for saving recordings
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def recorder(
        self,
        name: str,
        topics: Iterable[str],
        sent_once: Iterable[str] = (),
        actions: Iterable[str] = (),
    ) -> ExecuteProcess:
        """Adds a recorder

        :param name: `STATE` or `SENSORS`
        :type name: str
        :param topics: Full names of the topics to record
        :type topics: Iterable[str]
        :param sent_once: The topics among them that are sent once
        :type sent_once: Iterable[str]
        :param actions: Full names of the actions to record the goals, feedback
            and status of
        :type actions: Iterable[str]
        """
        self._open_since[name] = self._available_from
        # Keep the topics of the recipe for the episode files
        self._topics += [topic for topic in topics if topic not in ("/tf", TF_STATIC)]
        if sent_once:
            self._sent_once[name] = set(sent_once)
        # The memory limit deletes whole files so new file is at most 1/8 of it
        return recorder_process(
            name,
            [TICK_TOPIC, *topics],
            str(self.directory),
            self._max_memory // 8,
            sent_once,
            actions,
        )

    def plugin_recorder(
        self,
        name: str,
        topics: List[str],
        plugins: List[Any],
        feedbacks: Dict[str, List[str]],
        commands: Dict[str, Dict[str, str]],
    ) -> ExecuteProcess:
        """Adds a recorder of the feedback and the commands that robot plugins
        have on their bus

        :param name: `PLUGIN_STATE` or `PLUGIN_SENSORS`
        :type name: str
        :param topics: Names of the feedbacks and the commands in the files
        :type topics: List[str]
        :param plugins: The plugins, attached to their bus
        :type plugins: List[Plugin]
        :param feedbacks: Keys of their feedbacks to record, by plugin id
        :type feedbacks: Dict[str, List[str]]
        :param commands: ROS types of their commands to record, by plugin id and key
        :type commands: Dict[str, Dict[str, str]]
        """
        self._open_since[name] = self._available_from
        self._topics += topics
        recorder = {
            "name": name,
            "plugins": [plugin.to_spec() for plugin in plugins],
            "bus_endpoint": plugins[0].bus.endpoint,
            "feedbacks": feedbacks,
            "commands": commands,
            "directory": str(self.directory),
            # The memory limit deletes whole files so new file is at most 1/8 of it
            "max_file_size": self._max_memory // 8,
        }
        # Ends with the launcher even if that is killed (not with SIGTERM)
        cmd = ["setpriv", "--pdeathsig", "KILL"]
        cmd += [ExecutableInPackage("plugin_recorder", "automatika_ros_sugar")]
        cmd += [json.dumps(recorder)]
        return ExecuteProcess(
            cmd=cmd, name=f"{name}_recorder", output="screen", sigterm_timeout="1"
        )

    def start_episode(self, task: Dict[str, Any]) -> ActionReturnType:
        """Starts an episode that lasts until `stop_episode`. It begins a little
        earlier, to hold the message that triggered it

        :param task: What is done in the episode. For a goal of an action server,
            its action, id and request
        :type task: Dict[str, Any]
        """
        with self._lock:
            if self._running(task.get("goal_id")) is not None:
                return False, "A recording episode is already running, stop it first"
            # Begin before the action, with what is still in memory
            start = max(time.monotonic() - _START_LEAD, self._available_from)
            return self._add_episode(task, start, None)

    def stop_episode(
        self, goal_id: Optional[str] = None, result: str = ""
    ) -> ActionReturnType:
        """Ends the episode begun with `start_episode`

        :param goal_id: Id of the goal the episode is for, when it is for one
        :type goal_id: Optional[str]
        :param result: How the goal ended
        :type result: str
        """
        with self._lock:
            episode = self._running(goal_id)
            if episode is None:
                return False, "No recording episode is running"
            # Add the result of the goal
            if result:
                episode.task["result"] = result
            now = time.monotonic()
            episode.end_date = self._date(now)
            episode.end = now
            return True, f"Stopped recording {episode.path.stem}"

    def keep_episode(
        self, before: float, after: float, reason: str = ""
    ) -> ActionReturnType:
        """Keeps the time around this moment as an episode

        :param before: Seconds to keep from before
        :type before: float
        :param after: Seconds to keep from after
        :type after: float
        :param reason: Why it is kept
        :type reason: str
        """
        now = time.monotonic()
        start = max(now - before, self._available_from)
        if start > now - before:
            logger.warning(
                f"Only {now - start:.0f} of the {before:g} seconds before the event are "
                "in memory, see 'keep_before' and 'max_memory' of enable_recording"
            )
        with self._lock:
            return self._add_episode({"reason": reason}, start, now + after)

    def _running(self, goal_id: Optional[str] = None) -> Optional[_Episode]:
        """Returns the running episode of a goal, or the one started by the recipe"""
        for episode in self._unsaved:
            if episode.end is None and episode.task.get("goal_id") == goal_id:
                return episode
        return None

    def _add_episode(
        self, task: Dict[str, Any], start: float, end: Optional[float]
    ) -> ActionReturnType:
        # Refuse an episode while the recordings are at their limit on disk
        if self._disk_full:
            return False, (
                f"Not recording: {RECORDINGS} is at its limit of "
                f"{self._max_disk / 1e9:g} GB"
            )
        # Refuse an episode after a recorder has ended by itself
        if self._ended:
            name, exit_code = next(iter(self._ended.items()))
            return False, (
                f"Not recording: the recorder '{name}' ended by itself with exit "
                f"code {exit_code}. Start the recipe again to record"
            )
        self._episodes += 1
        episode = _Episode(
            path=self.episodes_directory / f"episode_{self._episodes}.json",
            task=task,
            start=start,
            end=end,
            start_date=self._date(start),
            end_date=None if end is None else self._date(end),
            topics=self._topics,
        )
        self._unsaved.append(episode)
        message = f"Recording {episode.path.stem} of {episode.path.parent}"
        logger.info(message)
        return True, message

    @staticmethod
    def _date(moment: float) -> str:
        """Date and time of a monotonic time"""
        return (
            datetime
            .fromtimestamp(time.time() - time.monotonic() + moment)
            .astimezone()
            .isoformat()
        )

    def recorder_ended(self, name: str, exit_code: int) -> None:
        """Stops recording for the rest of the run. Called by the launcher when a
        recorder has ended by itself

        :param name: Name of the recorder
        :type name: str
        :param exit_code: Exit code of its process
        :type exit_code: int
        """
        with self._lock:
            self._ended[name] = exit_code

    def close(self) -> None:
        """Saves what the episodes still need and frees the memory. To be called
        when the recorders have ended"""
        self._closing.set()
        self._thread.join()
        try:
            self._update(recorders_ended=True)
        except Exception:
            # Log the error and go on to free the memory
            logger.exception("Error in the last check of the recording")
        if self._unsaved:
            logger.error(
                f"Could not save {len(self._unsaved)} recording episodes completely to "
                f"{self.episodes_directory}"
            )
        elif self._episodes:
            logger.info(
                f"{self._episodes} recording episodes are in {self.episodes_directory}"
            )
        shutil.rmtree(self.directory, ignore_errors=True)
        os.close(self._directory_lock)
        # Leave the lock file of episodes that were not saved, incase repair is needed
        if self._run_lock is not None:
            os.close(self._run_lock)

    def _run(self) -> None:
        """Run in thread"""
        failed = False
        while not self._closing.wait(_CHECK_PERIOD):
            try:
                self._update()
                failed = False
            except Exception:
                # Log the error once and keep the thread running
                if not failed:
                    logger.exception("Error in the recording thread, trying again")
                failed = True

    def _update(self, recorders_ended: bool = False) -> None:
        """Called in thread"""
        # Get the recorders that ended by themselves, before the look at their files
        ended = [
            name
            for name, open_since in self._open_since.items()
            if name in self._ended and open_since < float("inf")
        ]
        self._find_finished_files(recorders_ended)
        if recorders_ended:
            # Cut the episodes still recorded where the files end
            files = self._in_memory + self._on_disk
            self._cut_episodes(
                max((file.end for file in files), default=time.monotonic())
            )
        for name in ended:
            # Delete the file that the recorder did not finish
            finished = {file.path for file in self._in_memory}
            for path in (self.directory / name).glob("*.mcap"):
                if path not in finished:
                    path.unlink()
            # Cut the episodes where its last finished file ends
            self._cut_episodes(self._open_since[name])
            self._open_since[name] = float("inf")
            logger.error(
                f"The recorder '{name}' ended by itself with exit code "
                f"{self._ended[name]}. Nothing more is recorded in this run. Start "
                "the recipe again to record"
            )
        self._check_disk_limit()
        try:
            self._save_episodes()
            self._disk_warning_given = False
        except OSError as e:
            # Tried again at the next update, for as long as the memory allows
            if not self._disk_warning_given:
                logger.error(f"Cannot save the recording to disk: {e}")
                self._disk_warning_given = True
        self._free_memory()

    def _find_finished_files(self, recorders_ended: bool) -> None:
        """Takes over the files the recorders have closed.

        A file's times come from when it was seen open and closed.
        """
        now = time.monotonic()
        known = {file.path for file in self._in_memory}
        for recorder, open_since in list(self._open_since.items()):
            finished = {}
            for path in (self.directory / recorder).glob("*.mcap"):
                if path in known:
                    continue
                # NOTE: A recorder is done with a file when it ends with the MCAP bytes.
                # A new file starts with them and has nothing else yet
                with open(path, "rb") as file:
                    size = file.seek(0, os.SEEK_END)
                    file.seek(max(size - len(_MCAP_MAGIC), 0))
                    closed = size > len(_MCAP_MAGIC) and file.read() == _MCAP_MAGIC
                if closed or recorders_ended:
                    finished[path] = closed
            for path in sorted(finished, key=os.path.getmtime):
                # Keep the messages sent once that a closed file holds
                if finished[path] and recorder in self._sent_once:
                    self._keep_sent_once(path, self._sent_once[recorder])
                self._in_memory.append(
                    _File(path, open_since, time.monotonic(), path.stat().st_size)
                )
            if recorders_ended:
                self._open_since[recorder] = float("inf")
            elif finished:
                # They were open at the last check, so the next one is newer
                self._open_since[recorder] = self._last_check
        self._last_check = now

    def _cut_episodes(self, at: float) -> None:
        """Ends the episodes that go on after the given time, as cut short there"""
        with self._lock:
            for episode in self._unsaved:
                if episode.end is None or episode.end > at:
                    episode.end = max(at, episode.start)
                    episode.end_date = self._date(episode.end)
                    episode.status = "cut_short"

    def _keep_sent_once(self, path: Path, topics: Set[str]) -> None:
        """Keeps the newest message of each topic sent once that a file holds. The
        fixed transforms of all nodes are joined into one message"""
        # NOTE: Import here to keep rosbag2_py out of the component processes
        import rosbag2_py
        from tf2_msgs.msg import TFMessage

        try:
            reader = rosbag2_py.SequentialReader()
            reader.open(
                rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""),
            )
            # Get the types of the topics with messages from the summary of the file
            types = {
                topic.topic_metadata.name: topic.topic_metadata.type
                for topic in reader.get_metadata().topics_with_message_count
                if topic.message_count and topic.topic_metadata.name in topics
            }
            if not types:
                return
            reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
            # NOTE: read_next is deprecated from Lyrical on
            read_next = getattr(reader, "read_next_ext", reader.read_next)
            while reader.has_next():
                topic, data, stamp = read_next()[:3]
                # Join the fixed transforms with the ones of the other nodes
                if topic == TF_STATIC:
                    for transform in deserialize_message(data, TFMessage).transforms:
                        self._fixed_transforms[transform.child_frame_id] = transform
                    data = serialize_message(
                        TFMessage(transforms=list(self._fixed_transforms.values()))
                    )
                kept = self._sent_once_messages.get(topic, ())
                same = kept[:2] == (types[topic], data)
                # NOTE: The bytes that pad a field are not set, so the same message
                # can come as different bytes. Compare as messages when the bytes differ
                if not same and kept[:1] == (types[topic],):
                    kind = get_message(types[topic])
                    same = deserialize_message(kept[1], kind) == deserialize_message(
                        data, kind
                    )
                # Keep a message that differs, for a new file
                if not same:
                    self._sent_once_messages[topic] = (types[topic], data, stamp)
                    self._sent_once_file = None
        except RuntimeError as e:
            # Skip a file that cannot be read
            logger.error(f"Cannot read what was sent once from {path.name}: {e}")

    def _write_sent_once(self) -> str:
        """Writes the messages sent once to a file on disk, unless the last file
        has them already. Returns the name of the file"""
        if not self._sent_once_messages:
            return ""
        # Keep the last file while it is on disk
        if (
            self._sent_once_file
            and (self.episodes_directory / self._sent_once_file).exists()
        ):
            return self._sent_once_file
        # Write the file in memory with the ROS writer
        bag = self.directory / "sent_once"
        shutil.rmtree(bag, ignore_errors=True)
        try:
            messages = self._sent_once_messages
            writer = open_writer(
                str(bag), {topic: kind for topic, (kind, _, _) in messages.items()}
            )
            for topic, (_, data, stamp) in messages.items():
                writer.write(topic, data, stamp)
            writer.close()
        except RuntimeError as e:
            # Raise as a disk error, to be tried again at the next update
            raise OSError(str(e)) from e
        # Copy the file to disk
        name = f"sent_once_{self._sent_once_files}.mcap"
        self._copy_to_disk(next(bag.glob("*.mcap")), name)
        shutil.rmtree(bag)
        self._sent_once_files += 1
        self._sent_once_file = name
        return name

    def _save_episodes(self) -> None:
        """Moves what the episodes need to disk and writes the episode files"""
        with self._lock:
            episodes = list(self._unsaved)  # create copy to run loop without lock
        if episodes and self._run_lock is None:
            # Take the lock file of the run, with the names of its recorders
            lock_file = self.episodes_directory / _LOCK_FILE
            lock_file.parent.mkdir(parents=True, exist_ok=True)
            lock_file.write_text("\n".join(self._open_since))
            self._run_lock = os.open(lock_file, os.O_RDONLY)
            fcntl.flock(self._run_lock, fcntl.LOCK_EX)
        for episode in episodes:
            episode.write()
            # Add what was sent once when the files from before the episode are read
            if episode.sent_once is None and all(
                self._open_since[recorder] > episode.start
                for recorder in self._sent_once
            ):
                episode.sent_once = self._write_sent_once()
            while file := next(filter(episode.needs, self._in_memory), None):
                self._move_to_disk(file)
                # Copying can take long enough for the memory to fill up
                self._free_memory()
            episode.files = [
                file.path.name for file in self._on_disk if episode.needs(file)
            ]
            complete = episode.end is not None and all(
                open_since > episode.end for open_since in self._open_since.values()
            )
            if complete:
                if episode.lost_files:
                    episode.status = "incomplete"
                elif episode.status == "recording":
                    episode.status = "saved"
            episode.write()
            if complete:
                logger.info(
                    f"Recording {episode.path.stem} is on disk ({episode.status})"
                )
                with self._lock:
                    self._unsaved.remove(episode)
        with self._lock:
            if self._run_lock is not None and not self._unsaved:
                # Remove the lock file when every episode is on disk
                (self.episodes_directory / _LOCK_FILE).unlink(missing_ok=True)
                os.close(self._run_lock)
                self._run_lock = None

    def _move_to_disk(self, file: _File) -> None:
        self._copy_to_disk(file.path, file.path.name)
        file.path.unlink()
        self._in_memory.remove(file)
        self._on_disk.append(file)

    def _copy_to_disk(self, path: Path, name: str) -> None:
        target = self.episodes_directory / name
        partial = target.with_suffix(".part")
        try:
            # Copy with the time at which the recorder closed the file
            shutil.copy2(path, partial)
            with open(partial, "rb+") as copy:
                os.fsync(copy.fileno())
            os.replace(partial, target)
        except OSError:
            partial.unlink(missing_ok=True)
            raise
        self._disk_used += target.stat().st_size

    def _measure_disk(self) -> None:
        """Measures what the recordings of all recipes take on disk"""
        used = 0
        for directory, _, names in os.walk(Path(RECORDINGS).expanduser()):
            for name in names:
                try:
                    used += os.lstat(os.path.join(directory, name)).st_size
                except OSError:
                    # Skip a file that was removed meanwhile
                    continue
        self._disk_used = used
        self._disk_measured = time.monotonic()

    def _check_disk_limit(self) -> None:
        """Ends the episodes and takes no new one when the disk has no room left
        for what the memory can hold, and takes them again when it has"""
        now = time.monotonic()
        # Skip while there is room, and between two measurements at the limit
        if self._disk_full:
            if now - self._disk_measured < _DISK_CHECK_PERIOD:
                return
        elif self._disk_used + self._max_memory <= self._max_disk:
            return
        # Measure, as space may have been freed
        self._measure_disk()
        full = self._disk_used + self._max_memory > self._max_disk
        if full and not self._disk_full:
            self._disk_full = True
            # End the episodes now, while what they have in memory still fits
            self._cut_episodes(now)
            logger.warning(
                f"The recordings in {RECORDINGS} take {self._disk_used / 1e9:.2f} GB. "
                f"That leaves no room under their limit of {self._max_disk / 1e9:g} "
                "GB for what is in memory. Nothing more is recorded until space is "
                "freed there. See 'max_disk' in enable_recording"
            )
        elif self._disk_full and not full:
            self._disk_full = False
            logger.info(f"There is room in {RECORDINGS} again: recording goes on")

    def _free_memory(self) -> None:
        """Deletes files that are too old for a new episode, and the oldest ones
        when the memory limit is reached"""
        with self._lock:
            episodes = list(self._unsaved)
        now = time.monotonic()
        used = sum(path.stat().st_size for path in self.directory.glob("*/*.mcap"))
        for file in list(self._in_memory):
            needed_by = [episode for episode in episodes if episode.needs(file)]
            too_much = used > self._max_memory
            if not too_much and (needed_by or file.end > now - self._keep_before):
                continue
            file.path.unlink()
            self._in_memory.remove(file)
            self._available_from = max(self._available_from, file.end)
            used -= file.size
            for episode in needed_by:
                episode.lost_files.append(file.path.name)
            if needed_by:
                logger.error(
                    f"Lost {file.path.name} of a recording episode: the disk is too "
                    "slow or full, and the recording reached its memory limit"
                )
            elif too_much and not self._memory_warning_given:
                self._memory_warning_given = True
                logger.warning(
                    f"The recording reached its limit of {self._max_memory / 1e9:.2g} GB "
                    f"of memory. Only about the last {now - file.end:.0f} seconds can "
                    "be kept when an event comes. Raise 'max_memory' in "
                    "enable_recording, or record less"
                )

    @staticmethod
    def _free_memory_of_killed_recipes() -> None:
        """Removes what a recipe that was killed has left in memory"""
        for directory in Path(MEMORY).glob("ros_sugar_recording_*"):
            try:
                lock = os.open(directory, os.O_RDONLY)
            except OSError:  # of another user
                continue
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                shutil.rmtree(directory, ignore_errors=True)
            except BlockingIOError:  # of a recipe that is running
                pass
            finally:
                os.close(lock)

    @staticmethod
    def _killed_recipes() -> Iterator[Tuple[Path, List[str]]]:
        """Finds the run folders that killed recipes left with unfinished episodes,
        and the names of their recorders. A folder is locked while it is handed out
        """
        for lock_file in Path(RECORDINGS).expanduser().glob(f"*/{_LOCK_FILE}"):
            try:
                lock = os.open(lock_file, os.O_RDONLY)
            except OSError:  # removed meanwhile
                continue
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                yield lock_file.parent, lock_file.read_text().split()
            except BlockingIOError:  # of a recipe that is running
                pass
            finally:
                os.close(lock)

    @staticmethod
    def repair() -> Dict[str, Tuple[int, int]]:
        """Closes the episodes that killed recipes left as still recording, and
        removes the ones with no file on disk. An episode ends where the last
        finished files of all its recorders end

        :return: Number of episodes closed and removed, by run folder
        :rtype: Dict[str, Tuple[int, int]]
        """
        repaired = {}
        for run, recorders in Recording._killed_recipes():
            closed = 0
            # Numbers of the episodes with no file on disk
            empty = []
            for path in run.glob("episode_*.json"):
                episode = json.loads(path.read_text())
                if episode["status"] != "recording":
                    continue
                # Name only the files that are on disk
                episode["files"] = [
                    name for name in episode["files"] if (run / name).exists()
                ]
                # Leave an episode with no file to be removed
                if not episode["files"]:
                    empty.append(int(path.stem.rsplit("_", 1)[1]))
                    continue
                start = datetime.fromisoformat(episode["start"]).timestamp()
                # Get the time at which each recorder closed its last file
                ends = [
                    max(
                        (
                            os.path.getmtime(run / name)
                            for name in episode["files"]
                            if name.rsplit("_", 1)[0] == recorder
                        ),
                        default=start,
                    )
                    for recorder in recorders
                ]
                # Keep the end of an episode that was stopped before
                if episode["end"]:
                    ends.append(datetime.fromisoformat(episode["end"]).timestamp())
                end = max(min(ends), start)
                episode["end"] = datetime.fromtimestamp(end).astimezone().isoformat()
                episode["status"] = "cut_short"
                partial = path.with_suffix(".part")
                partial.write_text(json.dumps(episode, indent=2, ensure_ascii=False))
                os.replace(partial, path)
                closed += 1
            # Remove what was being written and unfinished, then the lock file
            for partial in run.glob("*.part"):
                partial.unlink()
            (run / _LOCK_FILE).unlink()
            # Remove the episodes with no file, and the folder with its last episode
            for number in empty:
                Recording.remove(run.name, number)
            repaired[run.name] = (closed, len(empty))
        return repaired

    @staticmethod
    def remove(run: str, episode: Optional[int] = None) -> None:
        """Removes a recording run, or one of its episodes with the files that no
        other episode of the run needs

        :param run: Name of the run folder
        :type run: str
        :param episode: Number of the episode, or None for the whole run
        :type episode: Optional[int]
        :raises ValueError: If there is no such run or episode, or an episode of
            the run is being recorded
        """
        recordings = Path(RECORDINGS).expanduser()
        folder = recordings / run
        # Take only a folder present in the recordings
        if folder not in recordings.glob("*") or not folder.is_dir():
            raise ValueError(f"No run '{run}' in {RECORDINGS}")
        lock = None
        try:
            # Refuse a run while one of its episodes is being recorded
            with suppress(FileNotFoundError):
                lock = os.open(folder / _LOCK_FILE, os.O_RDONLY)
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if episode is None:
                shutil.rmtree(folder)
                return
            # Get the files that each episode of the run needs
            needs = {}
            for path in folder.glob("episode_*.json"):
                content = json.loads(path.read_text())
                needs[path] = {*content["files"], content.get("sent_once")}
            path = folder / f"episode_{episode}.json"
            if path not in needs:
                raise ValueError(f"No episode {episode} in run '{run}'")
            # Remove the files that only this episode needs, then its own file
            for name in needs.pop(path).difference(*needs.values()) - {None}:
                (folder / Path(name).name).unlink(missing_ok=True)
            path.unlink()
            # Remove the folder with its last episode
            if not needs:
                shutil.rmtree(folder)
        except BlockingIOError:
            raise ValueError(f"An episode of run '{run}' is being recorded") from None
        finally:
            if lock is not None:
                os.close(lock)


class PluginRecorder:
    """Records the feedback and the commands that robot plugins have on their bus.
    Runs in a process of its own, and writes files as a ROS recorder does, to
    ``<directory>/<name>``.
    """

    def __init__(
        self,
        name: str,
        plugins: List[Dict[str, Any]],
        bus_endpoint: str,
        feedbacks: Dict[str, List[str]],
        commands: Dict[str, Dict[str, str]],
        directory: str,
        max_file_size: int,
    ) -> None:
        """
        :param name: `PLUGIN_STATE` or `PLUGIN_SENSORS`
        :type name: str
        :param plugins: Specs of the plugins
        :type plugins: List[Dict[str, Any]]
        :param bus_endpoint: Socket name of the bus of the plugins
        :type bus_endpoint: str
        :param feedbacks: Keys of the feedbacks to record, by plugin id
        :type feedbacks: Dict[str, List[str]]
        :param commands: ROS types of the commands to record, by plugin id and key
        :type commands: Dict[str, Dict[str, str]]
        :param directory: Existing directory of the recording
        :type directory: str
        :param max_file_size: Bytes after which a file ends before its duration
        :type max_file_size: int
        """
        # NOTE: Import here, as the plugins import the components, which import this
        from ..robot.bus import SocketFeedbackBus
        from ..robot.plugin import Plugin

        self._logger = get_logger(f"{name}_recorder")
        # Messages still to write, as topic, data and time
        self._queue: queue.Queue = queue.Queue(_QUEUE_SIZE[name])
        self._lost = 0
        # Whether the pictures of a topic are written as JPEG, set by its first picture
        self._as_jpeg: Dict[str, bool] = {}
        # Connect to the plugin bus as a best effort client that is never waited for
        bus = SocketFeedbackBus(bus_endpoint, best_effort=True)
        bus.connect()
        topics = {TICK_TOPIC: "std_msgs/msg/String"}
        for spec in plugins:
            plugin = Plugin.from_spec(spec)
            plugin.set_bus(bus)
            for key in feedbacks.get(plugin.id, []):
                feedback = plugin.feedbacks[key]
                # Name the topic in the files after the channel on the bus
                topic = f"/{feedback.channel}"
                ros_type = feedback.msg_type.get_ros_type()
                # Add the topic now, unless it is of raw pictures
                if not_picture := ros_type is not Image:
                    topics[topic] = ros_msg_type_name(ros_type)
                # Take raw pictures as messages and the rest as bytes
                plugin.subscribe_feedback(
                    feedback, partial(self._take, topic), serialized=not_picture
                )
            for key, ros_type in commands.get(plugin.id, {}).items():
                command = plugin.commands[key]
                # Name the topic after the channel of the command
                topic = f"/{command.channel}"
                topics[topic] = ros_type
                bus.subscribe(command.recording_channel, partial(self._take, topic))
        self._writer = open_writer(
            os.path.join(directory, name), topics, max_file_size, FILE_DURATION
        )
        # Keep the count of the topics to number those that are added later
        self._topic_count = len(topics)

    def _take(self, topic: str, data: Union[bytes, Image]) -> None:
        """Takes a serialized message or a raw picture from the bus, to be written"""
        try:
            self._queue.put_nowait((topic, data, time.time_ns()))
        except queue.Full:
            if not self._lost:
                self._logger.warning(
                    "Losing messages: they come faster than they can be written"
                )
            self._lost += 1

    def run(self) -> None:
        """Writes what comes from the bus, until the process is told to end"""
        ending = threading.Event()
        # End on both signals of the launcher
        for number in (signal.SIGINT, signal.SIGTERM):
            signal.signal(number, lambda *_: ending.set())
        tick = serialize_message(String())
        written = time.monotonic()
        while not ending.is_set():
            try:
                topic, data, stamp = self._queue.get(timeout=0.1)
            except queue.Empty:
                if time.monotonic() - written < 1.0:
                    continue
                # Write a tick, as a file ends only when a message is written
                topic, data, stamp = TICK_TOPIC, tick, time.time_ns()
            if isinstance(data, Image):
                if topic not in self._as_jpeg:
                    # Add the topic as JPEG when JPEG can hold its first picture
                    as_jpeg = data.encoding.lower() in JPEG_ENCODINGS
                    add_topic(
                        self._writer,
                        self._topic_count + len(self._as_jpeg),
                        topic,
                        ros_msg_type_name(CompressedImage if as_jpeg else Image),
                    )
                    self._as_jpeg[topic] = as_jpeg
                if self._as_jpeg[topic]:
                    data = compress_image(data, _JPEG_QUALITY)
                data = serialize_message(data)
            self._writer.write(topic, data, stamp)
            written = time.monotonic()
        self._writer.close()
        if self._lost:
            self._logger.warning(f"Lost {self._lost} messages in all")
