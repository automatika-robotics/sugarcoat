"""Base Component"""

import importlib
import inspect
import json
import threading
import time
from contextlib import contextmanager
from copy import deepcopy
from functools import partial, wraps
from typing import (
    Any,
    Callable,
    Dict,
    Iterable,
    List,
    Optional,
    Sequence,
    Set,
    Tuple,
    Type,
    Union,
)

import rclpy.callback_groups as ros_callback_groups
from action_msgs.srv import CancelGoal
from automatika_ros_sugar.srv import (
    ChangeParameter,
    ChangeParameters,
    ConfigureFromFile,
    ExecuteMethod,
    ReplaceTopic,
)
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State as LifecycleStateMsg
from rclpy import lifecycle
from rclpy import logging as rclpy_logging
from rclpy.action.server import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.client import Client
from rclpy.lifecycle.node import LifecycleState, TransitionCallbackReturn
from rclpy.publisher import Publisher as ROSPublisher
from rclpy.subscription import Subscription
from rclpy.utilities import try_shutdown
from std_srvs.srv import Trigger
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from ..base_clients import ActionClientConfig
from .action import Action
from .event import Event, EventBlackboardEntry
from .action import bind_monitored_actions
from ..io.callbacks import GenericCallback
from ..io.ipc import ExternalProcessorClient, processor_id
from ..config.base_attrs import explicit_fields
from ..config.base_config import (
    BaseAttrs,
    BaseComponentConfig,
    ComponentRunType,
    ExternalProcessorType,
    QoSConfig,
)
from ..io.publisher import Publisher
from ..io.supported_types import (
    SupportedType,
    add_additional_datatypes,
    from_jsonable,
)
from ..io.topic import Topic
from ..launch.recording import GOAL_TOPIC
from ..tf import TFListener, TFListenerConfig
from ..utils import (
    ActionReturnType,
    camel_to_snake_case,
    check_cpus,
    component_action,
    component_fallback,
    destroy_action_entities,
    get_methods_with_decorator,
    log_srv,
    parse_action_result,
)
from .fallbacks import ComponentFallbacks, Fallback
from .status import Status


class BaseComponent(lifecycle.Node):
    def __init__(
        self,
        component_name: str,
        inputs: Optional[Sequence[Topic]] = None,
        outputs: Optional[Sequence[Topic]] = None,
        config: Optional[BaseComponentConfig] = None,
        config_file: Optional[str] = None,
        callback_group: Optional[ros_callback_groups.CallbackGroup] = None,
        fallbacks: Optional[ComponentFallbacks] = None,
        main_action_type: Optional[type] = None,
        main_srv_type: Optional[type] = None,
        **kwargs,
    ):
        """Initialize a component

        :param component_name: ROS2 node name
        :type component_name: str
        :param inputs: Component input topics, defaults to None
        :type inputs: Optional[Sequence[Topic]], optional
        :param outputs: Component output topics, defaults to None
        :type outputs: Optional[Sequence[Topic]], optional
        :param config: Component config, defaults to None
        :type config: Optional[BaseComponentConfig], optional
        :param config_file: Path to configuration file (yaml, json, toml), defaults to None
        :type config_file: Optional[str], optional
        :param callback_group: Main callback group, defaults to None
        :type callback_group: rclpy.callback_groups.CallbackGroup, optional
        :param fallbacks: Component fallbacks, defaults to None
        :type fallbacks: Optional[ComponentFallbacks], optional
        :param main_action_type: Component main ROS2 action server type (Used when the component is running as an ActionServer), defaults to None
        :type main_action_type: Optional[type], optional
        :param main_srv_type: Component main ROS2 service type (Used when the component is running as a Server), defaults to None
        :type main_srv_type: Optional[type], optional
        """
        # Component health status - Inits with healthy status
        self.health_status = Status()

        # Setup Config
        self.config: BaseComponentConfig = config or BaseComponentConfig()

        # Set callback group
        self.callback_group = callback_group or ReentrantCallbackGroup()

        # SET NAME AND CALLBACK GROUP
        self.node_name = component_name

        # Setup the launch command-line arguments list
        self._cmd_line_kwargs_list = []

        # List to keep all node clients
        self.clients_list = []

        # setup inputs and outputs
        self.callbacks: Dict[str, GenericCallback] = {}
        if inputs:
            self.in_topics = self._reparse_inputs_callbacks(inputs)
            self.callbacks = {
                input.name: input.msg_type.callback(input, node_name=self.node_name)
                for input in self.in_topics
            }

        self.publishers_dict: Dict[str, Publisher] = {}
        if outputs:
            self.out_topics = self._reparse_outputs_converts(outputs)
            self.publishers_dict = {
                output.name: Publisher(output, node_name=self.node_name)
                for output in self.out_topics
            }

        self._config_file = config_file

        self.__fallbacks = fallbacks or ComponentFallbacks()
        self.__fallbacks_giveup: bool = False
        # Names the ExecuteMethod service may call, found on first use
        self.__remote_methods: Optional[Set[str]] = None
        self.__fallbacks_listeners: List[Subscription] = []
        # Blackboard to store latest messages for all topics required for all fallbacks
        # {'topic_1_name': RosMsg, 'topic_2_name': ROSMsg, ... }
        self._fallbacks_topics_blackboard: Dict[str, EventBlackboardEntry] = {}
        self._fallbacks_topics_timeout: Dict[str, float] = {}

        # Created on activation, but declared here so that tearing the component
        # down is safe whatever state it reached
        self._default_services: List = []
        self.health_status_publisher: Optional[ROSPublisher] = None

        if self.config._use_without_launcher:
            # Create default services for changing config/inputs/outputs during runtime
            self._create_default_services()

        self.action_type = main_action_type
        self.service_type = main_srv_type
        self._external_processors: Dict[
            str,
            Tuple[
                List[Union[Callable, ExternalProcessorClient]], ExternalProcessorType
            ],
        ] = {}
        # Socket of the launcher's external processor server, set by the launcher
        self._external_processors_endpoint: Optional[str] = None

        self.__events: Optional[List[Event]] = None
        self.__actions: Optional[List[List[Action]]] = None
        self.__event_listeners: List[Subscription] = []

        # To manage algorithms config
        self._algorithms_config: Dict[
            str, Dict
        ] = {}  # Dictionary of user defined algorithms configuration

        # Health status topic
        self.__health_status_topic = Topic(
            name=f"{self.node_name}/status", msg_type="ComponentStatus"
        )

        # Main goal handle (to execute one goal at a time)
        # TODO: add config parameter (one goal vs goal queue)
        self._main_goal_handle = None
        self._main_goal_lock = threading.Lock()
        # Publisher of the accepted goals, only when the component is recorded
        self._main_goals_publisher: Optional[ROSPublisher] = None
        # Guards the event blackboard and the per topic event index, which a
        # A monitored Action can extend at runtime from a worker thread when it
        # starts watching its success condition
        self._events_lock = threading.Lock()
        self._main_action_name: Optional[str] = None
        self._main_srv_name: Optional[str] = None

        # Additional types from derived packages
        self._additional_types: List[Type[SupportedType]] = []

        # Command prefix for this component's process in multiprocess launch,
        # e.g. "nice -n 10" or "perf record".
        self.launch_prefix: Optional[str] = None
        # Preferred cores that the component runs on
        self._cpus: Optional[List[int]] = None

        # Plugins attached by the Launcher, keyed by plugin id (HOST instances
        # in multithreaded launch, reconstructed CLIENT instances in
        # multiprocess launch)
        self._plugins: Dict[str, Any] = {}
        # Names of input/output topics bound to non-ROS robot plugin transports
        self._external_topics: set = set()
        # Recipe topic name -> ROS topic its subscriber is created on, for
        # inputs a robot plugin serves over a ROS topic of its own
        self._plugin_ros_inputs: Dict[str, str] = {}
        # Recipe topic name -> ROS topic its publisher is created on, for
        # outputs a robot plugin takes over a ROS topic of its own
        self._plugin_ros_outputs: Dict[str, str] = {}
        # Feedback-bus subscription handles to release on deactivation
        self._robot_plugin_bus_handles: List = []

        # TF lookup: one buffer (and so one /tf + /tf_static subscription) per
        # node, shared by every frame pair the component looks up
        self._tf_buffer: Optional[Buffer] = None
        self._tf_transform_listener: Optional[TransformListener] = None
        self._tf_listeners: Dict[Tuple[str, str], TFListener] = {}
        # Input topic name -> (goal frame, is the mount rigid). Declared by the
        # component (usually in init_variables)
        self._input_frame_targets: Dict[str, Tuple[str, bool]] = {}
        # Keys already reported through log_once
        self._logged_once: Set[str] = set()

        # To use without launcher -> Init the ROS2 node directly
        if self.config._use_without_launcher:
            self.rclpy_init_node(component_name, **kwargs)

    def rclpy_init_node(self, *args, **kwargs):
        """
        To init the node with rclpy and activate default services
        """
        # Apply Logging Level
        rclpy_logging.set_logger_level(
            self.node_name,
            rclpy_logging.get_logging_severity_from_string(self.config.log_level),
        )
        # Activate Node
        lifecycle.Node.__init__(self, self.node_name, *args, **kwargs)
        self.get_logger().info(
            f"LIFECYCLE NODE {self.get_name()} STARTED AND REQUIRES CONFIGURATION"
        )

    def is_node_initialized(self) -> bool:
        """Checks if the rclpy Node is initialized

        :return: Is node initialized
        :rtype: bool
        """
        from rclpy.utilities import ok

        return ok()

    # TODO: The two methods below write the selected callback/converter onto the
    # message type class, which every component in the process shares, so the
    # first component to select decides for all the others (problem only in threaded launch). Fix this and do not write to the class.
    def _reparse_inputs_callbacks(self, inputs: Sequence[Topic]) -> Sequence[Topic]:
        """Select inputs callbacks. Selects a callback for each input from the same component package if it exists. Otherwise, the first available callback will be assigned. Note: This method is added to enable using components from multiple packages in the same script, where each component prioritizes using callbacks from its own package.

        :param inputs: Input topics
        :type inputs: List[Topic]
        :return: Input topics with selected callbacks
        :rtype: List[Topic]
        """
        for inp in inputs:
            if inp and isinstance(inp.msg_type.callback, List):
                inp.msg_type.callback = self._pick_from_own_package(
                    inp.msg_type.callback
                )
        return inputs

    def _reparse_outputs_converts(self, outputs: Sequence[Topic]) -> Sequence[Topic]:
        """Select outputs converters. Selects a converter for each output from the same component package if it exists. Otherwise, the first available converter will be assigned. Note: This method is added to enable using components from multiple packages in the same script, where each component prioritizes using converters from its own package.

        :param outputs: Output topics
        :type outputs: List[Topic]
        :return: Output topics with selected converters
        :rtype: List[Topic]
        """
        for out in outputs:
            if out and isinstance(out.msg_type.convert, List):
                out.msg_type.convert = self._pick_from_own_package(out.msg_type.convert)
        return outputs

    def _pick_from_own_package(self, options: List) -> Any:
        """Pick the option defined in the package of the component, or the first one

        :param options: Callbacks or converters of one message type
        :type options: List
        :return: Selected callback or converter
        :rtype: Any
        """
        package = self.__module__.split(".")[0]
        for option in options:
            if option.__module__.split(".")[0] == package:
                return option
        return options[0]

    def _warn_orphaned_plugin_topics(self):
        """Emit a warning for any ``use_plugin`` topic with no plugin to serve it.

        A recipe cannot reach here: `Launcher._validate_plugin_references`
        raises at bringup, where both the components and the plugins are known.
        This covers a component run on its own, which is already up by the time
        it finds out and can only carry on as plain ROS.
        """
        in_topics = [cb.input_topic for cb in self.callbacks.values()]
        out_topics = [pub.output_topic for pub in self.publishers_dict.values()]
        orphaned = [t.name for t in in_topics + out_topics if t.use_plugin]
        if orphaned:
            self.get_logger().warning(
                f"Component '{self.node_name}' has {len(orphaned)} topic(s) "
                f"asking for a plugin, but none is attached: {orphaned}. "
                "Those topics will behave as ordinary ROS topics."
            )

    @property
    def cpus(self) -> Optional[List[int]]:
        """CPU cores this component's process runs on in multiprocess launch,
        or ``None`` to leave it where the launcher runs."""
        return self._cpus

    @cpus.setter
    def cpus(self, cpus: Optional[Iterable[int]]) -> None:
        self._cpus = check_cpus(cpus, f"Component '{self.node_name}'")

    @property
    def _robot_plugin(self) -> Optional[Any]:
        """Convenience method to get attached plugin that describes the robot,
        if any. A recipe has at most one.
        """
        from ..robot.plugin import PluginRole

        for plugin in self._plugins.values():
            if plugin.role is PluginRole.ROBOT:
                return plugin
        return None

    @_robot_plugin.setter
    def _robot_plugin(self, plugin: Optional[Any]) -> None:
        """Attach (or clear) the robot plugin, leaving other plugins alone."""
        from ..robot.plugin import PluginRole

        for key, attached in list(self._plugins.items()):
            if attached.role is PluginRole.ROBOT:
                del self._plugins[key]
        if plugin is not None:
            self.add_plugin(plugin)

    def add_plugin(self, plugin: Any) -> None:
        """Attach a plugin to this component.

        :param plugin: The plugin instance to attach
        :type plugin: Plugin
        """
        # `id` falls back to a slug of the plugin's name, so it is addressable
        # whether or not the recipe named it
        self._plugins[plugin.id] = plugin

    def _plugin_for_topic(self, topic) -> Optional[Any]:
        """Resolve which attached plugin serves a topic.

        ``use_plugin=True`` means the robot plugin, one per recipe.
        A string names a plugin by its id.

        :param topic: The topic to resolve
        :type topic: Topic

        :return: The plugin serving this topic, or None if it is not
            plugin-backed or the named plugin is not attached
        :rtype: Optional[Plugin]
        """
        if not topic.use_plugin:
            return None
        if topic.use_plugin is True:
            plugin = self._robot_plugin
            if plugin is None:
                self.get_logger().error(
                    f"Topic '{topic.name}' asks for the robot plugin but none is "
                    "attached. Falling back to an ordinary ROS topic."
                )
            return plugin
        plugin = self._plugins.get(topic.use_plugin)
        if plugin is None:
            self.get_logger().error(
                f"Topic '{topic.name}' is bound to plugin '{topic.use_plugin}', "
                f"which is not attached to this component. Attached plugins: "
                f"{', '.join(self._plugins) or 'none'}. Falling back to an "
                "ordinary ROS topic."
            )
        return plugin

    def _use_robot_plugin(self):
        """Adapt the component's inputs/outputs to the robot plugin.

        Only topics that opt in with ``use_plugin=True`` or
        ``use_plugin=<plugin.id>`` are rewired. The plugin entry is resolved by
        ``topic.name`` first (so a recipe can disambiguate sibling feedbacks
        of the same type by naming the topic after the plugin's registry key) and
        falls back to a unique-type match when no key matches.
        ``use_plugin=False`` (the default) means the topic is internal,
        never claimed by the plugin even if a matching type exists.

        ROS-topic transports keep the recipe's topic name and point the
        subscriber or publisher at the plugin's topic; non-ROS transports are
        bound through the feedback bus or the command adapter.
        """
        from ..robot.plugin import AmbiguousPluginEntryError
        from ..robot.transports.ros import RosTopicTransport

        self.get_logger().info(
            f"Adapting component '{self.node_name}' to plugins: "
            f"{', '.join(self._plugins) or 'none'}"
        )

        # Handle Robot Feedback (System Input Topics). Snapshot the topics
        # first, _attach_external_feedback / _replace_input_topic mutate
        # the callbacks dict as we go.
        for topic in [cb.input_topic for cb in list(self.callbacks.values())]:
            if topic.name in self._external_topics:
                continue
            plugin = self._plugin_for_topic(topic)
            if plugin is None:
                continue
            try:
                feedback = plugin.resolve_feedback(topic.name, topic.msg_type.__name__)
            except (TypeError, AmbiguousPluginEntryError) as e:
                # Surface miswired topics loudly but let component launch
                # Falls back to an ordinary ROS topic
                self.get_logger().error(
                    f"Topic '{topic.name}' could not be bound to the robot "
                    f"plugin: {e} Falling back to an ordinary ROS subscription."
                )
                continue
            if feedback is None:
                self.get_logger().error(
                    f"Topic '{topic.name}' ({topic.msg_type.__name__}) opted "
                    f"into the robot plugin ({plugin.metadata.name}) but no "
                    "matching feedback was found. Falling back to an "
                    "ordinary ROS subscription."
                )
                continue
            transport = feedback.transport
            if isinstance(transport, RosTopicTransport):
                self._bind_ros_feedback(topic, feedback, transport)
            else:
                self._attach_external_feedback(topic, feedback, plugin)

        # Handle Robot Commands (System Output Topics). Snapshot first, as
        # _replace_output_by_transport mutates publishers_dict as we go.
        for topic in [pub.output_topic for pub in list(self.publishers_dict.values())]:
            if topic.name in self._external_topics:
                continue
            plugin = self._plugin_for_topic(topic)
            if plugin is None:
                continue
            try:
                command = plugin.resolve_command(topic.name, topic.msg_type.__name__)
            except (TypeError, AmbiguousPluginEntryError) as e:
                # Contains a mis-wired topic to itself, fall back to an ordinary
                # ROS publisher.
                self.get_logger().error(
                    f"Topic '{topic.name}' could not be bound to the robot "
                    f"plugin: {e} Falling back to an ordinary ROS publisher."
                )
                continue
            if command is None:
                self.get_logger().error(
                    f"Topic '{topic.name}' ({topic.msg_type.__name__}) opted "
                    f"into the robot plugin ({plugin.metadata.name}) but no "
                    "matching command was found. Falling back to an "
                    "ordinary ROS publisher."
                )
                continue
            transport = command.transport
            if isinstance(transport, RosTopicTransport):
                self._bind_ros_command(topic, command, transport)
            else:
                self._replace_output_by_transport(topic, command, plugin)

    def _bind_ros_feedback(self, topic: Topic, feedback, transport) -> None:
        """Serve an input from the ROS topic a robot plugin publishes it on.

        The recipe's topic name stays the input's identity. Only the subscription
        points at the plugin's topic, with the plugin's message type and QoS,
        the way `_attach_external_feedback` keeps the name for non-ROS transports.

        :param topic: The component input topic being adapted.
        :param feedback: The `robot.feedback.Feedback` to bind.
        :param transport: Its `robot.transports.RosTopicTransport`.
        """
        old_callback = self.callbacks.get(topic.name)
        if old_callback is None:
            self.get_logger().error(
                f"Cannot bind robot feedback: no callback slot for input '{topic.name}'"
            )
            return
        new_topic = Topic(
            name=topic.name,
            msg_type=transport.msg_type,
            qos_profile=transport.qos,
            use_plugin=topic.use_plugin,
        )
        new_callback = new_topic.msg_type.callback(new_topic, node_name=self.node_name)
        # Adaptation runs before the subscribers are created; this is where
        # the input's subscriber will be pointed
        self._plugin_ros_inputs[topic.name] = transport.topic_name
        self.callbacks[topic.name] = new_callback
        self._update_inactive_input_topic(old_callback.input_topic, new_topic)
        self.get_logger().info(
            f"Input '{topic.name}' bound to robot plugin feedback "
            f"'{feedback.key}' via ROS topic '{transport.topic_name}'"
        )

    def _bind_ros_command(self, topic: Topic, command, transport) -> None:
        """Send an output on the ROS topic a robot plugin takes it from.

        The recipe's topic name stays the output's identity. Only the publisher
        points at the plugin's topic, with the plugin's message type and QoS,
        the way `_replace_output_by_transport` keeps the name for non-ROS
        transports.

        :param topic: The component output topic being adapted.
        :param command: The :class:`~ros_sugar.robot.command.RobotCommand` to bind.
        :param transport: Its `robot.transports.RosTopicTransport`.
        """
        publisher = self.publishers_dict[topic.name]
        try:
            new_topic = Topic(
                name=topic.name,
                msg_type=transport.msg_type,
                qos_profile=transport.qos,
                use_plugin=topic.use_plugin,
            )
        except Exception as e:
            self.get_logger().error(
                f"Topic '{topic.name}' could not be bound to the robot "
                f"plugin: {e} Falling back to an ordinary ROS publisher."
            )
            return
        # Point the publisher at the plugin's topic
        self._plugin_ros_outputs[topic.name] = transport.topic_name
        old_topic = publisher.output_topic
        publisher.output_topic = new_topic
        self._update_inactive_output_topic(old_topic, new_topic)
        self.get_logger().info(
            f"Output '{topic.name}' bound to robot plugin command "
            f"'{command.key}' via ROS topic '{transport.topic_name}'"
        )

    def _attach_external_feedback(self, topic: Topic, feedback, plugin) -> None:
        """Bind a non-ROS robot feedback stream into the component's callback slot.

        No ROS subscription is created for ``topic``; instead the component
        subscribes to the plugin's feedback bus and decoded ROS messages are
        pushed into a `io.callbacks.GenericCallback` slot the component reads
        from, so component code is unaware the data did not arrive over ROS.

        The plugin decodes to ``feedback.msg_type``, which may differ from the
        component's originally-declared input type (e.g. a manufacturer's custom
        message standing in for ``Odometry``). The component's callback object
        is therefore swapped for one of ``feedback.msg_type``, keeping the
        original topic name as the ``callbacks`` dict key.

        :param topic: The component input topic being adapted.
        :param feedback: The `robot.feedback.Feedback` to bind.
        """
        old_callback = self.callbacks.get(topic.name)
        if old_callback is None:
            self.get_logger().error(
                f"Cannot bind robot feedback: no callback slot for input '{topic.name}'"
            )
            return
        # Build a callback for the feedback's (possibly custom) message type,
        # keyed under the original topic name so component code is unaware.
        new_topic = Topic(
            name=topic.name,
            msg_type=feedback.msg_type,
            qos_profile=topic.qos_profile,
            use_plugin=topic.use_plugin,
        )
        new_callback = feedback.msg_type.callback(new_topic, node_name=self.node_name)
        if old_callback._subscriber:
            self.destroy_subscription(old_callback._subscriber)
        self.callbacks[topic.name] = new_callback
        self._update_inactive_input_topic(old_callback.input_topic, new_topic)
        handle = plugin.subscribe_feedback(feedback, new_callback.callback)
        self._robot_plugin_bus_handles.append(handle)
        self._external_topics.add(topic.name)
        self.get_logger().info(
            f"Input '{topic.name}' bound to robot plugin feedback "
            f"'{feedback.key}' via {feedback.transport.kind}"
        )

    def _replace_output_by_transport(self, topic: Topic, command, plugin) -> None:
        """Replace a component output publisher with a robot plugin command adapter.

        ``Publisher`` in ``publishers_dict`` is swapped (under the same key) for
        a `robot.adapters.RobotCommandPublisher` that runs the component's
        pre-processors, encodes the output, and sends it through the command's
        transport. Any ROS publisher already created is destroyed.

        :param topic: The component output topic being adapted.
        :param command: The :class:`~ros_sugar.robot.command.RobotCommand` to route to.
        """
        from ..robot.adapters import RobotCommandPublisher
        from ..robot.transports.ros import RosServiceTransport

        normalized_topic_name = (
            topic.name[1:] if topic.name.startswith("/") else topic.name
        )
        old_publisher = self.publishers_dict.get(normalized_topic_name)
        transport = command.transport

        # ROS service transports need the component's node to create their client
        if isinstance(transport, RosServiceTransport):
            transport.bind_node(self)
        # Prepare the command transport for sending
        plugin.open_command(command)

        adapter = RobotCommandPublisher(
            plugin, command, topic, node_name=self.node_name
        )
        # Preserve the original publisher's pre-processor chain
        if old_publisher is not None:
            if getattr(old_publisher, "_pre_processors", None):
                adapter.add_pre_processors(old_publisher._pre_processors)
            if getattr(old_publisher, "_publisher", None):
                self.destroy_publisher(old_publisher._publisher)

        self.publishers_dict[normalized_topic_name] = adapter
        self._external_topics.add(normalized_topic_name)
        self.get_logger().info(
            f"Output '{topic.name}' bound to robot plugin command "
            f"'{command.key}' via {transport.kind}"
        )

    # Managing algorithms
    @property
    def algorithms_config(self) -> Dict:
        """
        Getter of the user defined algorithms config types

        :return: Algorithms configurations types
        :rtype: List[type]
        """
        return self._algorithms_config

    @algorithms_config.setter
    def algorithms_config(self, configs: Union[BaseAttrs, List[BaseAttrs]]):
        """
        Setter of robot configuration

        :param config: Robot configuration
        :type config: RobotConfig
        """
        if not isinstance(configs, List):
            configs = [configs]
        for config in configs:
            # Only apply fields actually set, not a full snapshot. So fields set
            # by the component itself are not written over
            self._algorithms_config[config.__class__.__name__] = explicit_fields(config)

    def _configure_algorithm(self, algo_config: BaseAttrs) -> BaseAttrs:
        """Configure an algorithm from the user defined configuration classes

        Applied in increasing order of precedence: whatever the caller passed
        in, then the configuration set on the component in code, then the
        configuration file. The file wins, so a deployment can retune an
        algorithm without editing the code that launched it.

        :param algo_config: Algorithm base configuration class
        :type algo_config: BaseAttrs
        :return: Updated algorithm configuration or default
        :rtype: BaseAttrs
        """
        algo_config_name = algo_config.__class__.__name__
        if config_dict := self.algorithms_config.get(algo_config_name):
            algo_config.from_dict(config_dict)
        if self._config_file:
            # only write the keys the file actually declares
            algo_config.from_file(
                self._config_file,
                nested_root_name=f"{self.node_name}.{algo_config_name.partition('Config')[0]}",
            )
        return algo_config

    @property
    def ui_main_action_input(self) -> ActionClientConfig:
        """Get a UI input for the the component's main action server (if present)

        :return: Client config for the component's main action
        :rtype: Optional[ActionClientConfig]
        """
        if self.main_action_name and self.action_type:
            return ActionClientConfig(
                action_type=self.action_type, name=self.main_action_name
            )
        raise TypeError(
            f"Component {self.node_name} is not of an ACTION_SERVER type or does not have a main_action_server implemented."
        )

    @property
    def status_topic(self) -> Topic:
        """Get the component health status topic

        :return: Health status topic
        :rtype: Topic
        """
        return self.__health_status_topic

    @property
    def recording_topics(self) -> Sequence[Topic]:
        """Get the topics a recording of the component adds to its inputs and outputs.
        Published only when ``config._recorded`` is set

        :return: Topics published for a recording
        :rtype: Sequence[Topic]
        """
        return []

    def inspect_component(self) -> str:
        """Returns a string representation of the component's configuration, including its inputs, outputs, and other relevant details.

        :return: A string representation of the component's configuration
        :rtype: str
        """
        lines = [f"Component: {self.node_name}", f"Type: {type(self).__name__}"]

        # Input topics
        if hasattr(self, "in_topics") and self.in_topics:
            lines.append("Input topics:")
            for t in self.in_topics:
                msg_name = (
                    t.msg_type.__name__
                    if hasattr(t.msg_type, "__name__")
                    else t.msg_type
                )
                lines.append(f"  - {t.name} ({msg_name})")
        else:
            lines.append("Input topics: none")

        # Output topics
        if hasattr(self, "out_topics") and self.out_topics:
            lines.append("Output topics:")
            for t in self.out_topics:
                msg_name = (
                    t.msg_type.__name__
                    if hasattr(t.msg_type, "__name__")
                    else t.msg_type
                )
                lines.append(f"  - {t.name} ({msg_name})")
        else:
            lines.append("Output topics: none")

        # Configuration parameters
        lines.extend(self.config._summarize())
        return "\n".join(lines)

    def get_ros_entrypoints(self) -> Dict[str, Dict[str, Any]]:
        """Get the component ROS entry points (additional services and actions) as a dictionary.

        :return: Component ROS entry points: services and actions
        :rtype: Dict[str, Dict[str, Any]]
        """
        return {"services": {}, "actions": {}}

    def set_input(self, **_) -> bool:
        """Method to be implemented in child packages

        :return: If input is successfully updates
        :rtype: bool
        """
        return False

    def set_output(self, **_) -> bool:
        """Method to be implemented in child packages

        :return: If output is successfully updates
        :rtype: bool
        """
        return False

    # Managing Inputs/Outputs
    def _add_ros_subscriber(self, callback: GenericCallback):
        """Creates a subscriber to be attached to an input message.

        :param msg:
        :type msg: Input
        :param callback:
        :type callback: GenericCallback
        """
        name = callback.input_topic.name
        # Use the plugins topics for an input bound to it
        topic = self._plugin_ros_inputs.get(
            name, name
        )  # for topics coming from plugins
        _subscriber = self.create_subscription(
            msg_type=callback.input_topic.ros_msg_type,
            topic=topic,
            qos_profile=callback.input_topic.qos_profile.to_ros(),
            callback=callback.callback,
            callback_group=self.callback_group,
        )
        self.get_logger().debug(
            f"Started subscriber to topic: {topic} of type "
            f"{callback.input_topic.msg_type}"
            + (f" for input '{name}'" if topic != name else "")
        )
        return _subscriber

    def _add_ros_publisher(self, publisher: Publisher) -> ROSPublisher:
        """
        Sets the publisher attribute of a component for a given Topic
        """
        qos_profile = publisher.output_topic.qos_profile.to_ros()
        name = publisher.output_topic.name
        # Use the plugin's topic for an output bound to it
        topic = self._plugin_ros_outputs.get(name, name)
        return self.create_publisher(
            publisher.output_topic.ros_msg_type,
            topic,
            qos_profile,
        )

    def _pre_post_processor_closure(self, func: Callable) -> Callable:
        """Wrapper for external pre and post processors
        Ensures that external functions get passed only one argument
        """

        @wraps(func)
        def _wrapper(*, output, **_):
            """_wrapper"""
            return func(output)

        _wrapper.__name__ = func.__name__
        return _wrapper

    def attach_custom_callback(self, input_topic: Topic, func: Callable) -> None:
        """
        Method to attach custom method to subscriber callbacks
        """
        if not callable(func):
            raise TypeError(f"A custom callback must be a Callable, got {type(func)}")
        if callback := self.callbacks.get(input_topic.name):
            if not callback:
                raise TypeError("Specified input topic does not exist")
            callback.on_callback_execute(func)

    def add_callback_postprocessor(self, input_topic: Topic, func: Callable) -> None:
        """Adds a callable as a post processor for topic callback.
        :param input_topic:
        :type input_topic: Topic
        :param callable:
        :type func: Callable
        """
        if not callable(func):
            raise TypeError(
                "A postprocessor must be a Callable with input and output types the same as the topic."
            )
        if callback := self.callbacks.get(input_topic.name):
            if not callback:
                raise TypeError("Specified input topic does not exist")

            if self._external_processors.get(input_topic.name):
                self._external_processors[input_topic.name][0].append(
                    self._pre_post_processor_closure(func)
                )
            else:
                self._external_processors[input_topic.name] = (
                    [self._pre_post_processor_closure(func)],
                    ExternalProcessorType.MSG_POST_PROCESSOR,
                )

    def add_publisher_preprocessor(self, output_topic: Topic, func: Callable) -> None:
        """Adds a callable as a pre processor for topic publisher.
        :param output_topic:
        :type output_topic: Topic
        :param callable:
        :type func: Callable
        """
        if not callable(func):
            raise TypeError(
                "A preprocessor must be a Callable with input and output types the same as the topic."
            )
        if self.publishers_dict:
            if publisher := self.publishers_dict.get(output_topic.name):
                if not publisher:
                    raise TypeError("Specified output topic does not exist")
            if self._external_processors.get(output_topic.name):
                self._external_processors[output_topic.name][0].append(
                    self._pre_post_processor_closure(func)
                )
            else:
                self._external_processors[output_topic.name] = (
                    [self._pre_post_processor_closure(func)],
                    ExternalProcessorType.MSG_PRE_PROCESSOR,
                )
        else:
            raise TypeError(
                "The component does not have any output topics specified. Add output topics with Component.outputs method"
            )

    # TRANSITIONS
    def activate(self):
        """
        Create required subscriptions, publications, timers, ... etc. to activate the node
        """
        # Adapt the component's topics to whichever plugins are attached.
        # NOTE: Plugin adaptation MUST run before init_variables(), as it replaces
        # entries in `self.callbacks` with new objects and destroys the old
        # subscribers, so a component that caches callback references during
        # init_variables() would be
        # left holding orphans
        if self._plugins:
            self._use_robot_plugin()
        else:
            self._warn_orphaned_plugin_topics()

        # Init any global node variables
        self.init_variables()

        self.create_all_subscribers()

        self.create_all_publishers()

        # Setup node services: servers and clients
        self.create_all_services()

        self.create_all_service_clients()

        # Setup node actions: servers and clients
        self.create_all_action_servers()

        self.create_all_action_clients()

        self._turn_on_fallbacks_subscribers()

        # Setup node timers
        self.create_all_timers()

        # Restart any TF lookups paused by a previous deactivation
        self._resume_tf_listeners()

    def deactivate(self):
        """
        Destroy all declared subscriptions, publications, timers, ... etc. to deactivate the node
        """
        self.destroy_all_timers()

        self.destroy_all_action_servers()

        self.destroy_all_services()

        self.destroy_all_action_clients()

        self.destroy_all_service_clients()

        self.destroy_all_subscribers()

        self.destroy_all_publishers()

        # Stop TF lookups too: destroy_all_timers only owns the execution timer
        self._pause_tf_listeners()

        # Removing _exec_started to allow a clean reactivation of the component at runtime
        if hasattr(self, "_exec_started"):
            del self._exec_started

    def configure(self, config_file: Optional[str] = None):
        """
        Configure component from configuration file

        :param config_file: Path to file with configuration (yaml, json or toml), defaults to None
        :type config_file: str
        """
        config_file = config_file or self._config_file
        if config_file:
            self.config_from_file(config_file)

    # CREATION AND DESTRUCTION METHODS
    def init_variables(self):
        """
        Set up node variables
        """
        pass

    def create_all_subscribers(self):
        """
        Creates all node subscribers from component inputs
        """
        self.get_logger().info("STARTING ALL SUBSCRIBERS")
        # Create subscribers
        for topic_name, callback in self.callbacks.items():
            # Frame handling applies to plugin-fed non-ROS inputs too
            self._attach_transform_provider(topic_name, callback)
            # Inputs bound to a non-ROS robot plugin transport are fed through
            # the feedback bus, not a ROS subscription
            if topic_name in self._external_topics:
                continue
            callback.set_node_name(self.node_name)
            callback.set_subscriber(self._add_ros_subscriber(callback))

    def create_all_publishers(self):
        """
        Creates all node publishers from component outputs
        """
        self.get_logger().info("STARTING ALL PUBLISHERS")
        # Create status publisher
        self.health_status_publisher: ROSPublisher = self.create_publisher(
            msg_type=self.__health_status_topic.ros_msg_type,
            topic=self.__health_status_topic.name,
            qos_profile=1,
        )
        # Create publisher and attach it to output publisher object
        for topic_name, publisher in self.publishers_dict.items():
            # Outputs bound to a non-ROS robot plugin transport route through a
            # command adapter, not a ROS publisher
            if topic_name in self._external_topics:
                continue
            if isinstance(publisher, Publisher):
                publisher.set_node_name(self.node_name)
                # Set ROS publisher for each output publisher
                publisher.set_publisher(
                    self._add_ros_publisher(publisher), clock=self.get_clock()
                )

    def create_all_timers(self):
        """
        Creates all node timers
        """
        # If component is not used as a server start the main execution timer
        self.get_logger().info("CREATING MAIN TIMER")
        self._execution_timer = self.create_timer(
            timer_period_sec=1 / self.config.loop_rate,
            callback=self._main,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

    def create_all_action_servers(self):
        """
        Action servers creation
        """
        if self.run_type != ComponentRunType.ACTION_SERVER:
            return
        if not self.action_type:
            raise TypeError(
                f"Cannot start component '{self.node_name}' as an ActionServer without specifying 'action_type'"
            )
        action_name = self.main_action_name
        # callback group to avoid parallel execution of action loops
        action_callback_group = MutuallyExclusiveCallbackGroup()
        self.action_server = ActionServer(
            node=self,
            action_type=self.action_type,
            action_name=action_name,
            execute_callback=self._main_action_execute_callback,
            goal_callback=self._main_action_goal_callback,
            handle_accepted_callback=self._main_action_handle_accepted_callback,
            cancel_callback=self._main_action_cancel_callback,
            callback_group=action_callback_group,
        )
        # Cancels the ongoing goal for callers that do not hold its handle,
        # through the action's own cancel service
        self._main_action_cancel_client = self.create_client(
            CancelGoal, f"{action_name}/_action/cancel_goal"
        )
        self._main_action_cancel_srv = self.create_service(
            Trigger,
            f"{self.get_name()}/cancel_main_action",
            self._cancel_main_action_srv_callback,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        # Publish the accepted goals for the recording
        if self.config._recorded:
            self._main_goals_publisher = self.create_publisher(
                self.action_type.Impl.SendGoalService.Request,
                GOAL_TOPIC.format(action_name),
                10,
            )

    def create_all_action_clients(self):
        """
        Creates all node action clients
        """
        pass

    def create_all_services(self):
        """
        Services creation
        """
        if (
            not hasattr(self, "_maintain_default_services")
            or not self._maintain_default_services
        ):
            # Default services were not maintained during a restart or never created
            self._create_default_services()
        if hasattr(self, "_maintain_default_services"):
            # Reset the flag
            self._maintain_default_services = False

        if self.run_type != ComponentRunType.SERVER:
            return
        if not self.service_type:
            raise TypeError(
                f"Cannot start component '{self.node_name}' as a Server without specifying 'service_type'"
            )
        srv_name = self.main_srv_name
        if not srv_name:
            raise TypeError(
                f"Cannot start component '{self.node_name}' as a Server without specifying 'service_type'"
            )
        self.server = self.create_service(
            self.service_type,
            srv_name,
            self.main_service_callback,
        )

    def create_all_service_clients(self):
        """
        Creates all node service clients
        """
        pass

    def destroy_all_timers(self):
        """
        Destroys all node timers
        """
        if hasattr(self, "_execution_timer"):
            self.get_logger().info("DESTROYING MAIN TIMER")
            # Cancelled before it is destroyed
            self._execution_timer.cancel()
            self.destroy_timer(self._execution_timer)
            del self._execution_timer

    def destroy_all_subscribers(self):
        """
        Destroys all node subscribers
        """
        self.get_logger().info("DESTROYING ALL SUBSCRIBERS")
        for listener in self.__event_listeners:
            self.destroy_subscription(listener)
        for listener in self.__fallbacks_listeners:
            self.destroy_subscription(listener)
        # Release robot plugin feedback-bus subscriptions and forget the
        # plugin-bound topics so they are not skipped on reactivation
        for handle in self._robot_plugin_bus_handles:
            handle.unsubscribe()
        self._robot_plugin_bus_handles.clear()
        self._external_topics.clear()
        # Destroy all input subscribers
        for callback in self.callbacks.values():
            if callback._subscriber:
                self.destroy_subscription(callback._subscriber)
                callback._subscriber = None

    def destroy_all_publishers(self):
        """
        Destroys all node publishers
        """
        self.get_logger().info("DESTROYING ALL PUBLISHERS")
        # Destroy health status publisher
        if self.health_status_publisher:
            self.destroy_publisher(self.health_status_publisher)
            self.health_status_publisher = None

        for publisher in self.publishers_dict.values():
            if publisher._publisher:
                self.destroy_publisher(publisher._publisher)
                publisher._publisher = None

    def destroy_all_services(self):
        """
        Destroys all node services
        """
        # Destroy node main Server if runtype is server
        if self.run_type == ComponentRunType.SERVER and hasattr(self, "server"):
            self.destroy_service(self.server)
        if (
            hasattr(self, "_maintain_default_services")
            and self._maintain_default_services
        ):
            # Do not destroy default services
            return

        for srv in self._default_services:
            self.destroy_service(srv)

    def destroy_all_action_servers(self):
        """
        Destroys all action servers
        """
        # Destroy node main Server if runtype is action server
        if self.run_type == ComponentRunType.ACTION_SERVER and hasattr(
            self, "action_server"
        ):
            self.action_server.destroy()
            self.destroy_service(self._main_action_cancel_srv)
            self.destroy_client(self._main_action_cancel_client)
            # Destroy goal publisher if action server was recorded
            if self._main_goals_publisher is not None:
                self.destroy_publisher(self._main_goals_publisher)
                self._main_goals_publisher = None

    def destroy_all_action_clients(self):
        """
        Destroys all action clients
        """
        pass

    def destroy_all_service_clients(self):
        """destroy_all_service_clients."""
        pass

    def destroy_node(self):
        """Destroy the node, with the action servers and clients rclpy leaves.

        Left alive, the main action server kept serving its action by name
        after the launch ended, and a client looking for it later could send
        its goal there, where nothing answers.

        NOTE: rclpy leaves the lifecycle state machine too, and with it the
        node's name and its lifecycle services in the graph, which is still
        enough for a component started later under the same name to be taken
        for up before it is. It is not destroyed here: rclpy reads the state
        machine without checking that it still exists, so a thread reading it
        afterwards would crash the process instead of raising
        """
        destroy_action_entities(self)
        self._destroy_external_processors()
        super().destroy_node()

    def config_from_file(self, config_file: str):
        """
        Configure component from file

        :param config_file: Path to configuration file (yaml, json or toml)
        :type config_file: str
        """
        self.config.from_file(
            config_file, nested_root_name=self.node_name, get_common=True
        )

    def create_tf_listener(self, tf_config: TFListenerConfig) -> TFListener:
        """
        Creates a new transform listener to lookup a transform with given config and return the transform lookup handler

        :param tf_config: Transform listener config
        :type tf_config: TFListenerConfig

        :return: Transform lookup handler object
        :rtype: TransformListener
        """
        tf_handler = TFListener(tf_config=tf_config, node_name=self.node_name)
        transform_listener = TransformListener(buffer=tf_handler.tf_buffer, node=self)
        tf_handler.set_listener(transform_listener)
        transform_timer = self.create_timer(
            1 / tf_config.lookup_rate,
            tf_handler.timer_callback,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )  # timer to lookup the transform with given rate
        tf_handler.timer = transform_timer
        return tf_handler

    # TRANSFORMS
    @property
    def tf_buffer(self) -> Buffer:
        """The node's shared TF buffer, created on first use.

        All frame pairs the component looks up share this buffer, so the node
        subscribes to `/tf` and `/tf_static` exactly once however many sensors
        it tracks.

        :return: Shared TF buffer
        :rtype: Buffer
        """
        if self._tf_buffer is None:
            self._tf_buffer = Buffer()
            self._tf_transform_listener = TransformListener(
                buffer=self._tf_buffer, node=self
            )
        return self._tf_buffer

    def get_transform_listener(
        self, source_frame: str, goal_frame: str, static_tf: bool = False
    ) -> TFListener:
        """Get (or create) a listener polling the transform between two frames.

        Listeners are cached per frame pair, so asking repeatedly - for
        instance once per incoming message - is cheap.

        :param source_frame: Frame the data is currently expressed in
        :type source_frame: str
        :param goal_frame: Frame the data should be expressed in
        :type goal_frame: str
        :param static_tf: Whether the transform is fixed, in which case polling
            stops once it has been acquired
        :type static_tf: bool

        :return: Transform lookup handler for the pair. A listener whose source
            and goal are the same frame is already resolved to the identity and
            runs no lookup at all
        :rtype: TFListener
        """
        key = (source_frame, goal_frame)
        if listener := self._tf_listeners.get(key):
            return listener

        tf_config = TFListenerConfig(
            source_frame=source_frame, goal_frame=goal_frame, static_tf=static_tf
        )
        listener = TFListener(
            tf_config=tf_config, node_name=self.node_name, buffer=self.tf_buffer
        )
        # Same source and goal resolves to the identity without any lookup, so
        # it needs no polling timer
        if not listener.is_identity:
            listener.timer = self.create_timer(
                1 / tf_config.lookup_rate,
                listener.timer_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
            )
        self._tf_listeners[key] = listener
        return listener

    def _pause_tf_listeners(self) -> None:
        """Stop the TF lookup timers while the component is inactive.

        The buffer and the listeners themselves are kept, so a transform that
        was already resolved survives a deactivate/activate cycle instead of
        having to be looked up again.
        """
        for listener in self._tf_listeners.values():
            if listener.timer is not None:
                listener.timer.cancel()

    def _resume_tf_listeners(self) -> None:
        """Restart the TF lookup timers paused by deactivation.

        A static transform that has already been acquired stays cancelled: it
        stopped its own timer on purpose and there is nothing left to look up.
        """
        for listener in self._tf_listeners.values():
            if listener.timer is None:
                continue
            if listener.config.static_tf and listener.got_transform:
                continue
            listener.timer.reset()

    def get_transform(
        self, source_frame: str, goal_frame: str, static_tf: bool = False
    ) -> Optional[TransformStamped]:
        """Get the transform between two frames, if it has been resolved yet.

        :param source_frame: Frame the data is currently expressed in
        :type source_frame: str
        :param goal_frame: Frame the data should be expressed in
        :type goal_frame: str
        :param static_tf: Whether the transform is fixed
        :type static_tf: bool

        :return: The transform, or None while it is still unavailable
        :rtype: Optional[TransformStamped]
        """
        if not source_frame or not goal_frame or source_frame == goal_frame:
            return None
        return self.get_transform_listener(
            source_frame, goal_frame, static_tf
        ).transform

    def log_once(self, key: str, message: str, level: str = "warning") -> None:
        """Log a lasting condition the first time it is seen under `key`.

        Use instead of rclpy's `once=True` which mutes by call site

        :param key: Name of the condition, unique within the component
        :type key: str
        :param message: What to log the first time the condition is seen
        :type message: str
        :param level: Logger method to use: 'debug', 'info', 'warning',
            'error' or 'fatal'
        :type level: str
        """
        if key in self._logged_once:
            return
        self._logged_once.add(key)
        getattr(self.get_logger(), level)(message)

    def transform_input_to(
        self, topic_name: str, goal_frame: str, static_tf: bool = False
    ) -> None:
        """Ask for an input's data expressed in a given frame.

        The source frame is taken from each message's `header.frame_id`, so no
        sensor frame has to be configured anywhere: the component states which
        frame its algorithm needs, and the data is transformed on arrival.

        Call this from `init_variables`, before subscribers are created.

        :param topic_name: Name of the component input topic
        :type topic_name: str
        :param goal_frame: Frame the data should be expressed in, usually one
            of the component's `config.frames`
        :type goal_frame: str
        :param static_tf: Whether the sensor is rigidly mounted, in which case
            the transform is looked up once instead of continuously. Leave
            False for anything on a moving mount, such as a pan-tilt camera.
        :type static_tf: bool
        """
        self._input_frame_targets[topic_name] = (goal_frame, static_tf)

    def _attach_transform_provider(self, topic_name: str, callback) -> None:
        """Wire a callback up to resolve its own transform on every message.

        The transform cannot be resolved ahead of time because the source frame
        is only known once a message arrives, so the callback is handed a
        resolver instead of a fixed transform.
        """
        target = self._input_frame_targets.get(topic_name)
        if target is None:
            return
        goal_frame, static_tf = target

        def _provider(cb) -> Optional[TransformStamped]:
            if not cb.frame_id:
                return None
            return self.get_transform(cb.frame_id, goal_frame, static_tf=static_tf)

        callback.set_transform_provider(_provider)

    def create_client(self, *args, **kwargs) -> Client:
        """
        Overwrites the Node create client method to add to the clients list

        :return: ROS service client
        :rtype: rclpy.client.Client
        """
        _new_client = super().create_client(*args, **kwargs)
        if hasattr(self, "clients_list"):
            self.clients_list.append(_new_client)
        return _new_client

    # EVENT MANAGEMENT
    def _turn_on_events_management(self) -> None:
        """
        Turn on event by starting a listener to the event topic

        :param event: Event to be activated
        :type event: Event
        :param qos_profile: Subscriber QoS Profile, defaults to 1
        :type qos_profile: Union[QoSProfile, int], optional
        """
        if not self.__events or not self.__actions:
            return

        # Blackboard to store latest messages for all topics required for all event:
        # {'topic_1_name': RosMsg, 'topic_2_name': ROSMsg, ... }
        self._events_topics_blackboard: Dict[str, EventBlackboardEntry] = {}

        # Identify all unique topics required across ALL events
        unique_topics = {}
        self.__events_per_topic: Dict[str, List[Event]] = {}
        for event in self.__events:
            required_topics = event.get_involved_topics()
            # Ensure topic is not already there, then add to unique topics
            for topic in required_topics:
                if topic.name not in unique_topics:
                    unique_topics[topic.name] = topic
                # update to keep a record of the events to check for each topic
                if topic.name not in self.__events_per_topic:
                    self.__events_per_topic[topic.name] = [event]
                else:
                    self.__events_per_topic[topic.name].append(event)

        # Register the actions
        for event, actions in zip(self.__events, self.__actions):
            # Register action to event to get executed on trigger when calling event.check_condition
            event.register_actions(actions)

        # A monitored action watches its success condition as an event of its
        # own, registered on first dispatch rather than here so that this
        # component never subscribes to a success topic for an action that is
        # never triggered
        bind_monitored_actions(self.__actions, self)

        # Create ONE subscription per Topic
        self.__event_listeners = []
        for name, topic_obj in unique_topics.items():
            self.__create_event_listener(name, topic_obj)

    def __create_event_listener(self, name: str, topic_obj: Topic) -> None:
        """Create the single subscription backing all events on a topic"""
        # handle plugin fed topics (feedbacks)
        if name in self._external_topics or topic_obj.use_plugin:
            if self._subscribe_event_to_plugin_feedback(name, topic_obj):
                return
            # An input the plugin could not serve fell back to an ordinary ROS
            # subscription, and its events follow it there
            if name in self._external_topics or name not in self.callbacks:
                self.get_logger().error(f"Events on '{name}' will never trigger.")
                return
        listener = self.create_subscription(
            msg_type=topic_obj.ros_msg_type,
            topic=topic_obj.name,
            callback=partial(self.__event_topic_callback, name),
            qos_profile=topic_obj.qos_profile.to_ros(),
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.__event_listeners.append(listener)

    def add_runtime_event_listener(self, event: Event) -> None:
        """Start monitoring an event that was not known at activation.

        Unlike the events wired up in `_turn_on_events_management`, this is
        called while the component is already running, from a worker thread.
        Used by a monitored `Action` to begin watching its success condition on
        first dispatch. Subscriptions created here live until the component is
        deactivated, so repeat triggers and retries do not churn them.

        :param event: Event to start monitoring
        :type event: Event
        """
        with self._events_lock:
            for topic in event.get_involved_topics():
                if topic.name in self.__events_per_topic:
                    self.__events_per_topic[topic.name].append(event)
                    continue
                self.__events_per_topic[topic.name] = [event]
                self.__create_event_listener(topic.name, topic)

    def _subscribe_event_to_plugin_feedback(self, topic_name: str, topic_obj) -> bool:
        """Drive an event from the plugin feedback serving its topic.

        For a feedback the plugin carries on a ROS topic, the event subscribes
        to that topic. For one it serves over its own transport there is no ROS
        traffic to subscribe to, so the event is fed from the feedback bus
        instead. Either way messages arrive under the event's own topic name.

        :param topic_name: Name of the event topic
        :type topic_name: str
        :param topic_obj: The event's declared topic
        :type topic_obj: Topic
        :return: Whether the event was bound to a plugin feedback; the reason is
            logged when it was not
        :rtype: bool
        """
        from ..robot.plugin import AmbiguousPluginEntryError

        # Use whichever plugin the topic names (not just the robot plugin). So
        # sensor plugin topics are resolved
        plugin = self._plugin_for_topic(topic_obj)
        if plugin is None:
            self.get_logger().error(
                f"Events on '{topic_name}' are not bound to a plugin: no attached "
                f"plugin serves it (use_plugin={topic_obj.use_plugin!r})."
            )
            return False
        try:
            feedback = plugin.resolve_feedback(topic_name, topic_obj.msg_type.__name__)
        except (TypeError, AmbiguousPluginEntryError) as e:
            self.get_logger().error(
                f"Events on '{topic_name}' are not bound to a plugin: the topic "
                f"could not be bound to plugin '{plugin.id}': {e}"
            )
            return False
        if feedback is None:
            self.get_logger().error(
                f"Events on '{topic_name}' are not bound to a plugin: plugin "
                f"'{plugin.id}' has no matching feedback."
            )
            return False
        # NOTE: The plugin may decode to a different message type than the recipe
        # declared. Event conditions read attributes off the declared type, so
        # a mismatched stream would misfire rather than simply not fire.
        if feedback.msg_type is not topic_obj.msg_type:
            self.get_logger().error(
                f"Events on '{topic_name}' are not bound to a plugin: the plugin "
                f"publishes '{feedback.msg_type.__name__}' but the event expects "
                f"'{topic_obj.msg_type.__name__}'."
            )
            return False
        if feedback.is_ros_topic:
            # Subscribe where the plugin publishes, filed under the event's name
            ros_topic = feedback.as_topic()
            listener = self.create_subscription(
                msg_type=ros_topic.ros_msg_type,
                topic=ros_topic.name,
                callback=partial(self.__event_topic_callback, topic_name),
                qos_profile=ros_topic.qos_profile.to_ros(),
                callback_group=MutuallyExclusiveCallbackGroup(),
            )
            self.__event_listeners.append(listener)
            self.get_logger().info(
                f"Events on '{topic_name}' bound to plugin feedback "
                f"'{feedback.key}' via ROS topic '{ros_topic.name}'"
            )
            return True
        # The event handler is the bus subscriber and decoded messages land in
        # __event_topic_callback exactly as they would from a ROS subscription
        handle = plugin.subscribe_feedback(
            feedback=feedback,
            on_ros_msg=partial(self.__event_topic_callback, topic_name),
        )
        self._robot_plugin_bus_handles.append(handle)
        self.get_logger().info(
            f"Events on '{topic_name}' bound to robot plugin feedback '{feedback.key}'"
        )
        return True

    def _turn_on_fallbacks_subscribers(self):
        # Create ONE subscription per Topic
        self.__fallbacks_listeners = []
        for topic_obj in self.__fallbacks.required_topics:
            listener = self.create_subscription(
                msg_type=topic_obj.ros_msg_type,
                topic=topic_obj.name,
                callback=partial(self.__fallback_topic_callback, topic_obj.name),
                qos_profile=topic_obj.qos_profile.to_ros(),
                callback_group=MutuallyExclusiveCallbackGroup(),
            )
            self.__fallbacks_listeners.append(listener)
            self._fallbacks_topics_timeout[topic_obj.name] = topic_obj.data_timeout

    def __fallback_topic_callback(self, topic_name: str, msg: Any):
        """
        Updates Cache of all required fallbacks topics
        """
        # Update Fallbacks Blackboard with stamped entry
        self._fallbacks_topics_blackboard[topic_name] = EventBlackboardEntry(
            msg=msg, timestamp=time.time()
        )

    def __event_topic_callback(self, topic_name: str, msg: Any):
        """
        Central Handler:
        1. Updates Cache of all required events topics
        2. Re-evaluates all events that depend on this topic
        """
        # Guarded so that a monitored Action registering its success event from a
        # worker thread cannot mutate the index while it is iterated here, nor
        # the blackboard while it is lazily cleaned below.
        # NOTE: the lock covers reading the blackboard, not evaluating the
        # conditions read from it: held across evaluation, one slow condition
        # stalled every other topic this component watches. Each event
        # serializes its own evaluation
        to_evaluate = []
        with self._events_lock:
            # Update Blackboard with stamped entry
            self._events_topics_blackboard[topic_name] = EventBlackboardEntry(
                msg=msg, timestamp=time.time()
            )

            # READ & CLEAN: Identify events dependent on this topic
            relevant_events = self.__events_per_topic.get(topic_name, [])

            for event in relevant_events:
                # Instead of passing the raw blackboard
                # we perform a lazy cleanup right here for the topics THIS event needs.

                clean_cache_subset = {}
                for topic in event.get_involved_topics():
                    # This call performs the check and DELETES expired data if necessary
                    valid_entry = EventBlackboardEntry.get(
                        self._events_topics_blackboard,
                        topic.name,
                        topic.data_timeout,
                        event.get_last_processed_id(topic.name),
                    )
                    if valid_entry:
                        clean_cache_subset[topic.name] = valid_entry
                to_evaluate.append((event, clean_cache_subset))

        # Pass each event the clean subset it was given, outside the lock
        for event, clean_cache_subset in to_evaluate:
            event.check_condition(clean_cache_subset)

    def _add_event_action_pair(self, event: Event, action: Union[Action, List[Action]]):
        """Add an event/action pair.
        This method is supposed to be used by child components if required
        """
        action_set = action if isinstance(action, List) else [action]
        if self.__events and self.__actions:
            self.__events.append(event)
            self.__actions.append(action_set)
        else:
            self.__events = [event]
            self.__actions = [action_set]

    def got_all_inputs(
        self,
        inputs_to_check: Optional[List[str]] = None,
        inputs_to_exclude: Optional[List[str]] = None,
    ) -> bool:
        """
        Check if all input topics are being published

        :param inputs_to_check: List of input keys to check, defaults to None
        :type inputs_to_check: list[str] | None, optional

        :param inputs_to_exclude: List of input keys to exclude from check, defaults to None
        :type inputs_to_exclude: list[str] | None, optional

        :return: If all inputs are published
        :rtype: bool
        """

        if inputs_to_exclude:
            # If a non valid key is provided raise an error
            if not all(item in self.callbacks.keys() for item in inputs_to_exclude):
                raise ValueError(
                    f"Checking inputs is trying to exclude a non existing topic key(s): {inputs_to_exclude}. Available keys: {self.callbacks.keys()}"
                )
            inputs_dict_to_check = self.__exclude_keys_from_dict(
                self.callbacks, inputs_to_exclude
            )

        elif inputs_to_check:
            # If a non valid key is provided raise an error
            if not all(item in self.callbacks.keys() for item in inputs_to_check):
                raise ValueError(
                    f"Checking inputs is trying to restrict check to non existing topic key(s): {inputs_to_check}. Available keys: {self.callbacks.keys()}"
                )
            inputs_dict_to_check = self.__restrict_keys_from_dict(
                self.callbacks, inputs_to_check
            )

        else:
            inputs_dict_to_check = self.callbacks

        # Check if all callbacks of the selected topics got input messages
        for callback in inputs_dict_to_check.values():
            if not callback.got_msg:
                return False
        return True

    def get_missing_inputs(self) -> List[str]:
        """
        Get a list of input topic names not being published

        :return: List of unpublished topics
        :rtype: list[str]
        """
        unpublished_topics = []
        for callback in self.callbacks.values():
            if callback._subscriber and not callback.got_msg:
                unpublished_topics.append(callback.input_topic.name)
        return unpublished_topics

    def __exclude_keys_from_dict(self, input_dict: Dict, key_list: List) -> Dict:
        """Return input_dict without excluded keys

        :param input_dict: Input dictionary
        :type input_dict: Dict
        :param key_list: Keys to exclude
        :type key_list: List
        :return: Output dictionary
        :rtype: Dict
        """
        return {key: value for key, value in input_dict.items() if key not in key_list}

    def __restrict_keys_from_dict(self, input_dict: Dict, key_list: List) -> Dict:
        """Return input_dict with only restricted keys

        :param input_dict: Input dictionary
        :type input_dict: Dict
        :param key_list: Keys to restrict
        :type key_list: List
        :return: Output dictionary
        :rtype: Dict
        """
        return {key: value for key, value in input_dict.items() if key in key_list}

    @property
    def run_type(self) -> ComponentRunType:
        """
        Component run type: Timed, ActionServer or Server

        :return: Timed, ActionServer or Server
        :rtype: str
        """
        return self.config._run_type

    @run_type.setter
    def run_type(self, value: ComponentRunType):
        self.config._run_type = value

    @property
    def fallback_rate(self) -> float:
        """
        Component fallback rate: Rate in which the component checks for fallbacks and executes a fallback actions if a failure is detected

        :return: Fallback rate (Hz)
        :rtype: float
        """
        return self.config.fallback_rate

    @fallback_rate.setter
    def fallback_rate(self, value: float):
        self.config.fallback_rate = value

    @property
    def loop_rate(self) -> float:
        """
        Component loop rate: Rate in which the component executes its main (_execution_step)

        :return: Loop rate (Hz)
        :rtype: float
        """
        return self.config.loop_rate

    @loop_rate.setter
    def loop_rate(self, value: float):
        self.config.loop_rate = value

    def get_events_actions(self) -> Dict[Event, List[Action]]:
        """Get all Events/Actions registered to the component

        :return: Dictionary of monitored Events and associated Actions
        :rtype: Dict[str, List[Action]]
        """
        if not self.__events or not self.__actions:
            return {}
        return dict(zip(self.__events, self.__actions))

    def clear_events_actions(self) -> None:
        """Clear all Events/Actions registered to the component

        :return: Dictionary of monitored Events and associated Actions
        :rtype: Dict[str, List[Action]]
        """
        self.__events = []
        self.__actions = []

    @property
    def _events_actions(self) -> Dict[str, List[Action]]:
        """Getter of component Events Names/Actions

        :return: Dictionary of monitored Events and associated Actions
        :rtype: Dict[str, List[Action]]
        """
        if not self.__events or not self.__actions:
            return {}
        return {
            event.id: action for event, action in zip(self.__events, self.__actions)
        }

    @_events_actions.setter
    def _events_actions(
        self, events_actions_dict: Dict[str, Union[Action, List[Action]]]
    ):
        """Setter of component Events/Actions

        :param events_actions_dict: Dictionary of Events and associated Actions
        :type events_actions_dict: Dict[Event, List[Action]]
        :raises ValueError: If a given Action does not correspond to a valid component method
        """
        # Initialize only if one of events/actions is None
        if not self.__events or not self.__actions:
            self.__events = []
            self.__actions = []
        for event_serialized, actions in events_actions_dict.items():
            action_set = actions if isinstance(actions, list) else [actions]
            event = Event.from_json(event_serialized)
            for action in action_set:
                if not hasattr(self, action.action_name):
                    raise ValueError(
                        f"Component '{self.node_name}' does not support action '{action.action_name}'"
                    )
                event.verify_required_action_topics(action)
            self.__events.append(event)
            self.__actions.append(action_set)

    # SERIALIZATION AND DESERIALIZATION
    @property
    def launch_cmd_args(self) -> List[str]:
        """
        List of command line arguments

        :return: ROS launch command line arguments
        :rtype: List[str]
        """
        return self._cmd_line_kwargs_list

    @launch_cmd_args.setter
    def launch_cmd_args(self, values: List):
        """launch_cmd_args.

        :param values:
        :type values: List
        """
        try:
            for i, val in enumerate(values):
                if val.startswith("--"):
                    if val not in self._cmd_line_kwargs_list:
                        # Add new value to the list
                        self._cmd_line_kwargs_list.append(val)
                        self._cmd_line_kwargs_list.append(str(values[i + 1]))
                    else:
                        # Update an existing value
                        idx = self._cmd_line_kwargs_list.index(val)
                        self._cmd_line_kwargs_list[idx + 1] = str(values[i + 1])
        except IndexError as e:
            raise IndexError("Launch commands require more arguments to update") from e

    def _update_cmd_args_list(self):
        """
        Update launch command arguments
        """
        self.launch_cmd_args = [
            "--component_type",
            self.__class__.__name__,
            "--config_type",
            self.config.__class__.__name__,
            "--config",
            self._config_json,
            "--node_name",
            self.node_name,
            "--inputs",
            self._inputs_json,
            "--outputs",
            self._outputs_json,
            "--algorithms_config",
            self._algorithms_json,
        ]

        if self._config_file:
            self.launch_cmd_args = ["--config_file", self._config_file]

        if self.__events:
            self.launch_cmd_args = ["--events", self._events_json]

        if self.__actions:
            self.launch_cmd_args = ["--actions", self._actions_json]

        if self.__fallbacks:
            self.launch_cmd_args = ["--fallbacks", self._fallbacks_json]

        if self._external_processors:
            self.launch_cmd_args = [
                "--external_processors",
                self._external_processors_json,
            ]

        if self._plugins:
            self.launch_cmd_args = ["--plugins", self._plugins_json]

    @property
    def _plugins_json(self) -> str:
        """Getter of the serialized plugin specs + shared feedback-bus endpoint.

        Each component subprocess rebuilds CLIENT plugins from these
        specs and connects to the HOST feedback bus at ``bus_endpoint``. The
        specs carry each plugin's id, so the channels a subprocess subscribes
        to are the ones the hosts publish on.

        :return: JSON ``{"plugins": [<spec>, ...], "bus_endpoint": <name>}``
        :rtype: str
        """
        if not self._plugins:
            return "{}"
        # Every plugin shares one bus, so the first one carrying it answers for
        # all of them
        endpoint = None
        for plugin in self._plugins.values():
            if plugin.bus is not None:
                endpoint = plugin.bus.endpoint
                break
        return json.dumps({
            "plugins": [plugin.to_spec() for plugin in self._plugins.values()],
            "bus_endpoint": endpoint,
        })

    @_plugins_json.setter
    def _plugins_json(self, value: Union[str, bytes]):
        """Setter that rebuilds CLIENT plugins from serialized specs.

        :param value: JSON produced by the :attr:`_plugins_json` getter
        :type value: Union[str, bytes]
        """
        from ..robot.plugin import Plugin

        data = json.loads(value)
        self._plugins = {}
        if not data:
            return
        endpoint = data.get("bus_endpoint")
        for spec in data.get("plugins", []):
            self.add_plugin(Plugin.from_spec(spec, bus_endpoint=endpoint))

    @property
    def _events_json(self) -> Union[str, bytes]:
        """Getter of serialized component Events

        :return: Serialized Events List
        :rtype: Union[str, bytes]
        """
        if not self.__events:
            return "[]"
        return json.dumps([event.to_json() for event in self.__events])

    @_events_json.setter
    def _events_json(self, events_serialized: Union[str, bytes]):
        """Setter of component events from JSON serialized events

        :param events_serialized: Serialized Events List
        :type events_serialized: Union[str, bytes]
        """
        list_obj = json.loads(events_serialized)

        self.__events = []
        for event_serialized in list_obj:
            new_event = Event.from_json(event_serialized)
            self.__events.append(
                deepcopy(new_event)
            )  # deepcopy is needed to avoid copying the previous event

    @property
    def _actions_json(self) -> Union[str, bytes]:
        """Getter of serialized component Actions

        :return: Serialized Actions: {event_name: serialized_action}
        :rtype: Union[str, bytes]
        """
        actions_dict = {}
        for event_name, action_set in self._events_actions.items():
            actions_serialized = []
            for action in action_set:
                actions_serialized.append(action.dictionary)
            actions_dict[event_name] = actions_serialized
        return json.dumps(actions_dict)

    @_actions_json.setter
    def _actions_json(self, actions_serialized: Union[str, bytes]):
        """Setter of component events from JSON serialized actions

        :param actions_serialized: Serialized Actions List
        :type actions_serialized: Union[str, bytes]
        """
        self.__actions = []
        actions_dict: Dict = json.loads(actions_serialized)
        for action_list in actions_dict.values():
            reconstructed_action_list = []
            for action_dict in action_list:
                if not hasattr(self, action_dict["action_name"]):
                    raise AttributeError(
                        f"Component '{self.node_name}' does not contain requested Action method '{action_dict['action_name']}'"
                    )
                # reparse the method using the given action name
                method = getattr(self, action_dict["action_name"])
                # Monitoring policy keys restore with their defaults when
                # absent, so one class deserializes both plain and monitored
                reconstructed_action = Action.deserialize_action(
                    serialized_action_dict=action_dict,
                    deserialized_method=method,
                )
                reconstructed_action_list.append(reconstructed_action)
            self.__actions.append(reconstructed_action_list)

    @property
    def _fallbacks_json(self) -> Union[str, bytes, bytearray]:
        """Getter of serialized component Fallbacks

        :return: Serialized Fallbacks: {fallback_type: serialized_fallback}
        :rtype: Union[str, bytes]
        """
        return self.__fallbacks.json

    @_fallbacks_json.setter
    def _fallbacks_json(self, serialized_fallbacks: Union[str, bytes]):
        deserialized_fallbacks = json.loads(serialized_fallbacks)
        fallbacks_kwargs = {}
        for key, value in deserialized_fallbacks.items():
            # If a fallback was defined
            if (value is not None) and (
                fallback_serialized_actions_list := value.get("action_list", None)
            ):
                reconstructed_actions_list = []
                for fallback_serialized_action in fallback_serialized_actions_list:
                    if not hasattr(self, fallback_serialized_action["action_name"]):
                        raise AttributeError(
                            f"Component '{self.node_name}' does not contain requested Fallback Action method '{fallback_serialized_action['action_name']}'"
                        )
                    # reparse the method using the given action name
                    method = getattr(self, fallback_serialized_action["action_name"])
                    reconstructed_actions_list.append(
                        Action.deserialize_action(
                            serialized_action_dict=fallback_serialized_action,
                            deserialized_method=method,
                        )
                    )
                reconstructed_fallback = Fallback(
                    reconstructed_actions_list, value.get("max_retries", None)
                )
                fallbacks_kwargs[key] = reconstructed_fallback
        self.__fallbacks = ComponentFallbacks(**fallbacks_kwargs)

    def set_additional_types(self, value: str):
        """
        Additional types from serialized types (json)

        :param value: Serialized Additional Types
        :type value: str
        """
        serialized_types = json.loads(value)
        new_types = []
        for s_t in serialized_types:
            module_name, _, class_name = s_t.rpartition(".")
            if not module_name:
                continue
            module = importlib.import_module(module_name)
            new_type = getattr(module, class_name)
            if issubclass(new_type, SupportedType):
                new_types.append(new_type)
        self._additional_types.extend(new_types)
        # Topics look their type up in the supported types registry, which
        # importing a type's module does not always fill (e.g. when a package
        # registers its types in another module), so register them here
        add_additional_datatypes(new_types)

    @property
    def _inputs_json(self) -> Union[str, bytes, bytearray]:
        """
        Serialize component inputs to json

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray
        """
        if not hasattr(self, "in_topics"):
            return "[]"
        return json.dumps([topic.to_json() for topic in self.in_topics])

    @_inputs_json.setter
    def _inputs_json(self, value: Union[str, bytes, bytearray]):
        """
        Component inputs from serialized inputs (json)

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray

        :param value: Serialized inputs
        :type value: Union[str, bytes, bytearray]
        """
        topics = json.loads(value)
        inputs = []
        for t in topics:
            topic_dict = json.loads(t)
            topic_dict["qos_profile"] = QoSConfig(**topic_dict.get("qos_profile", {}))
            topic_dict["additional_types"] = (
                self._additional_types
            )  # Add any additional types
            inputs.append(Topic(**topic_dict))

        self.in_topics = self._reparse_inputs_callbacks(inputs)
        self.callbacks = {
            input.name: input.msg_type.callback(input, node_name=self.node_name)
            for input in self.in_topics
        }

    @property
    def _outputs_json(self) -> Union[str, bytes, bytearray]:
        """
        Serialize component inputs to json

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray
        """
        if not hasattr(self, "out_topics"):
            return "[]"
        return json.dumps([topic.to_json() for topic in self.out_topics])

    @_outputs_json.setter
    def _outputs_json(self, value: Union[str, bytes, bytearray]):
        """
        Component inputs from serialized inputs (json)

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray

        :param value: Serialized inputs
        :type value: Union[str, bytes, bytearray]
        """
        topics = json.loads(value)
        outputs = []
        for t in topics:
            topic_dict = json.loads(t)
            topic_dict["qos_profile"] = QoSConfig(**topic_dict.get("qos_profile", {}))
            topic_dict["additional_types"] = (
                self._additional_types
            )  # Add any additional types
            outputs.append(Topic(**topic_dict))
        self.out_topics = self._reparse_outputs_converts(outputs)
        self.publishers_dict = {
            output.name: Publisher(output, node_name=self.node_name)
            for output in self.out_topics
        }

    @property
    def _external_processors_json(self) -> Union[str, bytes]:
        """Getter of serialized external processors, with the socket of the
        launcher's external processor server that serves them

        :return: Serialized external processors definition
        :rtype: Union[str, bytes]
        """
        return json.dumps({
            "endpoint": self._external_processors_endpoint,
            "processors": {
                key: ([p.__name__ for p in processors], str(processor_type))  # type: ignore
                for key, (
                    processors,
                    processor_type,
                ) in self._external_processors.items()
            },
        })

    @_external_processors_json.setter
    def _external_processors_json(self, processors_serialized: Union[str, bytes]):
        """Setter of external processors from JSON serialized processors. Each
        processor is replaced by a client calling it in the launcher process

        :param processors_serialized: Serialized Processors Dict
        :type processors_serialized: Union[str, bytes]
        """
        loaded = json.loads(processors_serialized)
        endpoint = loaded["endpoint"]

        self._external_processors = {}

        for key, (func_names, proc_type_str) in loaded["processors"].items():
            clients = []
            for idx in range(len(func_names)):
                client = ExternalProcessorClient(
                    endpoint,
                    processor_id(self.node_name, key, idx),
                    timeout=self.config.external_processor_timeout,
                )
                try:
                    client.connect()
                except OSError as e:
                    raise RuntimeError(
                        f"Could not connect to the external processors at {endpoint}. The external processors have not been setup properly. Exiting .. "
                    ) from e
                clients.append(client)
            self._external_processors[key] = (
                clients,
                ExternalProcessorType(proc_type_str),
            )

    @property
    def _algorithms_json(self) -> Union[str, bytes, bytearray]:
        """
        Serialize component inputs to json

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray
        """
        return json.dumps(self._algorithms_config)

    @_algorithms_json.setter
    def _algorithms_json(self, value: Union[str, bytes, bytearray]):
        """
        Component inputs from serialized inputs (json)

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray

        :param value: Serialized inputs
        :type value: Union[str, bytes, bytearray]
        """
        self._algorithms_config = json.loads(value)

    @property
    def _config_json(self) -> Union[str, bytes, bytearray]:
        """
        Component config as a json string

        :return: Config json
        :rtype: str
        """
        return self.config.to_json()

    @_config_json.setter
    def _config_json(self, value: str):
        """
        Component config from json string

        :param value: Config json
        :type value: str
        """
        self.config.from_json(value)

    # TODO: Implement dunder methods for a more intuitive API with components

    # MAIN ACTION SERVER HELPER METHODS AND CALLBACKS
    def main_action_callback(self, goal_handle) -> Any:
        """
        Component main action server callback - used if component started with run_as_action_server=True

        :param goal_handle: Action goal handle
        :type goal_handle: action_type.Goal
        """
        if self.run_type == ComponentRunType.ACTION_SERVER:
            raise NotImplementedError

    def _main_action_goal_callback(self, _) -> GoalResponse:
        """
        Goal callback for the main component action server. A new goal is
        rejected while another one is ongoing: it has to finish or be canceled
        first (see the 'cancel_main_action' service)

        :param goal_request: Incoming goal request
        :type goal_request: Any action goal handler type
        :return: ACCEPT, or REJECT while a goal is ongoing
        :rtype: rclpy.action.GoalResponse
        """
        with self._main_goal_lock:
            ongoing = self._main_goal_handle is not None
        if ongoing:
            self.get_logger().warning(
                "Rejected goal request: another goal is ongoing, cancel it first"
            )
            return GoalResponse.REJECT
        self.get_logger().info("Received goal request")
        return GoalResponse.ACCEPT

    def _main_action_handle_accepted_callback(self, goal_handle):
        """
        Main component action server callback when handle is accepted
        """
        with self._main_goal_lock:
            self._main_goal_handle = goal_handle
            self.get_logger().info("Goal accepted")
            # Publish the goal with its id for the recording, when recorded
            if self._main_goals_publisher is not None:
                self._main_goals_publisher.publish(
                    self.action_type.Impl.SendGoalService.Request(
                        goal_id=goal_handle.goal_id, goal=goal_handle.request
                    )
                )
            self._main_goal_handle.execute()

    def _main_action_execute_callback(self, goal_handle):
        """Runs the main action callback. The goal stays ongoing until the
        callback returns, not only until it reaches a terminal state, so a new
        goal never runs alongside the cleanup of the previous one
        """
        # NOTE: rclpy 7.1.8 and 9 send an empty result as soon as a goal ends, before
        # the callback returns the real one. Ignore empty result so client gets
        # the real one.
        set_result = getattr(goal_handle, "_set_result", None)
        if set_result:
            goal_handle._set_result = lambda response: (
                None if response is None else set_result(response)
            )
        try:
            result = self.main_action_callback(goal_handle)
            # With no result at all, dont leave the client waiting
            return self.action_type.Result() if result is None else result
        finally:
            with self._main_goal_lock:
                self._main_goal_handle = None

    @component_action(
        description={
            "type": "function",
            "function": {
                "name": "cancel_main_goal",
                "description": (
                    "Stop the goal this component's action server is running, "
                    "succeeding when nothing is running"
                ),
                "parameters": {"type": "object", "properties": {}, "required": []},
            },
        }
    )
    def cancel_main_goal(self, **_) -> ActionReturnType:
        """Stop the goal the main action server is running, for a caller that
        does not hold its handle.

        An action rather than only a service, so stopping a component is
        reachable the way everything else about it is: from an event, a routine
        step, the runtime API, the UI and an LLM tool. The `cancel_main_action`
        service calls this too.

        :return: (success, message). What the caller asked for is that no goal
            is running, so finding none already running is a success. A
            component that has no action server at all is a different matter,
            and is reported as a failure
        :rtype: ActionReturnType
        """
        if self.run_type != ComponentRunType.ACTION_SERVER:
            return False, f"Component '{self.node_name}' has no action server"
        with self._main_goal_lock:
            goal_handle = self._main_goal_handle
        if goal_handle is None:
            return True, "No ongoing goal to cancel"
        if not goal_handle.is_active:
            # Cancelled or finished, but its callback has not returned, so the
            # goal is still the ongoing one and new goals are still rejected.
            # Answering "nothing to cancel" here, while the server refuses
            # goals there, is two answers read off one state
            return True, "The ongoing goal is already stopping"
        request = CancelGoal.Request()
        request.goal_info.goal_id = goal_handle.goal_id
        # Not waited on: the cancel is carried out by the action server itself
        self._main_action_cancel_client.call_async(request)
        return True, "Cancel requested for the ongoing goal"

    def _cancel_main_action_srv_callback(
        self, _, response: Trigger.Response
    ) -> Trigger.Response:
        """Serve `cancel_main_goal` over a plain Trigger service.

        The same operation with a second door on it: a `Trigger` is what a
        terminal or another node reaches for, without knowing this framework

        :param response: Whether a cancel was requested, and why not
        :type response: Trigger.Response
        :rtype: Trigger.Response
        """
        response.success, response.message = self.cancel_main_goal()
        return response

    def _main_action_cancel_callback(self, _) -> Optional[CancelResponse]:
        """Main component action server callback when handle is canceled

        :param goal_handle: _description_
        :type goal_handle: _type_
        :return: _description_
        :rtype: _type_
        """
        self.get_logger().warning("Received cancel request")
        try:
            return CancelResponse.ACCEPT
        except Exception as e:
            self.get_logger().error(f"Failed to send accept cancel request: {e}")

    @property
    def main_action_name(self) -> Optional[str]:
        """
        Name of the main action server created by the component

        :return: ActionServer name
        :rtype: str
        """
        if self._main_action_name:
            return self._main_action_name
        if self.action_type and hasattr(self.action_type, "__name__"):
            return f"{self.node_name}/{camel_to_snake_case(self.action_type.__name__)}"
        return None

    @main_action_name.setter
    def main_action_name(self, value: str):
        """
        Setter for the main action name, allowing to set a custom name instead of the default one based on the action type

        :param value: Custom name for the main action server
        :type value: str
        """
        self._main_action_name = value

    # MAIN SERVER HELPER METHODS AND CALLBACK
    @property
    def main_srv_name(self) -> Optional[str]:
        """
        Name of the main server created by the component

        :return: Server name
        :rtype: str
        """
        if self._main_srv_name:
            return self._main_srv_name
        if self.service_type and hasattr(self.service_type, "__name__"):
            return f"{self.node_name}/{camel_to_snake_case(self.service_type.__name__)}"
        return None

    @main_srv_name.setter
    def main_srv_name(self, value: str):
        """
        Setter for the main service name, allowing to set a custom name instead of the default one based on the service type

        :param value: Custom name for the main service
        :type value: str
        """
        self._main_srv_name = value

    def main_service_callback(self, request, response):
        """
        Component main service callback - used if component started with run_as_server=True

        :param request: Service request
        :type request: service_type.Request
        :param response: Service response
        :type response: service_type.Response
        """
        if self.run_type == ComponentRunType.SERVER:
            raise NotImplementedError
        return response

    def _create_default_services(self):
        """
        Creates default services for updating parameters and changing input/output topics
        """
        # to handle one call at a time set callback to new MutuallyExclusiveCallbackGroup
        self._default_services = [
            self.create_service(
                srv_type=ChangeParameter,
                srv_name=f"{self.get_name()}/update_config_parameter",
                callback=self._update_config_parameter_srv_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
            ),
            self.create_service(
                srv_type=ChangeParameters,
                srv_name=f"{self.get_name()}/update_config_parameters",
                callback=self._update_config_parameters_srv_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
            ),
            # Input/Output update services
            self.create_service(
                srv_type=ReplaceTopic,
                srv_name=f"{self.get_name()}/change_topic",
                callback=self._change_topic_srv_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
            ),
            self.create_service(
                srv_type=ConfigureFromFile,
                srv_name=f"{self.get_name()}/configure_from_file",
                callback=self._configure_from_file_srv_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
            ),
            # Run component method.
            # NOTE: Using reentrant, unlike the configuration services above, in order to execute a cancel method and stop
            self.create_service(
                srv_type=ExecuteMethod,
                srv_name=f"{self.get_name()}/execute_method",
                callback=self._execute_method_srv_callback,
                callback_group=ReentrantCallbackGroup(),
            ),
        ]

    # EVENTS/ACTIONS RELATED SERVICES
    @log_srv
    def _configure_from_file_srv_callback(
        self, request: ConfigureFromFile.Request, response: ConfigureFromFile.Response
    ) -> ConfigureFromFile.Response:
        """
        Configure the component from file service callback

        :param request: _description_
        :type request: ConfigureFromFile.Request
        :param response: _description_
        :type response: ConfigureFromFile.Response
        :return: _description_
        :rtype: ConfigureFromFile.Response
        """
        try:
            # Reconfigure and restart the node
            response.success, message = self.reconfigure(
                request.path_to_file, keep_alive=request.keep_alive
            )
            if not response.success:
                response.error_msg = message
        except Exception as e:
            response.success = False
            response.error_msg = f"{e}"
        return response

    def _update_config_param_from_str_value(
        self, param_name: str, param_str_value: str
    ) -> Optional[str]:
        """
        Helper method to update config parameter value and return an error message if it is not updated

        :param param_name: _description_
        :type param_name: str
        :param param_str_value: _description_
        :type param_str_value: str

        :return: Error message - None if the parameter is updated without errors
        :rtype: str | None
        """
        error_msg: Optional[str] = None

        param_type = self.config.get_attribute_type(param_name)
        try:
            if param_type is bool:
                # NOTE: Handle bool separately, as bool(str) only asks whether the string is non-empty, so
                # "false" would come out True.
                word = param_str_value.strip().lower()
                if word in ("true", "1", "yes", "on"):
                    parsed_param = True
                elif word in ("false", "0", "no", "off"):
                    parsed_param = False
                else:
                    raise ValueError(f"'{param_str_value}' is not a boolean")
            else:
                parsed_param = param_type(param_str_value) if param_type else None
            self.config.update_value(param_name, parsed_param)
            self.get_logger().debug(
                f"Updates {self.node_name} config param {param_name} to : {parsed_param}"
            )

        except Exception as e:
            error_msg = f"'Error setting {self.config.__class__.__name__}' attribute '{param_name}' of type {param_type} with value '{param_str_value}'. Error message details: {e}"

        return error_msg

    @classmethod
    def get_change_parameters_msg_from_config(
        cls, config: BaseComponentConfig
    ) -> ChangeParameters.Request:
        """
        Helper method to update config parameter value and return an error message if it is not updated

        :param config: _description_
        :type config: ComponentConfig or child class

        :return: Request message for change parameters services corresponding to the given config
        :rtype: ChangeParameters.Request
        """
        param_names = []
        param_values = []
        for param_name, param_value in config.asdict().items():
            if not isinstance(param_value, Dict):
                param_names.append(param_name)
                param_values.append(str(param_value))
            else:
                for nested_name, nested_value in param_value.items():
                    param_names.append(f"{param_name}.{nested_name}")
                    param_values.append(str(nested_value))

        request_msg = ChangeParameters.Request()
        request_msg.names = param_names
        request_msg.values = param_values

        return request_msg

    def _update_param(
        self, param_name: str, param_str_value: str, keep_alive: bool = False
    ) -> Tuple[bool, str]:
        if not keep_alive:
            # Set the flag so the default services are not destroyed or re-created
            self._maintain_default_services = True
            # Stop the component
            self.stop()
            self.trigger_cleanup()
            self.trigger_configure()

        error_msg = self._update_config_param_from_str_value(
            param_name, param_str_value
        )

        if not keep_alive:
            # start again
            self.start()

        if not error_msg:
            success = True
            error_msg = ""
        else:
            success = False

        timeout_counter = 0  # Add timeout to avoid an infinite loop
        while self.lifecycle_state != LifecycleStateMsg.PRIMARY_STATE_ACTIVE and (
            timeout_counter < self.config.wait_for_restart_time
        ):
            self.get_logger().warning(
                f"Component {self.node_name} is not in ACTIVE state. Waiting for it to become active again.",
                once=True,
            )
            time.sleep(1 / self.config.loop_rate)
            timeout_counter += 1 / self.config.loop_rate

        if self.lifecycle_state != LifecycleStateMsg.PRIMARY_STATE_ACTIVE:
            success = False
            error_msg = "Error restarting the component"
            self.health_status.set_fail_component()
        return success, error_msg

    @log_srv
    def _update_config_parameter_srv_callback(
        self, request: ChangeParameter.Request, response: ChangeParameter.Response
    ) -> ChangeParameter.Response:
        """
        Update config parameter service callback

        :param request: _description_
        :type request: ChangeParameter.Request
        :param response: _description_
        :type response: ChangeParameter.Response
        :return: _description_
        :rtype: ChangeParameter.Response
        """
        param_name: str = request.name
        param_str_value: str = request.value

        # To keep the component alive while reconfiguring
        keep_alive = request.keep_alive

        success, error_msg = self._update_param(param_name, param_str_value, keep_alive)
        response.success = success
        response.error_msg = error_msg

        return response

    @log_srv
    def _update_config_parameters_srv_callback(
        self, request: ChangeParameters.Request, response: ChangeParameters.Response
    ) -> ChangeParameters.Response:
        """
        Update list of config parameters service callback

        :param request: _description_
        :type request: ChangeParameters.Request
        :param response: _description_
        :type response: ChangeParameters.Response
        :return: _description_
        :rtype: ChangeParameters.Response
        """
        param_names: List[str] = request.names
        param_str_values: List[str] = request.values

        # To keep the component alive while reconfiguring
        keep_alive = request.keep_alive

        if not keep_alive:
            # Set the flag so the default services are not destroyed or re-created
            self._maintain_default_services = True
            # Stop the component
            self.stop()
            self.trigger_cleanup()
            self.trigger_configure()

        response.success = []
        response.error_msg = []

        for name, val in zip(param_names, param_str_values):
            error_msg = self._update_config_param_from_str_value(name, val)

            if not error_msg:
                response.success.append(True)
                response.error_msg.append("")
            else:
                response.success.append(False)
                response.error_msg.append(error_msg)

        if not keep_alive:
            # start again
            self.start()

        return response

    def _replace_input_topic(
        self, topic_name: str, new_name: str, msg_type: str
    ) -> Optional[str]:
        """Replaces a component input topic by a new topic

        The explicit swap behind the ReplaceTopic service. The input's identity
        changes, so the callbacks dict is re-keyed by the new name and
        ``in_topics`` is updated to match.

        :param topic_name: Old Topic name
        :type topic_name: str
        :param new_name: New topic name
        :type new_name: str
        :param msg_type: New topic message type
        :type msg_type: str
        :return: Error message or None if no errors are found
        :rtype: Optional[str]
        """
        normalized_topic_name = (
            topic_name[1:] if topic_name.startswith("/") else topic_name
        )

        if normalized_topic_name not in self.callbacks.keys():
            error_msg = f"Topic {topic_name} is not found in Component inputs"
            return error_msg

        old_callback = self.callbacks[normalized_topic_name]

        # Create New Topic/Callback
        try:
            new_topic = Topic(name=new_name, msg_type=msg_type)
            new_callback = new_topic.msg_type.callback(
                new_topic, node_name=self.node_name
            )
        except Exception as e:
            error_msg = f"Invalid topic parameters: {e}"
            return error_msg

        # Handle Active Subscriber
        if old_callback._subscriber:
            self.get_logger().info(
                f"Destroying subscriber for old topic '{topic_name}'"
            )
            self.destroy_subscription(old_callback._subscriber)

            new_callback.set_subscriber(self._add_ros_subscriber(new_callback))

        # Update callbacks dictionary. The plugin's binding was to the name
        # being retired thus remove that here as well
        self._plugin_ros_inputs.pop(normalized_topic_name, None)
        self.callbacks.pop(normalized_topic_name)
        self.callbacks[new_topic.name] = new_callback

        # update the internal lists
        old_topic = old_callback.input_topic
        self._update_inactive_input_topic(old_topic, new_topic)

        return None

    def _update_inactive_input_topic(self, old_topic, new_topic):
        """Updates internal topics list with a new input topic"""
        if not hasattr(self, "in_topics"):
            return
        # Update in_topics list
        try:
            idx = self.in_topics.index(old_topic)
            self.in_topics.pop(idx)
            self.in_topics.insert(idx, new_topic)
        except ValueError:
            self.get_logger().warning(
                f"Old topic {old_topic.name} not found in self.in_topics. "
                "Updating callbacks anyway."
            )

    def _replace_output_topic(
        self, topic_name: str, new_name: str, msg_type: str
    ) -> Optional[str]:
        """Replaces a component output topic by a new topic

        The explicit swap behind the ReplaceTopic service. The output's identity
        changes, so the publishers dict is re-keyed by the new name and
        ``out_topics`` is updated to match.

        :param topic_name: Old Topic name
        :type topic_name: str
        :param new_name: New topic name
        :type new_name: str
        :param msg_type: New topic message type
        :type msg_type: str
        :return: Error message or None if no errors are found
        :rtype: Optional[str]
        """
        normalized_topic_name = (
            topic_name[1:] if topic_name.startswith("/") else topic_name
        )

        if normalized_topic_name not in self.publishers_dict.keys():
            error_msg = f"Topic {topic_name} is not found in Component outputs"
            return error_msg

        publisher = self.publishers_dict[normalized_topic_name]

        # Create New Topic
        try:
            new_topic = Topic(name=new_name, msg_type=msg_type)
        except Exception as e:
            error_msg = f"Invalid topic parameters: {e}"
            return error_msg

        # Get old_topic *before* replacing it on the publisher
        old_topic = publisher.output_topic
        publisher.output_topic = new_topic
        # Forget the plugin's topic of the name being retired
        self._plugin_ros_outputs.pop(normalized_topic_name, None)

        # Handle Active Publisher
        # If the publisher is active, "hot-swap" it
        if publisher._publisher:
            self.get_logger().info(f"Destroying publisher for old topic '{topic_name}'")
            self.destroy_publisher(publisher._publisher)

            self.get_logger().info(f"Creating publisher for new topic '{new_name}'")
            publisher.set_publisher(
                self._add_ros_publisher(publisher), clock=self.get_clock()
            )

        # Update publishers_dict
        self.publishers_dict.pop(normalized_topic_name)
        # Note: new_name comes from new_topic.name
        self.publishers_dict[new_topic.name] = publisher

        # update the internal lists
        self._update_inactive_output_topic(old_topic, new_topic)

        return None

    def _update_inactive_output_topic(self, old_topic, new_topic):
        """Updates internal topics list with a new output topic"""
        if not hasattr(self, "out_topics"):
            return
        # Update out_topics list
        try:
            idx = self.out_topics.index(old_topic)
            self.out_topics.pop(idx)
            self.out_topics.insert(idx, new_topic)
        except ValueError:
            self.get_logger().warning(
                f"Old topic {old_topic.name} not found in self.out_topics. "
                "Updating publisher dictionary anyway."
            )

    @log_srv
    def _change_topic_srv_callback(
        self, request: ReplaceTopic.Request, response: ReplaceTopic.Response
    ) -> ReplaceTopic.Response:
        """
        Change topic service callback

        :param request: _description_
        :type request: ReplaceTopic.Request
        :param response: _description_
        :type response: ReplaceTopic.Response
        :return: _description_
        :rtype: ReplaceTopic.Response
        """
        if request.direction == ReplaceTopic.Request.INPUT_TOPIC:
            error_msg = self._replace_input_topic(
                request.old_name, request.new_name, request.new_msg_type
            )
            if not error_msg:
                response.success = True
            else:
                response.success = False
                response.error_msg = error_msg

        elif request.direction == ReplaceTopic.Request.OUTPUT_TOPIC:
            error_msg = self._replace_output_topic(
                request.old_name, request.new_name, request.new_msg_type
            )
            if not error_msg:
                response.success = True
            else:
                response.success = False
                response.error_msg = error_msg
        else:
            response.success = False
            response.error_msg = f"Got invalid direction value '{request.direction}'. Direction can only be in [{ReplaceTopic.Request.INPUT_TOPIC} -> input, or {ReplaceTopic.Request.OUTPUT_TOPIC} -> output]"

        return response

    def _is_remotely_callable(self, name: str) -> bool:
        """Whether the ExecuteMethod service may call a method by this name.

        Anything decorated with @component_action or @component_fallback is,
        and so is a public method defined by a component class deriving from
        BaseComponent: a recipe can bind those in an Action, and the Monitor
        calls them over this service. BaseComponent's own undecorated methods
        and rclpy's are not, nor is any private name, so the service cannot
        destroy the node or reach the component's internals.
        """
        if name.startswith("_"):
            return False
        if self.__remote_methods is None:
            self.__remote_methods = set(
                get_methods_with_decorator(self, decorator_name="component_action")
            ) | set(
                get_methods_with_decorator(self, decorator_name="component_fallback")
            )
        if name in self.__remote_methods:
            return True
        for cls in type(self).__mro__:
            if name in vars(cls):
                # The class that defines the name decides
                return (
                    inspect.isfunction(vars(cls)[name])
                    and issubclass(cls, BaseComponent)
                    and cls is not BaseComponent
                )
        return False

    @log_srv
    def _execute_method_srv_callback(
        self, request: ExecuteMethod.Request, response: ExecuteMethod.Response
    ) -> ExecuteMethod.Response:
        if not hasattr(self, request.name):
            response.success = False
            response.error_msg = f"Component {self.node_name} does not have a method with requested name '{request.name}'"
            return response
        if not self._is_remotely_callable(request.name):
            response.success = False
            response.error_msg = (
                f"Method '{request.name}' of component {self.node_name} cannot be "
                "called over the service. Only component actions, fallbacks and "
                "public methods of the component's own class are"
            )
            return response
        kwargs = {}
        if request.kwargs_json:
            try:
                # Rebuilds anything the caller could not send as plain JSON,
                # such as a ROS message, into the value the method expects
                kwargs = from_jsonable(json.loads(request.kwargs_json))
            except (json.decoder.JSONDecodeError, ValueError) as e:
                response.success = False
                response.error_msg = (
                    f"Could not read the arguments of '{request.name}': {e}"
                )
                self.get_logger().warning(f"Error parsing request parameters: {e}")
                return response
        try:
            method = getattr(self, request.name)
            # Actions return (success, message) per the action contract. The
            # message carries a result when the action succeeded and an error
            # when it failed
            success, message = parse_action_result(method(**kwargs), request.name)
            response.success = success
            if success:
                response.response_json = json.dumps(message)
            else:
                response.error_msg = message
        except Exception as e:
            response.success = False
            response.error_msg = f"Component {self.node_name} has a method with requested name '{request.name}' but the following error raised while running: {e}"
        return response

    # END OF EVENTS/ACTIONS RELATED SERVICES
    def is_topic_of_type(self, input, msg_type: type) -> bool:
        """
        Checks if a topic contains a msg of given type

        :param input: Object to check
        :type input: Topic
        :param msg_type: Topic message type to check
        :type msg_type: type

        :return: If input is a Topic with given message type
        :rtype: bool
        """
        return isinstance(input, Topic) and input.ros_msg_type == msg_type

    def _attach_external_processors(self):
        """
        Attach external processors
        """
        if self._external_processors:
            self.get_logger().info("ATTACHING EXTERNAL PROCESSORS")
        for topic_name, (
            processors,
            processor_type,
        ) in self._external_processors.items():
            if processor_type == ExternalProcessorType.MSG_PRE_PROCESSOR:
                self.publishers_dict[topic_name].add_pre_processors(processors)
            elif processor_type == ExternalProcessorType.MSG_POST_PROCESSOR:
                self.callbacks[topic_name].add_post_processors(processors)

    def _destroy_external_processors(self):
        """
        Destroy external processors
        """
        if len(self._external_processors):
            for processors, _ in self._external_processors.values():
                for processor in processors:
                    if isinstance(processor, ExternalProcessorClient):
                        processor.close()

    # MAIN
    def _main(self):
        """
        Component execution step every loop_step
        """
        if self.health_status_publisher:
            self.health_status_publisher.publish(self.health_status())

        # If it is not a timed component -> only publish status
        if self.run_type != ComponentRunType.TIMED:
            return

        # Additional execution loop if exists
        if hasattr(self, "_extra_execute_loop"):
            self._extra_execute_loop()

        # Execute main loop
        self._execution_step()

        # Execute once per activation (the flag is cleared on deactivation)
        if not hasattr(self, "_exec_started"):
            self._execute_once()
            if hasattr(self, "_extra_execute_once"):
                self._extra_execute_once()
            self._exec_started = True

    # Timed runtype execution step
    def _execution_step(self):
        """
        Main execution of the component, executed at each timer tick with rate 'loop_rate' from config
        """
        raise NotImplementedError

    # Timed runtype execution step
    def _execute_once(self):
        """
        Executed once when the component is started in TIMED runtype
        """
        pass

    def add_execute_once(self, method: Callable):
        """
        Add method to be executed once when the component is started

        :param method: Callable to be executed
        :type method: Callable
        """
        self._extra_execute_once = method

    def add_execute_in_loop(self, method: Callable):
        """
        Add method to be executed each loop_step in the component

        :param method: Callable to be executed
        :type method: Callable
        """
        self._extra_execute_loop = method

    def get_ros_time(self) -> Time:
        """
        Helper method to get ROS time from the node

        :return: ROS time now
        :rtype: Time
        """
        return self.get_clock().now().to_msg()

    def get_secs_time(self) -> float:
        """
        Gets the current ROS time as float in seconds

        :param node: ROS node
        :type node: Node

        :return: ROS time as float
        :rtype: float
        """
        ros_time = self.get_ros_time()
        return float(ros_time.sec + 1e-9 * ros_time.nanosec)

    # COMPONENT ACTIONS
    @property
    def available_actions(self) -> List[str]:
        """
        Getter of available component actions

        :return: Methods names
        :rtype: List[str]
        """
        actions = get_methods_with_decorator(self, decorator_name="component_action")
        if self.run_type != ComponentRunType.ACTION_SERVER:
            # Every component inherits it, only one kind of component can do it
            actions = [name for name in actions if name != "cancel_main_goal"]
        return actions

    def __wait_for_node_start(self) -> bool:
        """Executes a waiting loop until the node is discoverable in ROS

        :return: If node is active
        :rtype: bool
        """
        timeout = 0.0
        # Wait until node is actually up and active
        while timeout < self.config.wait_for_restart_time:
            all_nodes = self.get_node_names()
            if self.node_name in all_nodes:
                self.get_logger().info(f"Node {self.node_name} is successfully started")
                break
            time.sleep(1 / self.config.loop_rate)
            timeout += 1 / self.config.loop_rate
        return timeout < self.config.wait_for_restart_time

    def __wait_for_state_transition(self) -> bool:
        """Waits until the component is not in a transitioning state in:
        TRANSITION_STATE_CONFIGURING = 10
        TRANSITION_STATE_CLEANINGUP = 11
        TRANSITION_STATE_SHUTTINGDOWN = 12
        TRANSITION_STATE_ACTIVATING = 13
        TRANSITION_STATE_DEACTIVATING = 14
        TRANSITION_STATE_ERRORPROCESSING = 15

            :return: _description_
            :rtype: bool
        """
        timeout_counter = 0  # Add timeout to avoid an infinite loop
        while (
            self.lifecycle_state >= LifecycleStateMsg.TRANSITION_STATE_CONFIGURING
        ) and (timeout_counter < self.config._lifecycle_state_transition_timeout):
            self.get_logger().warning(
                "Waiting for ongoing transition to end before executing new transition",
                once=True,
            )
            time.sleep(1 / self.config.loop_rate)
            timeout_counter += 1 / self.config.loop_rate

        if self.lifecycle_state >= LifecycleStateMsg.TRANSITION_STATE_CONFIGURING:
            self.get_logger().debug(
                "Error: Component stuck in lifecycle transition",
            )
            self.health_status.set_fail_component()
            return False
        return True

    @component_action
    def start(self, **_) -> ActionReturnType:
        """
        Start the component - trigger_activate

        :return: If the component is started, with a reason when it is not
        :rtype: ActionReturnType
        """
        if self.lifecycle_state == LifecycleStateMsg.PRIMARY_STATE_ACTIVE:
            # Component already active
            return True, f"Component '{self.node_name}' is already active"

        elif self.lifecycle_state in [
            LifecycleStateMsg.PRIMARY_STATE_UNCONFIGURED,
            LifecycleStateMsg.PRIMARY_STATE_FINALIZED,
        ]:
            # unconfigured or finalized -> configure again before starting
            self.trigger_configure()

        transition_done = self.__wait_for_state_transition()

        if not transition_done:
            return (
                False,
                f"Component '{self.node_name}' is stuck in a lifecycle transition",
            )

        # configured and inactive
        self.trigger_activate()

        if not self.__wait_for_node_start():
            return (
                False,
                f"Component '{self.node_name}' did not come up within "
                f"{self.config.wait_for_restart_time} secs",
            )
        return True, f"Component '{self.node_name}' started"

    @component_action
    def stop(self, **_) -> ActionReturnType:
        """
        Stop the component - trigger_deactivate

        :return: If the component is stopped, with a reason when it is not
        :rtype: ActionReturnType
        """
        if self.lifecycle_state in [
            LifecycleStateMsg.PRIMARY_STATE_UNCONFIGURED,
            LifecycleStateMsg.PRIMARY_STATE_INACTIVE,
            LifecycleStateMsg.PRIMARY_STATE_FINALIZED,
        ]:
            # Already not active
            return True, f"Component '{self.node_name}' is already not active"

        transition_done = self.__wait_for_state_transition()

        if not transition_done:
            return (
                False,
                f"Component '{self.node_name}' is stuck in a lifecycle transition",
            )

        self.trigger_deactivate()

        return True, f"Component '{self.node_name}' stopped"

    @component_action
    def reconfigure(
        self, new_config: Any, keep_alive: bool = False, **_
    ) -> ActionReturnType:
        """
        Reconfigure the component - cleanup->stop->trigger_configure->start

        :param new_config: New component config
        :type new_config: Any
        :param keep_alive: Reconfigure while the component is online, defaults to False
        :type keep_alive: bool, optional

        :return: If the component is Reconfigured, with a reason when it is not
        :rtype: ActionReturnType
        """
        self.get_logger().warning("Reconfiguring component...")

        if keep_alive:
            # set new config as params attr
            if isinstance(new_config, str):
                self.configure(config_file=new_config)
            elif isinstance(new_config, self.config.__class__):
                self.config = new_config
            return True, f"Component '{self.node_name}' reconfigured in place"

        initial_state = self.lifecycle_state

        reactivate = initial_state >= LifecycleStateMsg.PRIMARY_STATE_ACTIVE

        if initial_state == LifecycleStateMsg.PRIMARY_STATE_INACTIVE:
            # Already configured -> cleanup first
            self.trigger_cleanup()

        if initial_state == LifecycleStateMsg.PRIMARY_STATE_ACTIVE:
            # active -> deactivate then cleanup
            self.trigger_deactivate()
            self.trigger_cleanup()

        transition_done = self.__wait_for_state_transition()

        if not transition_done:
            return (
                False,
                f"Component '{self.node_name}' is stuck in a lifecycle transition",
            )

        # set new config as params attr
        if isinstance(new_config, str):
            self._config_file = new_config
        elif isinstance(new_config, self.config.__class__):
            self.config = new_config

        # configure and go to configure (or active if the component was already active)
        self.trigger_configure()

        if reactivate:
            self.trigger_activate()
            if not self.__wait_for_node_start():
                return (
                    False,
                    f"Component '{self.node_name}' did not come back up after "
                    "reconfiguring",
                )

        return True, f"Component '{self.node_name}' reconfigured"

    @component_action
    def restart(self, *, wait_time: Optional[float] = None, **_) -> ActionReturnType:
        """
        Restart the component - stop->start

        :return: If the component is restarted, with a reason when it is not
        :rtype: ActionReturnType
        """

        if self.lifecycle_state == LifecycleStateMsg.PRIMARY_STATE_UNCONFIGURED:
            self.trigger_configure()

        if self.lifecycle_state == LifecycleStateMsg.PRIMARY_STATE_ACTIVE:
            self.trigger_deactivate()

        transition_done = self.__wait_for_state_transition()

        if not transition_done:
            # timeout
            return (
                False,
                f"Component '{self.node_name}' is stuck in a lifecycle transition",
            )

        if wait_time:
            self.get_logger().warning(
                f"Waiting for requested time '{wait_time}'seconds before starting again...",
            )
            time.sleep(wait_time)

        # not configured -> configure and start
        self.trigger_activate()
        if not self.__wait_for_node_start():
            return (
                False,
                f"Component '{self.node_name}' did not come back up after restarting",
            )
        return True, f"Component '{self.node_name}' restarted"

    @component_action
    def set_param(
        self, param_name: str, new_value: Any, keep_alive: bool = True, **_
    ) -> ActionReturnType:
        """
        Change the value of one component parameter

        :param param_name: _description_
        :type param_name: str
        :param new_value: _description_
        :type new_value: Any
        :param keep_alive: To keep the component running when updating value, defaults to True
        :type keep_alive: bool, optional

        :return: Parameter updated, with the reason when it is not
        :rtype: ActionReturnType
        """
        try:
            if keep_alive:
                self.config.update_value(param_name, new_value)
            else:
                self.stop()
                self.config.update_value(param_name, new_value)
                self.start()
        except Exception as e:
            return False, f"Could not update parameter '{param_name}': {e}"
        return True, f"Parameter '{param_name}' updated to '{new_value}'"

    @component_action
    def set_params(
        self, params_names: List[str], new_values: List, keep_alive: bool = True, **_
    ) -> ActionReturnType:
        """
        Change the value of multiple component parameters

        :param param_name: _description_
        :type param_name: str
        :param new_value: _description_
        :type new_value: Any
        :param keep_alive: To keep the component running when updating value, defaults to True
        :type keep_alive: bool, optional

        :return: Parameters updated, with the reason when they are not
        :rtype: ActionReturnType
        """
        try:
            if keep_alive:
                for param_name, new_value in zip(params_names, new_values):
                    self.config.update_value(param_name, new_value)
            else:
                self.stop()
                for param_name, new_value in zip(params_names, new_values):
                    self.config.update_value(param_name, new_value)
                self.start()
        except Exception as e:
            return False, f"Could not update parameters {params_names}: {e}"
        return True, f"Parameters {params_names} updated"

    # END OF ACTIONS

    # FALLBACKS
    def _fallbacks_check_callback(self):
        """
        Checks component health status and executes corresponding fallback in case of any detected failure
        """
        if self.health_status.is_healthy:
            # Component is healthy -> nothing to do,
            return

        try:
            # Validate the fallback cache registry
            for topic_name, value in self._fallbacks_topics_blackboard.items():
                value.validate(
                    timeout=self._fallbacks_topics_timeout.get(topic_name, None)
                )
            self.__fallbacks.update_topics_blackboard(self._fallbacks_topics_blackboard)

            if self.__fallbacks_giveup:
                # All fallbacks are already exhausted
                self.get_logger().error(
                    "All possible fallbacks are exhausted -> Component is givingup",
                    once=True,
                )
                if self.__fallbacks.on_giveup:
                    self.__fallbacks.execute_giveup()
                    self.health_status.value = self.__fallbacks.latest_status
                return

            elif (
                self.health_status.is_algorithm_fail
                and self.__fallbacks.on_algorithm_fail
            ):
                self.get_logger().warning(
                    "Algorithm Failure Detected -> Executing Fallback ..."
                )
                self.__fallbacks_giveup = self.__fallbacks.execute_algorithm_fallback()

            elif (
                self.health_status.is_component_fail
                and self.__fallbacks.on_component_fail
            ):
                self.get_logger().warning(
                    "Component Failure Detected -> Executing Fallback ..."
                )
                self.__fallbacks_giveup = self.__fallbacks.execute_component_fallback()

            elif self.health_status.is_system_fail and self.__fallbacks.on_system_fail:
                self.get_logger().warning(
                    "System Failure Detected -> Executing Fallback ..."
                )
                self.__fallbacks_giveup = self.__fallbacks.execute_system_fallback()

            elif self.__fallbacks.on_any_fail:
                self.__fallbacks_giveup = self.__fallbacks.execute_generic_fallback()

            else:
                # No policy is defined for this failure, so there is no fallback
                # status to adopt.
                self.get_logger().warning(
                    "No fallback policy is defined for detected failure -> Failure is broadcasted",
                    once=True,
                )
                return

            # Update the health status from the fallback that just ran
            self.health_status.value = self.__fallbacks.latest_status

        except ValueError:
            # ValueError is thrown when no fallbacks are defined for detected failure
            self.get_logger().warning(
                "No fallback policy is defined for detected failure -> Failure is broadcasted"
            )

    @property
    def fallbacks(self) -> List[str]:
        """
        Gets all available component fallback methods

        :return: List of available fallback names
        :rtype: List[str]
        """
        component_actions = get_methods_with_decorator(
            self, decorator_name="component_action"
        )
        component_fallbacks = get_methods_with_decorator(
            self, decorator_name="component_fallback"
        )
        return component_actions + component_fallbacks

    def _is_valid_fallback_action(self, action: Union[List[Action], Action]) -> bool:
        """Checks if a given action / list of actions are valid component fallbacks

        :param fallback: Method to be checked
        :type fallback: Union[List[Action], Action]

        :return: If action is a valid component fallback
        :rtype: bool
        """
        if isinstance(action, List):
            for f in action:
                self.__check_fallback_action(f)
            return True
        return self.__check_fallback_action(action)

    def __check_fallback_action(self, action: Optional[Action]) -> bool:
        """Checks if a given action is a valid component fallback

        :param fallback: Method to be checked
        :type fallback: Union[List[Action], Action]

        :return: If action is a valid component fallback
        :rtype: bool
        """
        if not action:
            raise ValueError("Cannot set fallback action to None")

        if action.parent_component is not self.node_name:
            raise TypeError(
                f"Non valid failure fallback {action.parent_component}.{action.action_name}. Component fallback can only be a component's own fallback method"
            )
        if action.action_name not in self.fallbacks:
            raise TypeError(
                f"Non valid failure fallback {action.parent_component}.{action.action_name}. Available component fallbacks are the following methods: '{self.fallbacks}'"
            )
        return True

    def on_fail(
        self, action: Union[List[Action], Action], max_retries: Optional[int] = None
    ) -> None:
        """
        Set the fallback strategy (action) on any fail

        :param action: Action to be executed on failure
        :type action: Union[List[Action], Action]
        :param max_retries: Maximum number of action execution retries. None is equivalent to unlimited retries, defaults to None
        :type max_retries: Optional[int], optional
        """
        if self._is_valid_fallback_action(action):
            self.__fallbacks.on_any_fail = Fallback(
                action=action, max_retries=max_retries
            )

    def on_system_fail(
        self, action: Union[List[Action], Action], max_retries: Optional[int] = None
    ) -> None:
        """
        Set the fallback strategy (action) on system fail

        :param action: Action to be executed on failure
        :type action: Union[List[Action], Action]
        :param max_retries: Maximum number of action execution retries. None is equivalent to unlimited retries, defaults to None
        :type max_retries: Optional[int], optional
        """
        if self._is_valid_fallback_action(action):
            self.__fallbacks.on_system_fail = Fallback(
                action=action, max_retries=max_retries
            )

    def on_component_fail(
        self, action: Union[List[Action], Action], max_retries: Optional[int] = None
    ) -> None:
        """
        Set the fallback strategy (action) on component fail

        :param action: Action to be executed on failure
        :type action: Union[List[Action], Action]
        :param max_retries: Maximum number of action execution retries. None is equivalent to unlimited retries, defaults to None
        :type max_retries: Optional[int], optional
        """
        if self._is_valid_fallback_action(action):
            self.__fallbacks.on_component_fail = Fallback(
                action=action, max_retries=max_retries
            )

    def on_algorithm_fail(
        self, action: Union[List[Action], Action], max_retries: Optional[int] = None
    ) -> None:
        """
        Set the fallback strategy (action) on algorithm fail

        :param action: Action to be executed on failure
        :type action: Union[List[Action], Action]
        :param max_retries: Maximum number of action execution retries. None is equivalent to unlimited retries, defaults to None
        :type max_retries: Optional[int], optional
        """
        if self._is_valid_fallback_action(action):
            self.__fallbacks.on_algorithm_fail = Fallback(
                action=action, max_retries=max_retries
            )

    def on_giveup(
        self, action: Union[List[Action], Action], max_retries: int = 1
    ) -> None:
        """
        Set the fallback strategy (action) on giveup

        :param action: Action to be executed on give up
        :type action: Union[List[Action], Action]
        """
        if self._is_valid_fallback_action(action):
            self.__fallbacks.on_giveup = Fallback(
                action=action, max_retries=max_retries
            )

    @component_fallback
    def broadcast_status(self, **_) -> ActionReturnType:
        """
        Component fallback defined to only broadcast the current state so it is handled by an external manager.
        Used as the default fallback strategy for any system (external) failure

        :return: Whether the status was broadcast
        :rtype: ActionReturnType
        """
        # If node is active publish status
        if (
            hasattr(self, "health_status_publisher")
            and self.lifecycle_state == LifecycleStateMsg.PRIMARY_STATE_ACTIVE
        ):
            self.health_status_publisher.publish(self.health_status())
            return True, f"Broadcast status of '{self.node_name}'"
        # NOTE: reported as a failure so the fallback ladder does not treat a
        # status that was never published as a successful recovery
        return (
            False,
            f"Cannot broadcast status of '{self.node_name}', it is not active",
        )

    # LIFECYCLE ON TRANSITIONS CUSTOM METHODS
    @property
    def lifecycle_state(self) -> int:
        """
        lifecycle state machine current state getter

        :return: _description_
        :rtype: int
        """
        if hasattr(self, "_state_machine"):
            return self._state_machine.current_state[0]
        return 0

    def on_configure(
        self, state: lifecycle.State
    ) -> lifecycle.TransitionCallbackReturn:
        """
        Method on node state transition to Configured
        Declares node parameters and inits the base node (with initial flags and variables)
        A custom on configure method runs after component configuration

        :param state: Current node state
        :type state: lifecycle.State

        :return: Node state transition result
        :rtype: lifecycle.TransitionCallbackReturn
        """
        try:
            self.configure()

            # Call custom method
            self.custom_on_configure()

            self.health_status.set_healthy()
            self.get_logger().info(
                f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'configured'"
            )
        except Exception as e:
            self.get_logger().error(
                f"Transition error for node {self.get_name()} to transition to state 'configured': {e}"
            )
            return self.on_error(state)

        return super().on_configure(state)

    def on_activate(self, state: lifecycle.State) -> lifecycle.TransitionCallbackReturn:
        """
        Method on node state transition to Active
        Starts node subscriptions, publications, services and clients
        A custom activate method runs after component activation

        :param state: Current node state
        :type state: lifecycle.State

        :return: Node state transition result
        :rtype: lifecycle.TransitionCallbackReturn
        """
        try:
            self.activate()
            # Declare transition
            self.get_logger().info(
                f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'active'"
            )

            self._turn_on_events_management()

            # Create external processors
            self._attach_external_processors()

            # Every activation starts with the full fallback budget, so a
            # component that gave up can recover after a restart
            self.__fallbacks.reset()
            self.__fallbacks_giveup = False

            # Create failure check timer
            self.__fallbacks_check_timer = self.create_timer(
                timer_period_sec=1 / self.config.fallback_rate,
                callback=self._fallbacks_check_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
            )

            self.health_status.set_healthy()

            # Call custom method
            self.custom_on_activate()

        except Exception as e:
            self.get_logger().error(
                f"Transition error for node {self.get_name()} to transition to state 'active': {e}"
            )
            return self.on_error(state)

        return super().on_activate(state)

    def on_deactivate(
        self, state: lifecycle.State
    ) -> lifecycle.TransitionCallbackReturn:
        """
        Method on node state transition to Deactivate.
        A custom deactivate method runs before component deactivation

        :param state: Current node state
        :type state: lifecycle.State

        :return: Node state transition result
        :rtype: lifecycle.TransitionCallbackReturn
        """
        try:
            self.destroy_timer(self.__fallbacks_check_timer)
            self.deactivate()
            # Declare transition
            self.get_logger().info(
                f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'inactive'"
            )

            self.health_status.set_healthy()

            # Call custom method
            self.custom_on_deactivate()

        except Exception as e:
            self.get_logger().error(
                f"Transition error for node {self.get_name()} to transition to state 'inactive': {e}"
            )
            return self.on_error(state)

        return super().on_deactivate(state)

    def on_shutdown(self, state: lifecycle.State) -> lifecycle.TransitionCallbackReturn:
        """
        Method on node state transition to Finalized
        A custom shutdown method runs before component shutdown

        :param state: Current node state
        :type state: lifecycle.State

        :return: Node state transition result
        :rtype: lifecycle.TransitionCallbackReturn
        """
        try:
            # Call custom method
            self.custom_on_shutdown()

            try_shutdown()
            self.get_logger().info(
                f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'finalized'"
            )
            self.health_status.set_healthy()
        except Exception as e:
            self.get_logger().error(
                f"Transition error for node {self.get_name()} to transition to state 'finalized': {e}"
            )
            return self.on_error(state)

        return super().on_shutdown(state)

    def on_cleanup(self, state: lifecycle.State) -> lifecycle.TransitionCallbackReturn:
        """
        Method on node state transition to unConfigured
        Starts node subscriptions, publications, services and clients
        A custom cleanup method runs before the component cleanup

        :param state: Current node state
        :type state: lifecycle.State

        :return: Node state transition result
        :rtype: lifecycle.TransitionCallbackReturn
        """
        try:
            # Call custom method
            self.custom_on_cleanup()

            # Declare transition
            self.get_logger().info(
                f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'unconfigured'"
            )

        except Exception as e:
            self.get_logger().error(
                f"Transition error for node {self.get_name()} to transition from state 'unconfigured': {e}"
            )
            return self.on_error(state)

        return super().on_cleanup(state)

    def on_error(
        self, state: lifecycle.LifecycleState
    ) -> lifecycle.TransitionCallbackReturn:
        """
        Handles a transition error
        A custom on error method runs before the component on error
        When a transition returns TransitionCallbackReturn.FAILURE or TransitionCallbackReturn.ERROR.
        """
        self.get_logger().error(
            f"Transition error for node {self.get_name()} - {state}"
        )
        self.custom_on_error()
        self.health_status.set_fail_component(component_names=[self.get_name()])

        # Trigger fallbacks manually if the fallback check timer is not already active
        if not hasattr(self, "__fallbacks_check_timer"):
            self._fallbacks_check_callback()

        # Wait before trying to retrigger failed transition
        self.get_logger().warning(
            f"Retriggering failed transition in {self.config._lifecycle_state_transition_timeout} sec..."
        )
        time.sleep(self.config._lifecycle_state_transition_timeout)

        # Attempt retriggering the transition
        if self.lifecycle_state == LifecycleStateMsg.TRANSITION_STATE_CONFIGURING:
            return self.on_configure(state)
        elif self.lifecycle_state == LifecycleStateMsg.TRANSITION_STATE_ACTIVATING:
            return self.on_activate(state)
        elif self.lifecycle_state == LifecycleStateMsg.TRANSITION_STATE_DEACTIVATING:
            return self.on_deactivate(state)
        elif self.lifecycle_state == LifecycleStateMsg.TRANSITION_STATE_CLEANINGUP:
            return self.on_cleanup(state)
        elif self.lifecycle_state == LifecycleStateMsg.TRANSITION_STATE_SHUTTINGDOWN:
            return self.on_shutdown(state)
        elif self.lifecycle_state == LifecycleStateMsg.TRANSITION_STATE_ERRORPROCESSING:
            return self.on_shutdown(state)

        return super().on_error(state)

    @contextmanager
    def safe_restart(self):
        """Stop the component, yield for operations, then restart and wait for ACTIVE state."""
        self._maintain_default_services = True

        try:
            self.stop()
            self.trigger_cleanup()
            yield
        finally:
            self.start()

            timeout_counter = 0
            while self.lifecycle_state != LifecycleStateMsg.PRIMARY_STATE_ACTIVE and (
                timeout_counter < self.config.wait_for_restart_time
            ):
                self.get_logger().warning(
                    f"Component {self.node_name} is not in ACTIVE state. Waiting for it to become active again.",
                    once=True,
                )
                # NOTE: Callbacks will not fire during this sleep
                time.sleep(1 / self.config.loop_rate)
                timeout_counter += 1 / self.config.loop_rate

            if self.lifecycle_state != LifecycleStateMsg.PRIMARY_STATE_ACTIVE:
                self.health_status.set_fail_component()
                raise RuntimeError("Error restarting the component")

    def custom_on_configure(self) -> None:
        """
        Method called on configure to overwrite with custom configuration
        """
        pass

    def custom_on_activate(self) -> None:
        """
        Method called on activation to overwrite with custom activation
        """

        pass

    def custom_on_deactivate(self) -> None:
        """
        Method called on deactivation to overwrite with custom deactivation
        """
        pass

    def custom_on_shutdown(self) -> None:
        """
        Method called on shutdown to overwrite with custom shutdown
        """
        pass

    def custom_on_error(self) -> None:
        """
        Method called on transition error to overwrite with custom transition error handling
        """
        pass

    def custom_on_cleanup(self) -> None:
        """
        Method called on cleanup to overwrite with custom cleanup
        """
        pass

    # NOTE: The following two methods added to add the fix from https://github.com/ros2/rclpy/pull/1319 merged into rolling on Dec 13, 2024. To be removed once backported to iron/humble/jazzy
    def __execute_transition_callback(
        self, current_state_id: int, previous_state: LifecycleState
    ) -> TransitionCallbackReturn:
        cb = self._callbacks.get(current_state_id, None)
        if cb is None:
            return TransitionCallbackReturn.SUCCESS
        try:
            ret = cb(previous_state)
            return ret
        except Exception as e:
            self.get_logger().error(f"Error executing state transition callback: {e}")
            return TransitionCallbackReturn.ERROR

    def _LifecycleNodeMixin__on_change_state(self, req, resp):
        """
        Overrides LifecycleNode ___on_change_state to avoid raising rcl_lifecycle error when 'change_state" service fails which otherwise would kill the process

        :param req: Lifecycle change state request
        :type req: lifecycle_msgs.srv.ChangeState.Request
        :param resp: Lifecycle change state response
        :type resp: lifecycle_msgs.srv.ChangeState.Response

        """
        # Check if node is initialized
        if not self._state_machine.initialized:
            self.get_logger().error(
                "Internal error: got service request while lifecycle state machine is not initialized."
            )
            resp.success = False
            return resp

        transition_id = req.transition.id

        # modification
        available_transition_ids = [
            t[0] for t in self._state_machine.available_transitions
        ]
        self.get_logger().debug(
            f"Available transitions for {self.node_name}: {available_transition_ids}, Requested {transition_id}"
        )

        if transition_id not in available_transition_ids:
            self.get_logger().warning(
                f"Invalid transition requested for for node {self.node_name}."
            )
            resp.success = False
            return resp

        initial_state = self._state_machine.current_state
        initial_state = LifecycleState(
            state_id=initial_state[0], label=initial_state[1]
        )
        self._state_machine.trigger_transition_by_id(transition_id, True)

        cb_return_code = self.__execute_transition_callback(
            self._state_machine.current_state[0], initial_state
        )
        self._state_machine.trigger_transition_by_label(cb_return_code.to_label(), True)

        if cb_return_code == TransitionCallbackReturn.ERROR:
            # Now we're in the errorprocessing state, trigger the on_error callback
            # and transition again based on the return code.
            error_cb_ret_code = self.__execute_transition_callback(
                self._state_machine.current_state[0], initial_state
            )
            self._state_machine.trigger_transition_by_label(
                error_cb_ret_code.to_label(), True
            )
        resp.success = cb_return_code == TransitionCallbackReturn.SUCCESS
        return resp
