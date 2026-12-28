import importlib
import json
import os
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Union

from attr import Factory, define, evolve, field
from automatika_ros_sugar.srv import ChangeParameters, ExecuteMethod
from rclpy.logging import get_logger
from rclpy.qos import DurabilityPolicy
from std_msgs.msg import String

from .. import base_clients
from ..base_clients import (
    ActionClientConfig,
    ActionClientHandler,
    ServiceClientConfig,
    ServiceClientHandler,
)
from ..config.base_attrs import BaseAttrs
from ..config.base_validators import in_range
from ..config.base_config import QoSConfig
from ..core.component import BaseComponent, BaseComponentConfig
from ..core.monitor import Monitor
from ..io import supported_types
from ..io.topic import Topic
from ..io.utils import stamp_unset_headers
from .utils import GoalInProgressError

#: What the UI can ask of a routine, each a Monitor method '<command>_routine'
ROUTINE_COMMANDS = ("start", "pause", "resume", "abort")


@define
class UINodeConfig(BaseComponentConfig):
    components: Dict[str, Dict] = field(default=Factory(dict))
    port: int = field(default=5001)
    secure: bool = field(default=True)  # HTTPS with a certificate
    hide_settings: bool = field(default=False)
    # Serve the browser front-end alongside the API
    serve_browser: bool = field(default=True)
    # Default rate (Hz) at which the JSON API streams output topics to a
    # connected client when it does not request one explicitly.
    api_stream_default_rate: float = field(
        default=10.0, validator=in_range(min_value=1e-3, max_value=1e3)
    )
    # Hard upper bound (Hz) for a client-requested API stream rate.
    api_max_stream_rate: float = field(
        default=30.0, validator=in_range(min_value=1e-3, max_value=1e3)
    )
    # Names of the routines shown in the UI, followed on their state topics
    routines: List[str] = field(default=Factory(list))


class UINode(BaseComponent):
    def __init__(
        self,
        config: UINodeConfig,
        inputs: Optional[
            Sequence[Union[Topic, ServiceClientConfig, ActionClientConfig]]
        ] = None,
        outputs: Optional[Sequence[Topic]] = None,
        component_name: str = "ui_node",
        component_configs: Optional[Dict[str, BaseComponentConfig]] = None,
        **kwargs,
    ):
        if component_configs:
            # create UI specific configs for components
            comp_configs_fields = {
                comp_name: BaseAttrs.get_fields_info(conf)
                for comp_name, conf in component_configs.items()
            }
            config.components = comp_configs_fields

        # clients for config update
        self._update_parameters_srv_client: Dict[
            str, base_clients.ServiceClientHandler
        ] = {}

        topic_inputs = (
            [inp for inp in inputs if isinstance(inp, Topic)] if inputs else []
        )
        self._srv_client_inputs = (
            [inp for inp in inputs if isinstance(inp, ServiceClientConfig)]
            if inputs
            else []
        )
        self._action_client_inputs = (
            [inp for inp in inputs if isinstance(inp, ActionClientConfig)]
            if inputs
            else []
        )

        super().__init__(
            component_name=f"{component_name}_{os.getpid()}",
            config=config,
            inputs=outputs,  # create listeners for outputs
            outputs=topic_inputs,  # create publishers for inputs
            **kwargs,
        )
        if not hasattr(self, "in_topics"):
            self.in_topics = []
        if not hasattr(self, "out_topics"):
            self.out_topics = []

        self._ros_service_clients: Dict[str, ServiceClientHandler] = {}
        self._ros_action_clients: Dict[str, ActionClientHandler] = {}

        # The components of the recipe and their topics, set on launch
        self.system_info: Optional[Dict] = None

        # Memoized UI content per output topic: name -> (source msg, ui content).
        # Computed lazily from the topic's callback only when a client
        # consumes it.
        self._output_memo: Dict[str, Any] = {}

        # Per-output-topic message listeners: name -> set of zero-arg callables
        # fired on each received message (used to push updates to clients).
        self._output_listeners: Dict[str, set] = {}

        # Routines: the latest state of each, when it arrived, and who to tell
        self._routine_states: Dict[str, Tuple[Dict, float]] = {}
        self._routine_listeners: Dict[str, set] = {}
        self._routine_subscriptions: List[Any] = []
        self._runtime_api_client: Optional[ServiceClientHandler] = None

        self.config: UINodeConfig

    def srv_clients_inputs_dicts(self) -> List[Dict]:
        """Get a list of all given service clients inputs as dictionaries

        :return: Service clients config dictionaries
        :rtype: List[Dict]
        """
        clients_configs_dicts = []
        for client_config in self._srv_client_inputs:
            request_fields: Dict[str, Union[Dict, str]] = (
                supported_types.get_ros_msg_fields_dict(client_config.srv_type.Request)
            )
            config_dict = {
                "name": client_config.name,
                "type": client_config.srv_type.__name__,
                "fields": request_fields,
                "request_class": client_config.srv_type.Request,
            }
            clients_configs_dicts.append(config_dict)
        return clients_configs_dicts

    def action_clients_inputs_dicts(self) -> List[Dict]:
        """Get a list of all given action clients inputs as dictionaries

        :return: Service clients config dictionaries
        :rtype: List[Dict]
        """
        clients_configs_dicts = []
        for client_config in self._action_client_inputs:
            request_fields: Dict[str, Union[Dict, str]] = (
                supported_types.get_ros_msg_fields_dict(client_config.action_type.Goal)
            )
            config_dict = {
                "name": client_config.name,
                "type": client_config.action_type.__name__,
                "fields": request_fields,
                "goal_class": client_config.action_type.Goal,
            }
            clients_configs_dicts.append(config_dict)
        return clients_configs_dicts

    def get_latest_output(self, topic_name: str) -> Any:
        """Return UI content for an output topic's latest message, or ``None``.

        Asks the topic's callback (which already holds the latest message) for
        its UI content on demand, and memoizes the result per message so
        expensive conversions only run when a client is consuming the topic.
        """
        callback = self.callbacks.get(topic_name)
        if callback is None or callback.msg is None:
            return None
        cached_msg, cached_content = self._output_memo.get(topic_name, (None, None))
        if cached_msg is callback.msg:
            return cached_content
        try:
            content = callback._get_ui_content()
        except Exception as e:
            get_logger(self.node_name).error(
                f"Error computing UI content for '{topic_name}': {e}"
            )
            return None
        self._output_memo[topic_name] = (callback.msg, content)
        return content

    def get_action_feedback(self, action_name: str) -> Optional[Dict]:
        """Return the latest UI elements for an action client, or ``None``.

        The returned dict has ``status``, ``feedback`` (a raw ROS message or
        ``None``), ``timestep``, ``feedback_timeout``, ``duration_secs`` and
        ``result`` (the raw ROS result message, ``None`` until the goal ends)
        """
        client = self._ros_action_clients.get(action_name)
        if client is None:
            return None
        return client.get_ui_elements()

    def add_action_feedback_listener(
        self, action_name: str, listener: Callable[[], None]
    ) -> bool:
        """Register a zero-arg ``listener`` for action feedback.

        :return: ``False`` if the action client is not ready.
        """
        client = self._ros_action_clients.get(action_name)
        if client is None:
            return False
        client.add_feedback_listener(listener)
        return True

    def remove_action_feedback_listener(
        self, action_name: str, listener: Callable[[], None]
    ) -> None:
        """Remove a previously registered action feedback listener."""
        client = self._ros_action_clients.get(action_name)
        if client is not None:
            client.remove_feedback_listener(listener)

    # ---- Routines -----------------------------------------------------------

    def routine_names(self) -> List[str]:
        """Names of the routines shown in the UI, in the order given"""
        return list(self.config.routines)

    def get_routine_state(self, routine_name: str) -> Optional[Dict]:
        """The routine's latest state, or ``None`` if none has arrived yet.

        The state is what the Monitor publishes on the routine's topic: its
        ``status``, ``index``, ``active_step``, ``steps``, ``step_message``,
        ``abort_reason`` and ``elapsed``, plus ``step_feedback`` for a step
        that reports progress.
        A routine publishes on transitions only, so ``elapsed`` is brought up to
        date here while it runs.

        :param routine_name: Name of a routine shown in the UI
        :rtype: Optional[Dict]
        """
        latest = self._routine_states.get(routine_name)
        if latest is None:
            return None
        state, received = latest
        state = dict(state)
        if state.get("status") == "running":
            state["elapsed"] = round(
                state.get("elapsed", 0.0) + time.monotonic() - received, 3
            )
        return state

    def add_routine_listener(
        self, routine_name: str, listener: Callable[[], None]
    ) -> bool:
        """Register a zero-arg ``listener`` fired on each new state of a routine.

        :return: ``False`` if the routine is not shown in the UI
        """
        if routine_name not in self.config.routines:
            return False
        self._routine_listeners.setdefault(routine_name, set()).add(listener)
        return True

    def remove_routine_listener(
        self, routine_name: str, listener: Callable[[], None]
    ) -> None:
        """Remove a previously registered routine listener."""
        self._routine_listeners.get(routine_name, set()).discard(listener)

    def control_routine(
        self, routine_name: str, command: str, reason: Optional[str] = None
    ) -> Tuple[bool, str]:
        """Start, pause, resume or abort a routine, through the Monitor.

        :param routine_name: Name of a routine shown in the UI
        :param command: One of ``ROUTINE_COMMANDS``
        :param reason: Why, for an abort. Recorded in the routine's state
        :raises ValueError: If the routine is not shown in the UI, or the
            command is not one of ``ROUTINE_COMMANDS``
        :raises RuntimeError: If the Monitor cannot be reached
        :return: ``(done, message)``, where the message explains a refusal,
            such as pausing a routine that is not running
        """
        if routine_name not in self.config.routines:
            raise ValueError(f"Routine '{routine_name}' is not shown in the UI")
        if command not in ROUTINE_COMMANDS:
            raise ValueError(
                f"Unknown routine command '{command}'. Use one of "
                f"{', '.join(ROUTINE_COMMANDS)}"
            )
        client = self._runtime_api_client
        if client is None:
            raise RuntimeError("The routine controls are not ready")
        if not client.client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("The Monitor is not available")
        kwargs: Dict[str, Any] = {"routine_name": routine_name}
        if command == "abort" and reason:
            kwargs["reason"] = reason
        request = ExecuteMethod.Request()
        request.name = f"{command}_routine"
        request.kwargs_json = json.dumps(kwargs)
        response = client.send_request(request)
        if response is None:
            raise RuntimeError("The Monitor did not answer")
        if response.success:
            return True, response.response_json
        return False, response.error_msg

    def _on_routine_state(self, routine_name: str, msg: String) -> None:
        """Keep a routine's newest state and tell whoever is following it"""
        try:
            state = json.loads(msg.data)
        except json.JSONDecodeError:
            get_logger(self.node_name).error(
                f"Unreadable state for routine '{routine_name}': {msg.data}"
            )
            return
        self._routine_states[routine_name] = (state, time.monotonic())
        for listener in list(self._routine_listeners.get(routine_name, ())):
            try:
                listener()
            except Exception:
                pass

    def _follow_routines(self) -> None:
        """Subscribe to each routine's state and reach the Monitor to control it"""
        if not self.config.routines:
            return
        self._runtime_api_client = base_clients.ServiceClientHandler(
            client_node=self,
            srv_type=ExecuteMethod,
            srv_name=Monitor.RUNTIME_API_SERVICE,
        )
        # Latched on the Monitor's side, so the current state arrives on
        # subscribing, not at the routine's next transition
        qos = QoSConfig(durability=DurabilityPolicy.TRANSIENT_LOCAL, queue_size=1)
        for name in self.config.routines:
            self._routine_subscriptions.append(
                self.create_subscription(
                    String,
                    f"routine/{name}/state",
                    lambda msg, name=name: self._on_routine_state(name, msg),
                    qos.to_ros(),
                )
            )

    def _stop_following_routines(self) -> None:
        for subscription in self._routine_subscriptions:
            self.destroy_subscription(subscription)
        self._routine_subscriptions.clear()
        if self._runtime_api_client is not None:
            self.destroy_client(self._runtime_api_client.client)
            self._runtime_api_client = None

    def _notify_output_listeners(self, topic_name: str) -> None:
        """Fan out a new message on ``topic_name`` to its registered listeners."""
        for listener in list(self._output_listeners.get(topic_name, ())):
            try:
                listener()
            except Exception:
                pass

    def add_output_listener(
        self, topic_name: str, listener: Callable[[], None]
    ) -> bool:
        """Register a zero-arg ``listener`` fired on every message received on
        an output topic.

        :return: ``False`` if the output topic has no callback.
        """
        callback = self.callbacks.get(topic_name)
        if callback is None:
            return False
        listeners = self._output_listeners.setdefault(topic_name, set())
        if not listeners:
            # First listener for this topic: wire the callback's message hook.
            callback.on_callback_execute(
                lambda **_: self._notify_output_listeners(topic_name),
                get_processed=False,
            )
        listeners.add(listener)
        return True

    def remove_output_listener(
        self, topic_name: str, listener: Callable[[], None]
    ) -> None:
        """Remove a previously registered output message listener."""
        listeners = self._output_listeners.get(topic_name)
        if not listeners:
            return
        listeners.discard(listener)
        if not listeners:
            # No listeners left: unwire the callback's message hook.
            callback = self.callbacks.get(topic_name)
            if callback is not None:
                callback.on_callback_execute(None)

    @property
    def _client_inputs_json(self) -> str:
        """Serialize service clients configs

        :return: serialized_clients_configs
        :rtype: str
        """
        serialized_srv_clients_configs = []
        for client_config in self._srv_client_inputs:
            # Parse the interface package name
            service_module = client_config.srv_type.__module__.split(".srv")[0]
            # Get the service name
            service_type = client_config.srv_type.__name__
            config_dict = {
                "service_module": service_module,
                "service_type": service_type,
                "service_name": client_config.name,
            }
            serialized_srv_clients_configs.append(json.dumps(config_dict))

        # Serialize action clients (if any)
        serialized_action_clients_configs = []
        for client_config in self._action_client_inputs:
            # Parse the interface package name
            action_module = client_config.action_type.__module__.split(".action")[0]
            # Get the service name
            action_type = client_config.action_type.__name__
            config_dict = {
                "action_module": action_module,
                "action_type": action_type,
                "action_name": client_config.name,
            }
            serialized_action_clients_configs.append(json.dumps(config_dict))
        clients_dict = {
            "services": serialized_srv_clients_configs,
            "actions": serialized_action_clients_configs,
        }

        return json.dumps(clients_dict)

    @_client_inputs_json.setter
    def _client_inputs_json(self, clients_json: str):
        """Parse ServiceClientConfig and ActionClientConfig from serialized configs

        :param clients_json: Serialized configs
        :type clients_json: str
        """
        all_clients_serialized = json.loads(clients_json)
        self._srv_client_inputs = []
        for client_serialized in all_clients_serialized["services"]:
            client_dict: dict = json.loads(client_serialized)
            try:
                # Get the service name and module name
                module_name = client_dict.get("service_module")
                service_type_name = client_dict.get("service_type")
                name = client_dict.get("service_name")

                # Import the service class
                module = importlib.import_module(f"{module_name}.srv")
                service_type = getattr(module, service_type_name)

                # Re-create the service config
                service_config = ServiceClientConfig(srv_type=service_type, name=name)
                self._srv_client_inputs.append(service_config)

            except Exception as e:
                get_logger(self.node_name).warning(
                    f"Error parsing service clients inputs: {e}"
                )

        self._action_client_inputs = []
        for client_serialized in all_clients_serialized["actions"]:
            client_dict: dict = json.loads(client_serialized)
            try:
                # Get the service name and module name
                module_name = client_dict.get("action_module")
                action_type_name = client_dict.get("action_type")
                name = client_dict.get("action_name")

                # Import the service class
                module = importlib.import_module(f"{module_name}.action")
                action_type = getattr(module, action_type_name)

                # Re-create the service config
                action_config = ActionClientConfig(action_type=action_type, name=name)
                self._action_client_inputs.append(action_config)

            except Exception as e:
                get_logger(self.node_name).warning(
                    f"Error parsing action clients inputs: {e}"
                )

    def custom_on_activate(self):
        """Custom activation configuration"""
        # Setup settings updater clients
        if self.config.components:
            for component_name in self.config.components:
                self._update_parameters_srv_client[component_name] = (
                    base_clients.ServiceClientHandler(
                        client_node=self,
                        srv_type=ChangeParameters,
                        srv_name=f"{component_name}/update_config_parameters",
                    )
                )

        # Initialize all input service clients (if any)
        for inp in self._srv_client_inputs:
            self._ros_service_clients[inp.name] = base_clients.ServiceClientHandler(
                client_node=self, config=inp
            )

        # Initialize all input action clients (if any)
        for inp in self._action_client_inputs:
            self._ros_action_clients[inp.name] = base_clients.ActionClientHandler(
                client_node=self,
                # Do not allow the UI to cancel a goal on feedback timeout
                config=evolve(inp, cancel_on_feedback_timeout=False),
            )

        self._follow_routines()

        return super().custom_on_activate()

    def custom_on_deactivate(self):
        """Custom deactivation configuration"""
        for inp in self._update_parameters_srv_client.values():
            if inp.client is not None:
                self.destroy_client(inp.client)

        for handler in self._ros_service_clients.values():
            self.destroy_client(handler.client)
        # Action clients are waitables, which destroy_client ignores
        for handler in self._ros_action_clients.values():
            handler.client.destroy()
        # Recreated on activation. Until then the API reports them as not ready
        self._ros_service_clients.clear()
        self._ros_action_clients.clear()
        self._stop_following_routines()

        return super().custom_on_deactivate()

    def update_configs(self, new_configs: Dict):
        self.get_logger().debug("Updating configs")
        component_name = new_configs.pop("component_name")

        srv_request = ChangeParameters.Request()
        srv_request.names = list(new_configs.keys())
        srv_request.values = list(new_configs.values())
        srv_request.keep_alive = False  # restart component

        result = self._update_parameters_srv_client[component_name].send_request(
            req_msg=srv_request
        )
        return result

    def send_srv_call(self, srv_call_data: Dict) -> Any:
        """Call a declared service client and return the raw ROS response.

        ``srv_call_data`` must contain ``srv_name``; the remaining keys are the
        request fields. The raw ROS response object or None is returned.

        :param srv_call_data: ``{"srv_name": <name>, **request_fields}``.
        :raises RuntimeError: If the service client is not ready, or no server
            for the service is available.
        :raises ValueError: If a request field cannot be set from its value.
        :return: The raw ROS response message, or ``None``.
        """
        srv_name = srv_call_data.pop("srv_name")
        client = self._ros_service_clients.get(srv_name)
        if client is None:
            raise RuntimeError(f"Service client '{srv_name}' is not ready")
        # short timeout to make sure that clients exist if requested
        # close to init
        if not client.client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"Service '{srv_name}' is not available")
        request = supported_types.set_ros_msg_from_dict(
            client.config.srv_type.Request, srv_call_data
        )
        self._stamp_unset_headers(request)
        return client.send_request(request)

    def send_action_goal(self, action_goal_data: Dict) -> Optional[bool]:
        """Send a goal to a declared action client.

        ``action_goal_data`` must contain ``action_name``; the remaining keys
        are the goal fields.

        :param action_goal_data: ``{"action_name": <name>, **goal_fields}``.
        :raises RuntimeError: If the action client is not ready, or no server
            for the action is available.
        :raises GoalInProgressError: If the previous goal is still running.
        :raises ValueError: If a goal field cannot be set from its value.
        :return: True if the goal was accepted by the action server.
        """
        action_name = action_goal_data.pop("action_name")
        client = self._ros_action_clients.get(action_name)
        if client is None:
            raise RuntimeError(f"Action client '{action_name}' is not ready")
        if not client.client.wait_for_server(timeout_sec=1.0):
            raise RuntimeError(f"Action server '{action_name}' is not available")
        # Check if an action is running
        if (
            client.goal_accepted
            and not client.action_returned
            and not client._feedback_timeout
        ):
            raise GoalInProgressError(
                f"Action '{action_name}' is still running a goal. Cancel it first"
            )
        goal = supported_types.set_ros_msg_from_dict(
            client.config.action_type.Goal, action_goal_data
        )
        self._stamp_unset_headers(goal)
        return client.send_request(goal, wait_until_first_feedback=False)

    def cancel_action(self, action_name: str) -> Tuple[bool, str]:
        """Cancel the ongoing goal of a declared action client.

        :param action_name: Action name.
        :raises RuntimeError: If the action client is not ready.
        :return: ``(cancelled, message)``.
        """
        client = self._ros_action_clients.get(action_name)
        if client is None:
            raise RuntimeError(f"Action client '{action_name}' is not ready")
        return client.cancel_request()

    def _stamp_unset_headers(self, msg: Any) -> None:
        """Stamp the headers a client left unset with the node's time now, at
        any depth, since a client cannot know ROS time"""
        stamp_unset_headers(msg, self.get_clock().now().to_msg())

    def publish_data(self, data: Dict) -> int:
        """Publish a message on a declared input topic from a field dict.

        ``data`` must contain ``topic_name``; the remaining keys are message
        fields matching the topic's ROS message schema (as advertised by the
        API discovery document)

        :param data: ``{"topic_name": <name>, **message_fields}``.
        :raises RuntimeError: If the publisher for the topic is not ready.
        :raises ValueError: If the fields cannot be converted to the message.
        :return: The current number of subscribers on the topic.
        """
        topic_name = data.pop("topic_name")
        data.pop("topic_type", None)  # type comes from the declared publisher
        publisher = self.publishers_dict.get(topic_name)
        if publisher is None or publisher._publisher is None:
            raise RuntimeError(f"Publisher for input topic '{topic_name}' is not ready")
        try:
            msg = supported_types.set_ros_msg_from_dict(
                publisher.output_topic.ros_msg_type, data
            )
        except Exception as e:
            raise ValueError(
                f"Cannot build a {publisher.output_topic.msg_type.__name__} "
                f"message from {data}: {e}"
            ) from e
        self._stamp_unset_headers(msg)
        publisher._publisher.publish(msg)
        return publisher._publisher.get_subscription_count()

    def publish_audio(self, topic_name: str, audio_b64: str) -> int:
        """Publish base64-encoded audio to a declared Audio input topic.

        :param topic_name: Name of a declared Audio input topic.
        :param audio_b64: Base64-encoded audio bytes.
        :raises RuntimeError: If the publisher for the topic is not ready.
        :return: The current number of subscribers on the topic.
        """
        publisher = self.publishers_dict.get(topic_name)
        if publisher is None or publisher._publisher is None:
            raise RuntimeError(f"Publisher for input topic '{topic_name}' is not ready")
        publisher.publish(output=audio_b64)
        return publisher._publisher.get_subscription_count()

    def _execution_step(self):
        """
        Main execution of the component, executed at each timer tick with rate 'loop_rate' from config
        """
        pass
