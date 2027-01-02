import inspect
from enum import IntEnum as BaseIntEnum
from functools import wraps
import json
import contextlib
from shutil import which
from typing import Any, Callable, Iterable, List, Union, TypeVar, Optional, Dict, Tuple
from typing import get_args, get_origin

from rclpy.action import ActionClient, ActionServer
from rclpy.node import Node
from rclpy.utilities import ok as rclpy_is_ok
from rclpy.lifecycle import Node as LifecycleNode
from launch import LaunchContext
from launch.actions import OpaqueFunction

# NOTE: InvalidHandle is raised when an entity is used after it was destroyed, which is what a
# component that deactivates or restarts does to the timers and subscriptions
# its executor is waiting on. Imported here once, as rclpy moved it between
# distributions
try:  # iron and later
    from rclpy.exceptions import InvalidHandle
except ImportError:  # humble
    from rclpy.handle import InvalidHandle
import os
import logging


# Get ROS distro
__installed_distro = os.environ.get("ROS_DISTRO", "").lower()

try:
    if __installed_distro in ["humble", "galactic", "foxy"]:
        # Get some_action_type for older distributions
        from launch.some_actions_type import SomeActionsType as SomeEntitiesType
    else:
        from launch.some_entities_type import SomeEntitiesType
except ModuleNotFoundError as e:
    raise ModuleNotFoundError(
        "Could not determine correct ROS version. Make sure ROS_DISTRO variable is set and ROS_DISTRO is >= `humble`"
    ) from e


# logger for utils
logger = logging.getLogger("Sugarcoat")


# Define a generic type variable for topic message types
MsgT = TypeVar("MsgT")


# The return contract for every action: (success, message). The message carries a
# result when the action succeeded and an error when it failed, and may hold JSON
# if the action needs to return something structured.
ActionReturnType = Tuple[bool, str]

# Deprecated spelling of `ActionReturnType`. Kept so existing recipes keep
# importing and annotating
ActionResult = ActionReturnType

# Spellings of the contract that reach this as text
_ACTION_RETURN_TEXT = frozenset({
    "ActionReturnType",
    "ActionResult",
    "Tuple[bool,str]",
    "tuple[bool,str]",
    "typing.Tuple[bool,str]",
})


def _promises_action_return(annotation: Any) -> bool:
    """Whether a return annotation promises the (bool, str) contract.

    Read by shape rather than by spelling: `Tuple[bool, str]`, the builtin
    `tuple[bool, str]` and the `ActionReturnType` alias are three ways of
    writing one type, and they are not equal to each other. Comparing against a
    list of spellings rejected the builtin form, which is the one a modern
    codebase writes.

    :param annotation: The return annotation, as a type or as text
    :rtype: bool
    """
    if isinstance(annotation, str):
        return "".join(annotation.split()) in _ACTION_RETURN_TEXT
    return get_origin(annotation) is tuple and get_args(annotation) == (bool, str)


def _validate_action_return(func: Callable, decorator_name: str) -> None:
    """Reject an action whose signature does not promise the (bool, str) contract.

    Checked once, at decoration time, so a component that does not follow the
    contract fails at import rather than halfway through a mission.

    :param func: The decorated method
    :param decorator_name: Decorator name, for the error message
    :raises TypeError: If the return annotation is missing or not Tuple[bool, str]
    """
    return_type = inspect.signature(func).return_annotation
    if _promises_action_return(return_type):
        return
    raise TypeError(
        f"Method '{func.__name__}' cannot have '@{decorator_name}'. Actions must be "
        f"annotated to return 'Tuple[bool, str]', where the bool reports success or "
        f"failure and the string carries a result or an error message. Got "
        f"'{return_type}'."
    )


def parse_action_result(value: Any, action_name: str) -> ActionReturnType:
    """Coerce an action's return value into the (success, message) contract.

    The single runtime enforcement point, so a return that does not follow the
    contract is reported once and treated as a **failure**. Failing closed
    matters here: every consumer used to test truthiness, and a malformed value
    is truthy, so the alternative is silently reporting success.

    :param value: Whatever the action returned
    :param action_name: Action name, for the error message
    :return: The validated (success, message) pair
    :rtype: ActionReturnType
    """
    if (
        isinstance(value, tuple)
        and len(value) == 2
        and isinstance(value[0], bool)
        and isinstance(value[1], str)
    ):
        return value
    error = (
        f"Action '{action_name}' returned {value!r}, which does not follow the "
        "(bool, str) action contract. Treating it as a failure."
    )
    logger.error(error)
    return False, error


class IncompatibleSetup(Exception):
    """Exception raised when a component is configured with incompatible parameter values"""

    pass


class InvalidAction(Exception):
    """Exception raised when an Action is invalid or configured with incompatible values"""

    pass


class MissingActionArgument(Exception):
    """Raised when an argument read from a topic has no value at dispatch time

    Unlike InvalidAction this is not a recipe error: the action is well formed,
    the data it needs has simply not arrived yet.
    """

    pass


class IntEnum(BaseIntEnum):
    """
    Extends enum.IntEnum class with methods to get all integer values and get enum value corresponding to given int value
    """

    @classmethod
    def get_enum(cls, __value: int) -> Union[int, None]:
        """
        Get Enum members equal to given values

        :param __value: Reference value
        :type __value: int
        :return: Enum value
        :rtype: int | None
        """
        for enum_member in cls:
            if enum_member.value == __value:
                return enum_member
        return None

    @classmethod
    def values(cls):
        """
        Get all enum values
        """
        return [member.value for member in cls]


def action_handler(function: Callable):
    """
    Decorator for components action handlers
    Verifies that the return type is a ros launch some_entities_type required for event handling

    :param function:
    :type function: Callable
    """

    @wraps(function)
    def _wrapper(*args, **kwargs):
        """_wrapper.
        :param a:
        :param kw:
        """
        return_type = inspect.signature(function).return_annotation
        if return_type is not SomeEntitiesType and return_type != "SomeEntitiesType":
            raise TypeError(
                f"Action handlers must return launch event handlers 'launch.some_entities_type.SomeEntitiesType'. Method '{function.__name__}' cannot have '@action_handler' decorator"
            )

        return function(*args, **kwargs)

    return _wrapper


def component_action(
    function: Optional[Callable] = None,
    description: Optional[Dict] = None,
    active: bool = False,
):
    """
    Decorator for components actions
    Verifies that the function is a valid Component method and that the Component is active.

    Actions must be annotated to return `Tuple[bool, str]`: the bool reports
    success or failure, the string carries a result on success or an error
    message on failure. The string may hold JSON if the action needs to return
    something structured.

    Can be used as:
        @component_action
        @component_action(description="...", active=True)

    :param function:
    :type function: Callable
    :param description:
    :type description: str
    :param active:
    :type active: bool
    """

    def _decorator(func: Callable):
        _validate_action_return(func, "component_action")

        @wraps(func)
        def _wrapper(*args, **kwargs):
            if not args:
                raise TypeError(f"'{func.__name__}' is not a valid Component method")

            self = args[0]
            if not isinstance(self, LifecycleNode):
                raise TypeError(f"'{func.__name__}' is not a valid Component method")

            # Check Component is active
            if rclpy_is_ok() and hasattr(self, "_state_machine"):
                # check for active flag and if the flag is True, check lifecycle_state is 3 i.e. active
                if not active or self._state_machine.current_state[1] == "active":
                    return func(*args, **kwargs)
                # NOTE: these guard paths report a failure rather than returning
                # None, so a caller cannot mistake 'the action never ran' for
                # 'the action ran and did nothing'
                error = (
                    f"Cannot use component action method '{func.__name__}' without "
                    "activating the Component"
                )
            else:
                error = (
                    f"Cannot use component action method '{func.__name__}' without "
                    "initializing rclpy and the Component"
                )
            logger.error(error)
            return False, error

        _wrapper.__name__ = func.__name__
        # Use the provided description or the function's docstring as the action description
        _wrapper._action_description = (
            json.dumps(description)
            if description is not None
            else (func.__doc__ or "").strip()
        )

        return _wrapper

    # Handle both @component_action and @component_action(...)
    if function is not None:
        return _decorator(function)
    return _decorator


def component_fallback(
    function: Optional[Callable] = None, description: Optional[Dict] = None
):
    """
    Decorator for components fallback methods
    Verifies that rcply is initialized and component is configured or active

    Can be used as:
        @component_fallback
        @component_fallback(description="...")

    :param function:
    :type function: Callable
    """

    def _decorator(func: Callable):
        _validate_action_return(func, "component_fallback")

        @wraps(func)
        def _wrapper(*args, **kwargs):
            """_wrapper.
            :param a:
            :param kw:
            """
            if not args:
                raise TypeError(f"'{func.__name__}' is not a valid Component method")

            self = args[0]
            if not isinstance(self, LifecycleNode):
                raise TypeError(f"'{func.__name__}' is not a valid Component method")

            # Check Component is active
            if rclpy_is_ok() and hasattr(self, "_state_machine"):
                if self._state_machine.current_state[1] in [
                    "active",
                    "inactive",
                    "activating",
                ]:
                    return func(*args, **kwargs)
                # NOTE: these guard paths report a failure rather than returning
                # None, so the fallback ladder cannot mistake 'never ran' for
                # 'ran and recovered'
                error = (
                    f"{self._state_machine.current_state[1]} Cannot use component "
                    f"fallback method '{func.__name__}' without activating or "
                    "configuring the Component"
                )
            else:
                error = (
                    f"Cannot use component fallback method '{func.__name__}' without "
                    "initializing rclpy and the Component"
                )
            logger.error(error)
            return False, error

        _wrapper.__name__ = func.__name__
        # Use the provided description or the function's docstring as the action description
        _wrapper._action_description = (
            json.dumps(description)
            if description is not None
            else (func.__doc__ or "").strip()
        )

        return _wrapper

    # Handle both @component_fallback and @component_fallback(...)
    if function is not None:
        return _decorator(function)
    return _decorator


def launch_action(function: Callable):
    """
    Decorator to add LaunchCotext to a method to be used as a ros launch action

    :param function:
    :type function: Callable
    """

    @wraps(function)
    def _wrapper(*args, **kwargs):
        """_wrapper.
        :param a:
        :param kw:
        """

        def new_function(_: LaunchContext, *args, **kwargs):
            return function(*args, **kwargs)

        return OpaqueFunction(function=new_function, args=args, kwargs=kwargs)

    function_parameters = inspect.signature(function).parameters
    new_parameters = list(function_parameters.values())
    new_parameters.insert(
        0,
        inspect.Parameter(
            "context",
            kind=inspect.Parameter.POSITIONAL_ONLY,
            annotation=LaunchContext,
        ),
    )
    _wrapper.__signature__ = inspect.signature(function).replace(
        parameters=new_parameters
    )
    return _wrapper


def log_srv(srv_callback: Callable):
    """
    Decorator for components service callback methods to log request/response of the service call

    :param srv_callback:
    :type srv_callback: Callable
    """

    @wraps(srv_callback)
    def _wrapper(*args, **kwargs):
        """_wrapper.
        :param a:
        :param kw:
        """
        self = args[0]
        parameters = inspect.signature(srv_callback).parameters
        self.get_logger().info(
            f"Got New Service Request: {parameters['request'].annotation}"
        )
        response = srv_callback(*args, **kwargs)
        self.get_logger().info(f"Service returned response: {response}")
        return response

    return _wrapper


def has_decorator(method: Callable, decorator_name: str):
    """Helper method to check if a callable is decorated with given decorator
    :param method:
    :type method: Callable
    :param decorator_name:
    :type decorator_name: str

    :rtype: bool
    """
    if decorator_name.startswith("@"):
        decorator_name = decorator_name[1:]

    decorators = [
        i.strip()
        for i in inspect.getsource(method).split("\n")
        if i.strip().startswith("@")
    ]
    target = f"@{decorator_name}"
    return any(d == target or d.startswith(f"{target}(") for d in decorators)


def get_methods_with_decorator(obj, decorator_name: str) -> List[str]:
    """Helper method to get all object method names decorated with given decorator
    :param obj:
    :type obj: Any
    :param decorator_name:
    :type decorator_name: str

    :rtype: List[str]
    """
    method_names = []
    for name, method in inspect.getmembers(obj.__class__, predicate=inspect.isfunction):
        if has_decorator(method, decorator_name):
            method_names.append(name)
    return method_names


def camel_to_snake_case(text: str) -> str:
    """
    Turns given string from camel case to snake case
    used to automatically assign names to ros services and actions from type names

    :param text: _description_
    :type text: str
    :return: _description_
    :rtype: str
    """
    result = ""
    for char in text:
        if char.isupper():
            result += "_" + char.lower()
        else:
            result += char
    return result.lstrip("_")


def destroy_action_entities(node: Node) -> None:
    """Destroy the action servers and action clients still on a node.

    rclpy's `destroy_node` destroys a node's publishers, subscriptions,
    services, clients and timers, but not its waitables, which is what action
    servers and clients are. One left alive keeps serving its action by name
    for as long as the process lives, and keeps the node's handle in use, so a
    client looking for that action can send its goal there, where nothing
    answers any more.

    Called by a node about to be destroyed. Only what is still registered on
    the node is destroyed, since destroying an action server or client a second
    time raises: a component deactivated earlier has already destroyed its own.

    :param node: The node about to be destroyed
    :type node: Node
    """
    for waitable in list(node.waitables):
        if not isinstance(waitable, (ActionServer, ActionClient)):
            continue
        try:
            waitable.destroy()
        except Exception as e:
            logger.error(
                f"Failed to destroy an action entity of node '{node.get_name()}': {e}"
            )


def check_cpus(cpus: Optional[Iterable[int]], owner: str) -> Optional[List[int]]:
    """Validate a list of CPU cores to run something on.

    :param cpus: Core numbers, or ``None`` for no placement
    :param owner: What asks for them, for the error message
    :raises ValueError: If ``cpus`` is not a non-empty list of core numbers
    :return: The cores, sorted and distinct, or ``None``
    """
    if cpus is None:
        return None
    values = list(cpus)
    if not values or any(
        isinstance(c, bool) or not isinstance(c, int) or c < 0 for c in values
    ):
        raise ValueError(
            f"{owner}: cpus must be a non-empty list of core numbers, such as "
            f"[4] or [4, 5]; got {cpus!r}"
        )
    return sorted(set(values))


def cpus_launch_prefix(cpus: Optional[List[int]], owner: str) -> Optional[str]:
    """Launch prefix that starts a process on ``cpus``.

    :param cpus: Cores from `check_cpus`, or ``None``
    :param owner: What asks for them, for the warning
    :return: A ``taskset`` prefix, or ``None`` when there is nothing to place or
        ``taskset`` is not installed
    """
    if not cpus:
        return None
    if which("taskset") is None:
        logger.warning(
            f"{owner} asks for CPUs {cpus}, but 'taskset' is not installed "
            "(util-linux), so its processes run on the launcher's CPUs."
        )
        return None
    return "taskset -c " + ",".join(str(c) for c in cpus)


@contextlib.contextmanager
def run_on_cpus(cpus: Optional[List[int]], owner: str):
    """Run the block with the calling thread on ``cpus``.

    CPU affinity belongs to a thread, and every thread or process it starts
    inherits it.

    :param cpus: Cores from `check_cpus`, or ``None`` to change nothing
    :param owner: What asks for them, for the warning
    """
    previous = None
    if cpus:
        try:
            previous = os.sched_getaffinity(0)
            os.sched_setaffinity(0, cpus)
        except (AttributeError, OSError, ValueError) as e:
            previous = None
            logger.warning(
                f"{owner} cannot run on CPUs {cpus}: {e}. "
                "It runs on the launcher's CPUs instead."
            )
    try:
        yield
    finally:
        if previous is not None:
            os.sched_setaffinity(0, previous)
