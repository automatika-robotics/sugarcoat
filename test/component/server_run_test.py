import time
import unittest
from threading import Event as threadingEvent
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from tf2_msgs.action import LookupTransform
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from automatika_ros_sugar.srv import ExecuteMethod

from ros_sugar.core import BaseComponent, Event
from ros_sugar import Launcher
from ros_sugar.config import ComponentRunType
from ros_sugar import actions
from ros_sugar.io import Topic

# Dummy service type for testing
from nav_msgs.srv import SetMap

# Threading Events
execution_service_py_event = threadingEvent()

#: Goals the action server component started executing, by count
started_goals = []


class ChildComponent(BaseComponent):
    """Child component to test component action"""

    def __init__(
        self,
        component_name,
        inputs=None,
        outputs=None,
        config=None,
        config_file=None,
        callback_group=None,
        fallbacks=None,
        main_action_type=None,
        main_srv_type=None,
        **kwargs,
    ):
        super().__init__(
            component_name,
            inputs,
            outputs,
            config,
            config_file,
            callback_group,
            fallbacks,
            main_action_type,
            main_srv_type,
            **kwargs,
        )
        self.service_type = SetMap

    def main_service_callback(self, _, response):
        global execution_service_py_event
        execution_service_py_event.set()
        return response


class CountingComponent(BaseComponent):
    """Counts slowly, so a goal is still ongoing when the next one arrives.

    tf2_msgs/LookupTransform is the action type only because it ships with
    tf2_ros, a declared dependency. The count travels as text in `target_frame`,
    and doubles as the goal's identity in `started_goals`.
    """

    def __init__(self, component_name, **kwargs):
        super().__init__(component_name, **kwargs)
        self.action_type = LookupTransform
        self.main_action_name = f"{component_name}/count"
        self.run_type = ComponentRunType.ACTION_SERVER

    def _execution_step(self):
        pass

    def main_action_callback(self, goal_handle):
        count = int(goal_handle.request.target_frame)
        started_goals.append(count)
        result = LookupTransform.Result()
        result.error.error_string = str(count)
        for _ in range(count):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                break
            time.sleep(0.05)
        else:
            goal_handle.succeed()
        # Cleaning up, with the goal over and its result not returned yet
        time.sleep(0.05)
        # A count of 0 stands for a component that returns no result
        return result if count else None


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    # Component publishing to the event topic
    component = ChildComponent(component_name="server_test_component")

    component.loop_rate = 10.0  # Hz
    component.run_type = ComponentRunType.SERVER

    # health status topic
    status_topic = Topic(
        name="server_test_component/status", msg_type="ComponentStatus"
    )

    # Dummy event to send an automatic service call to the component main service post launch
    event_on_health_status = Event(status_topic, handle_once=True)
    srv_call = actions.send_srv_request(
        srv_name="server_test_component/set_map",
        srv_request_msg=SetMap.Request(),
        srv_type=SetMap,
    )

    launcher = Launcher()

    launcher.add_pkg(
        # Named apart from the counters of the other modules: they share one
        # process and one ROS domain, and a component stays in the graph by
        # name after its launch ends. The Monitor takes a component it finds
        # there as up, so it could act on the one nothing answers any more
        components=[component, CountingComponent(component_name="server_counter")],
        events_actions={event_on_health_status: srv_call},
        multiprocessing=False,
        ros_log_level="debug",
        rclpy_log_level="debug",
    )

    # Setup launch description without bringup for testing
    launcher.setup_launch_description()

    # Add ready for test action
    launcher._description.add_action(launch_testing.actions.ReadyToTest())

    # Return the launcher description for launch_testing
    return launcher._description


class TestActions(unittest.TestCase):
    """Tests that Component runtype SERVER works correctly"""

    wait_time = 10.0  # seconds

    def test_server_component(cls):
        global execution_service_py_event
        assert execution_service_py_event.wait(
            cls.wait_time
        ), "Server component did not run correctly"


class TestActionServer(unittest.TestCase):
    """Tests that 'cancel_main_action' cancels the ongoing goal of a Component
    with runtype ACTION_SERVER for any caller.

    The server takes one goal at a time, so a goal is only ever sent once the
    previous one has ended.
    """

    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.Context()
        cls.context.init()
        cls.node = rclpy.create_node("action_server_client", context=cls.context)
        cls.executor = rclpy.executors.SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.node)
        cls.client = ActionClient(cls.node, LookupTransform, "server_counter/count")
        cls.cancel = cls.node.create_client(
            Trigger, "server_counter/cancel_main_action"
        )
        cls.execute = cls.node.create_client(
            ExecuteMethod, "server_counter/execute_method"
        )
        assert cls.client.wait_for_server(timeout_sec=30.0), "no action server"
        assert cls.cancel.wait_for_service(timeout_sec=30.0), "no cancel service"
        assert cls.execute.wait_for_service(timeout_sec=30.0), "no method service"

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        cls.context.try_shutdown()

    def setUp(self):
        started_goals.clear()
        #: Result of the goal this test sent last
        self.result = None

    def tearDown(self):
        # A goal left running by a failed test is canceled here, not carried
        # into the next test
        if self.result is not None and not self.result.done():
            self.cancel_ongoing()
            self.wait(self.result)

    def wait(self, future, timeout: float = 15.0):
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=timeout, executor=self.executor
        )
        assert future.done(), "timed out"
        return future.result()

    def send(self, count: int):
        """Sends a goal and returns its result future"""
        assert self.result is None or self.result.done(), "a goal is still ongoing"
        goal = LookupTransform.Goal(target_frame=str(count))
        handle = self.wait(self.client.send_goal_async(goal))
        assert handle.accepted, f"goal {count} was rejected"
        self.result = handle.get_result_async()
        return self.result

    def wait_until_started(self, count: int):
        deadline = time.time() + 15.0
        while count not in started_goals and time.time() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
        assert count in started_goals, f"goal {count} never started"

    def cancel_ongoing(self) -> Trigger.Response:
        return self.wait(self.cancel.call_async(Trigger.Request()))

    def test_the_cancel_service_cancels_the_ongoing_goal(self):
        result = self.send(200)
        self.wait_until_started(200)

        response = self.cancel_ongoing()
        assert response.success, response.message
        # Canceled through the regular path, so its own client sees it canceled
        assert self.wait(result).status == GoalStatus.STATUS_CANCELED

        # Once canceled, the server takes the next goal
        assert self.wait(self.send(2)).status == GoalStatus.STATUS_SUCCEEDED

    def test_the_client_gets_the_result_the_callback_returns(self):
        """Not the empty one rclpy 7.1.8 and 7.1.9 send when the goal ends"""
        done = self.wait(self.send(3))
        assert done.status == GoalStatus.STATUS_SUCCEEDED
        assert done.result.error.error_string == "3"

        canceled = self.send(201)
        self.wait_until_started(201)
        assert self.cancel_ongoing().success
        canceled = self.wait(canceled)
        assert canceled.status == GoalStatus.STATUS_CANCELED
        assert canceled.result.error.error_string == "201"

    def test_a_callback_that_returns_nothing_still_answers_the_client(self):
        done = self.wait(self.send(0))
        assert done.status == GoalStatus.STATUS_SUCCEEDED
        assert done.result == LookupTransform.Result()

        # The server is still there for the next goal
        assert self.wait(self.send(4)).result.error.error_string == "4"

    def test_cancelling_twice_says_the_goal_is_already_stopping(self):
        """Between a goal being cancelled and its callback returning, the server
        still refuses new goals. Answering "nothing to cancel" there told the
        caller the opposite of what the goal callback was doing"""
        result = self.send(200)
        self.wait_until_started(200)
        assert self.cancel_ongoing().success

        # The window: cancelled, not finished. Whether it is still open by now
        # is a race, so any of the three answers is fine - as long as asking
        # again never reports a failure
        second = self.cancel_ongoing()
        assert self.wait(result).status == GoalStatus.STATUS_CANCELED
        assert second.success, second.message

    def test_the_cancel_is_reachable_as_a_component_action(self):
        """The same operation by name, which is how an event, a routine step,
        the API, the UI and an LLM tool reach everything else a component does"""
        result = self.send(200)
        self.wait_until_started(200)

        response = self.wait(
            self.execute.call_async(ExecuteMethod.Request(name="cancel_main_goal"))
        )

        assert response.success, response.error_msg
        assert self.wait(result).status == GoalStatus.STATUS_CANCELED

    def test_nothing_to_cancel_is_what_the_caller_asked_for(self):
        """The caller wants no goal running, and none is. A routine step that
        stops a component must not fail because it had already stopped"""
        response = self.wait(
            self.execute.call_async(ExecuteMethod.Request(name="cancel_main_goal"))
        )

        assert response.success, response.error_msg
        assert "No ongoing goal" in response.response_json

    def test_canceling_with_no_ongoing_goal_says_so(self):
        """Reported, but as a success: what was asked for is already true"""
        response = self.cancel_ongoing()
        assert response.success
        assert "No ongoing goal" in response.message
