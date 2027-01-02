"""ROS Publishers"""

from rclpy.clock import Clock, ClockType
from typing import Any, Callable, Optional, Union, List

from rclpy.logging import get_logger
from rclpy.publisher import Publisher as ROSPublisher

from . import utils
from .ipc import ExternalProcessorClient


class Publisher:
    """Publisher."""

    def __init__(self, output_topic, node_name: str = "") -> None:
        """__init__.

        :param input_topic:
        :type topic: Input
        :rtype: None
        """

        self.output_topic = output_topic

        # Node name can be changed to a node that the callback is executed in
        # at the time of setting subscriber using set_node_name
        self.node_name: str = node_name

        self._publisher: Optional[ROSPublisher] = None
        # Clock of the owning node, so stamps follow use_sim_time
        self._clock: Optional[Clock] = None
        self._pre_processors: Optional[
            List[Union[Callable, ExternalProcessorClient]]
        ] = None

    def set_node_name(self, node_name: str) -> None:
        """Set node name.

        :param node_name:
        :type node_name: str
        :rtype: None
        """
        self.node_name = node_name

    def set_publisher(
        self, publisher: ROSPublisher, clock: Optional[Clock] = None
    ) -> None:
        """set_publisher.

        :param publisher: Publisher
        :param clock: Clock of the node owning the publisher, used to stamp
            messages. Without it a standalone ROS_TIME clock is used, which
            ignores use_sim_time
        :rtype: None
        """
        self._publisher = publisher
        if clock is not None:
            self._clock = clock

    def add_pre_processors(
        self, processors: List[Union[Callable, ExternalProcessorClient]]
    ):
        """Add a pre processor for publisher message

        :param method: Pre processor methods or clients calling them in the launcher process
        :type method: List[Union[Callable, ExternalProcessorClient]]
        """
        self._pre_processors = processors

    def _prepare_for_publish(self, output) -> Any:
        """Prepare the output for publishing by applying the pre-processors

        :return: Pre-processed output rerady for converting and publishing
        :rtype: Any
        """
        out_type = type(output)
        if self._pre_processors:
            for processor in self._pre_processors:
                pre_output = utils.run_external_processor(
                    self.node_name, self.output_topic.name, processor, output
                )
                # if any processor output is None, then dont publish
                if pre_output is None:
                    return None
                # type check processor output if incorrect, raise an error
                pre_output_type = type(pre_output)
                if out_type is not type(pre_output):
                    get_logger(self.node_name).warning(
                        f"The output produced by the component for topic {self.output_topic.name} is of type {out_type}. Got pre_processor output of type {pre_output_type}"
                    )
                # if all good, set output equal to post output
                output = pre_output
        return output

    def _to_msg(self, output, frame_id: Optional[str] = None, **kwargs) -> Any:
        """Convert a prepared output to the ROS message of the topic, with its
        header filled

        :return: The message, or None when the output cannot be converted
        :rtype: Any
        """
        msg = self.output_topic.msg_type.convert(output, **kwargs)
        if msg:
            if frame_id and not hasattr(msg, "header"):
                get_logger(self.node_name).debug(
                    f"Cannot add a header to non-stamped message of type '{type(msg)}'"
                )
            elif hasattr(msg, "header"):
                # Fill the message's own header, so a frame set by convert is kept
                if frame_id:
                    msg.header.frame_id = frame_id
                # Add stamp if not set by convert
                if kwargs.get("stamp") is None:
                    clock = self._clock or Clock(clock_type=ClockType.ROS_TIME)
                    msg.header.stamp = clock.now().to_msg()
        return msg

    def publish(
        self,
        output,
        frame_id: Optional[str] = None,
        **kwargs,
    ) -> None:
        """
        Publish using the publisher

        :param output: ROS message to publish
        :type output: Any
        """
        # Apply any output pre_processors sequentially before publishing, if defined
        if self._publisher is None:
            get_logger(self.node_name).error(
                f"No valid ROS2 publisher is available for topic {self.output_topic.name}.. Skipping message publishing"
            )
            return
        output = self._prepare_for_publish(output)
        if output is None:
            get_logger(self.node_name).error(
                f"No valid output found for topic {self.output_topic.name}.. Skipping message publishing"
            )
            return
        msg = self._to_msg(output, frame_id, **kwargs)
        if msg:
            self._publisher.publish(msg)
