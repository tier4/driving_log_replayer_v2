# Copyright (c) 2025 TIER IV.inc
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from __future__ import annotations

from collections import deque
import logging
from pathlib import Path
from typing import Any
from typing import TYPE_CHECKING

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
import numpy as np
import pandas as pd
from pyquaternion import Quaternion
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from rosbag2_py import ConverterOptions
from rosbag2_py import Reindexer
from rosbag2_py import SequentialReader
from rosbag2_py import SequentialWriter
from rosbag2_py import StorageOptions
from rosbag2_py import TopicMetadata
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Header
from tf2_ros import Buffer
from tf2_ros import Duration
from tf2_ros import TransformException

if TYPE_CHECKING:
    from collections.abc import Generator

    from builtin_interfaces.msg import Time as Stamp
    from nav_msgs.msg import Odometry
    from tier4_metric_msgs.msg import MetricArray

UNIT_MAP = {
    "nanosecond": 1e-9,
    "microsecond": 1e-6,
    "millisecond": 1e-3,
    "second": 1.0,
}


class DroppedMessagesError(RuntimeError):
    """Evaluation messages of the rosbag were lost before they could be evaluated."""


class RosBagManager:
    """
    A class to manage rosbag reading and writing.

    Responsible for following items:
        Reading messages from an input rosbag.
        Writing messages to an output rosbag.
        Managing a tf2 Buffer for transform lookups.
        Storing the latest localization kinematic state.
        Analyzing and processing time via Processing Time Checker.
    """

    TF = "/tf"
    TF_STATIC = "/tf_static"
    LOCALIZATION_KINEMATIC_STATE = "/localization/kinematic_state"
    PROCESSING_TIME_CHECKER_TOPIC = "/system/processing_time_checker/metrics"
    MAX_PENDING_MESSAGES = 100

    def __init__(
        self,
        bag_dir: str,
        output_bag_dir: str,
        storage_type: str,
        evaluation_topics: list[str],
        external_record_topics: list[TopicMetadata] | None = None,
    ) -> None:
        self._reader: SequentialReader
        self._writer: SequentialWriter
        self._writer_storage_options: StorageOptions
        self._evaluation_topics: list[str]
        self._topic_name2type: dict[str, str] = {}
        self._last_subscribed_timestamp_nanosec: int
        self._tf_buffer: Buffer
        self._localization_kinematic_state: Odometry | None
        self._node_processing_time: dict[
            str, dict[str, str]
        ] = {}  # node_name -> {node_name, header_timestamp}
        self._logger = logging.getLogger(__name__)

        converter_options = self._get_default_converter_options()

        # rosbag reader
        storage_options = self._get_storage_options(bag_dir, "")  # Automatically detect storage id
        self._reader = SequentialReader()
        self._reader.open(storage_options, converter_options)

        # rosbag writer
        self._writer_storage_options = self._get_storage_options(output_bag_dir, storage_type)
        self._writer = SequentialWriter()
        self._writer.open(self._writer_storage_options, converter_options)

        # writer preparation
        for topic_type in self._reader.get_all_topics_and_types():
            self._writer.create_topic(topic_type)
            self._topic_name2type[topic_type.name] = topic_type.type
        if external_record_topics is not None:
            for topic_type in external_record_topics:
                self._writer.create_topic(topic_type)

        self._evaluation_topics = evaluation_topics
        # evaluation messages read from the rosbag and the ones which were not yielded
        self._num_read = 0
        self._num_dropped_on_overflow = 0
        self._num_dropped_without_transform = 0
        self._num_remaining = 0
        self._tf_buffer = Buffer()
        self._localization_kinematic_state = None

    def _get_default_converter_options(self) -> ConverterOptions:
        """
        Get default converter options for rosbag reading and writing.

        Returns:
            ConverterOptions: The default converter options.

        """
        return ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        )

    def _get_storage_options(self, uri: str, storage_type: str) -> StorageOptions:
        """
        Get storage options for rosbag reading and writing.

        Args:
            uri (str): The URI of the storage.
            storage_type (str): The type of the storage.

        Returns:
            StorageOptions: The storage options.

        """
        return StorageOptions(
            uri=uri,
            storage_id=storage_type,
        )

    def __del__(self) -> None:
        """Destructor to clean up resources."""
        if hasattr(self, "_reader"):
            del self._reader
        if hasattr(self, "_writer"):
            del self._writer

    def get_tf_buffer(self) -> Buffer:
        """Get the TF buffer."""
        return self._tf_buffer

    def get_localization_kinematic_state(self) -> Odometry | None:
        """Get the latest localization kinematic state."""
        return self._localization_kinematic_state

    def get_last_subscribed_timestamp(self) -> int:
        """
        Get the last subscribed timestamp in nanoseconds.

        Returns:
            int: The last subscribed timestamp in nanoseconds.

        """
        if hasattr(self, "_last_subscribed_timestamp_nanosec"):
            return self._last_subscribed_timestamp_nanosec
        err_msg = "_last_subscribed_timestamp_nanosec is not set."
        raise AttributeError(err_msg)

    def read_messages(self, *, allow_future_tf: bool = True) -> Generator[str, Any, int]:  # noqa: C901, PLR0912
        """
        Read messages from the rosbag.

        Args:
            allow_future_tf (bool): Whether to allow future TF messages for evaluation topics. If True, messages for evaluation topics will be yielded only when the transform can be looked up, otherwise they will be stored in a pending queue and yielded when the transform can be looked up. If False, messages

        Yields:
            topic_name (str): The name of the topic.
            msg (Any): The deserialized message.
            subscribed_timestamp_nanosec (int): The subscribed timestamp in nanoseconds.

        Describe time representations.

        | Field                   | Type                             | Unit     | Representation            |
        |-------------------------|----------------------------------|----------|---------------------------|
        | msg.header.stamp        | builtin_interfaces.msg.Time      | none     | sec, nanosec (standard)   |
        | subscribed timestamp    | int                              | nanosec  | sec * 1e9 + nanosec       |
        | Clock.now().nanoseconds | int                              | nanosec  | sec * 1e9 + nanosec       |
        | nuscenes unix time      | int                              | microsec | sec * 1e6 + nanosec / 1e3 |

        """
        pending = deque()
        subscribed_timestamp_nanosec = 0
        while self._reader.has_next():
            topic_name, msg_bytes, subscribed_timestamp_nanosec = self._reader.read_next()
            self._writer.write(topic_name, msg_bytes, subscribed_timestamp_nanosec)
            msg = deserialize_message(msg_bytes, get_message(self._topic_name2type[topic_name]))

            # store for transform lookup
            if topic_name == self.TF_STATIC:
                for transform in msg.transforms:
                    self._tf_buffer.set_transform_static(transform, "rosbag_import")
            elif topic_name == self.TF:
                for transform in msg.transforms:
                    self._tf_buffer.set_transform(transform, "rosbag_import")

            # store for using topic and analysis
            elif topic_name == self.LOCALIZATION_KINEMATIC_STATE:
                self._localization_kinematic_state = msg
            elif topic_name == self.PROCESSING_TIME_CHECKER_TOPIC:
                self._append_processing_time_data(msg)

            # store for evaluation
            elif topic_name in self._evaluation_topics:
                self._num_read += 1
                if allow_future_tf:
                    pending.append((topic_name, msg, subscribed_timestamp_nanosec))
                    if len(pending) > self.MAX_PENDING_MESSAGES:
                        self._logger.warning(
                            "Pending queue exceeded maximum size. Oldest message will be dropped."
                        )
                        pending.popleft()
                        self._num_dropped_on_overflow += 1
                else:
                    yield topic_name, msg, subscribed_timestamp_nanosec

            # yield messages for evaluation if transform can be looked up, otherwise keep in pending
            if allow_future_tf:
                while pending:
                    p_topic_name, p_msg, p_subscribed_timestamp_nanosec = pending[0]
                    p_stamp = get_header(p_msg).stamp
                    if self._is_can_lookup_transform(p_stamp):
                        pending.popleft()
                        yield p_topic_name, p_msg, p_subscribed_timestamp_nanosec
                    elif self._is_transform_passed(p_stamp):
                        # NOTE: A message stamped before the transforms in the buffer (e.g. one
                        #       published before the first /tf of the bag) never gets its transform.
                        #       Left at the head it would hold back every message behind it until
                        #       the queue overflows, and all of them in a bag with fewer messages.
                        self._logger.warning(
                            "Transform is not available for a message older than the tf buffer. This message will be dropped."
                        )
                        pending.popleft()
                        self._num_dropped_without_transform += 1
                    else:
                        break

        if pending:
            self._logger.warning(
                "Pending messages remain after reading all messages. These messages will be dropped."
            )
        self._num_remaining = len(pending)

        self._last_subscribed_timestamp_nanosec = subscribed_timestamp_nanosec
        self._save_node_processing_time()
        del self._reader

    def get_message_counts(self) -> dict[str, int]:
        """
        Get how many evaluation messages were read from the rosbag and how many were not yielded.

        Returns:
            dict[str, int]: `Read` is the number of evaluation messages in the rosbag, `Evaluated`
                the number yielded by `read_messages()`, `DroppedOnOverflow` the number dropped
                because the pending queue was full, `DroppedWithoutTransform` the number dropped
                because they are older than the tf buffer and `Remaining` the number still waiting
                for a transform at the end of the rosbag.

        """
        num_not_evaluated = (
            self._num_dropped_on_overflow
            + self._num_dropped_without_transform
            + self._num_remaining
        )
        return {
            "Read": self._num_read,
            "Evaluated": self._num_read - num_not_evaluated,
            "DroppedOnOverflow": self._num_dropped_on_overflow,
            "DroppedWithoutTransform": self._num_dropped_without_transform,
            "Remaining": self._num_remaining,
        }

    def raise_if_messages_dropped(self) -> None:
        """
        Raise if evaluation messages which should have been evaluated were lost.

        The last message of each evaluation topic is often stamped after the last /tf of the
        rosbag and remains at the end, so that many remaining messages are accepted. A message
        dropped because the pending queue was full, more remaining messages than that, or no
        evaluated message at all mean that the result is built from fewer frames than the rosbag
        holds.

        Raises:
            DroppedMessagesError: If evaluation messages were lost.

        """
        counts = self.get_message_counts()
        num_acceptable_remaining = len(self._evaluation_topics)
        description = (
            f"read {counts['Read']}, evaluated {counts['Evaluated']}, "
            f"dropped on queue overflow {counts['DroppedOnOverflow']}, "
            f"dropped without transform {counts['DroppedWithoutTransform']}, "
            f"remaining at the end {counts['Remaining']} (up to {num_acceptable_remaining} accepted)"
        )
        # a warning when a message was not evaluated, next to the warnings logged while reading
        log_level = logging.INFO if counts["Read"] == counts["Evaluated"] else logging.WARNING
        self._logger.log(log_level, "Evaluation messages: %s", description)
        if counts["Read"] == 0:
            return
        if (
            counts["DroppedOnOverflow"] > 0
            or counts["Remaining"] > num_acceptable_remaining
            or counts["Evaluated"] == 0
        ):
            err_msg = f"Evaluation messages were lost while reading the rosbag: {description}"
            raise DroppedMessagesError(err_msg)

    def _is_can_lookup_transform(self, stamp: Stamp) -> bool:
        """
        Check if the transform can be looked up for the given timestamp.

        Args:
            stamp (Stamp): The timestamp to check.

        Returns:
            bool: True if the transform can be looked up, False otherwise.

        """
        try:
            self._tf_buffer.lookup_transform("map", "base_link", stamp, Duration(seconds=0.0))
            self._tf_buffer.lookup_transform("base_link", "map", stamp, Duration(seconds=0.0))
        except TransformException:
            return False
        return True

    def _is_transform_passed(self, stamp: Stamp) -> bool:
        """
        Check if the tf buffer has already passed the given timestamp.

        A lookup that fails at a timestamp older than the latest transform in the buffer cannot
        succeed later, because the following TF messages only extend the buffer forward.

        Args:
            stamp (Stamp): The timestamp to check.

        Returns:
            bool: True if the buffer holds a transform between map and base_link newer than the timestamp, False otherwise.

        """
        try:
            latest = self._tf_buffer.get_latest_common_time("map", "base_link")
        except TransformException:
            return False
        return stamp.sec * pow(10, 9) + stamp.nanosec < latest.nanoseconds

    def _append_processing_time_data(self, msg: MetricArray) -> None:
        """
        Append processing time data from the message.

        Args:
            msg (MetricArray): The MetricArray message containing processing time data.

        """
        header_timestamp = f"{msg.stamp.sec}.{msg.stamp.nanosec}"
        for metric in msg.metric_array:
            data = self._node_processing_time.setdefault(metric.name, {})
            data["node_name"] = metric.name
            if metric.unit not in UNIT_MAP:
                err_msg = f"Unsupported unit: {metric.unit}"
                raise ValueError(err_msg)
            data[header_timestamp] = float(metric.value) * UNIT_MAP[metric.unit]

    def _save_node_processing_time(self) -> None:
        """Save the processing time data to a CSV file."""
        data_frame = pd.DataFrame(list(self._node_processing_time.values()))
        if not data_frame.empty:
            timestamp_columns = [col for col in data_frame.columns if col != "node_name"]
            data_frame["average"] = data_frame[timestamp_columns].mean(axis=1)
            data_frame["std"] = data_frame[timestamp_columns].std(axis=1)
            data_frame["max"] = data_frame[timestamp_columns].max(axis=1)
            data_frame["min"] = data_frame[timestamp_columns].min(axis=1)
            data_frame["percentile_99"] = data_frame[timestamp_columns].quantile(0.99, axis=1)
            data_frame["percentile_95"] = data_frame[timestamp_columns].quantile(0.95, axis=1)
        data_frame.to_csv(
            Path(self._writer_storage_options.uri).parent / "processing_time.csv", index=False
        )

    def write_results(self, topic_name: str, msg: Any, subscribed_timestamp: Time | int) -> None:
        """
        Write results to the rosbag.

        Args:
            topic_name (str): The name of the topic.
            msg (Any): The message to write.
            subscribed_timestamp (Time | int): The subscribed timestamp, either as a Time object or an integer nanosecond timestamp.

        """
        if isinstance(subscribed_timestamp, Time):
            subscribed_timestamp_nanosec = (
                subscribed_timestamp.sec * pow(10, 9) + subscribed_timestamp.nanosec
            )
        elif isinstance(subscribed_timestamp, int):
            subscribed_timestamp_nanosec = subscribed_timestamp
        else:
            err_msg = f"Invalid type: {type(subscribed_timestamp)}"
            raise TypeError(err_msg)
        msg_bytes = serialize_message(msg)
        self._writer.write(topic_name, msg_bytes, subscribed_timestamp_nanosec)

    def close_writer(self) -> None:
        """Close the rosbag writer."""
        del self._writer
        Reindexer().reindex(self._writer_storage_options)


def get_header(msg: Any) -> Header:
    # some messages such as TrafficLightGroupArray have stamp instead of header
    return msg.header if hasattr(msg, "header") else Header(stamp=msg.stamp)


def lookup_transform(
    tf_buffer: Buffer,
    stamp: Stamp,
    from_: str = "map",
    to: str = "base_link",
) -> TransformStamped:
    try:
        return tf_buffer.lookup_transform(
            from_,
            to,
            stamp,
            Duration(seconds=0.0),
        )
    except TransformException:
        return TransformStamped()


def convert_to_homogeneous_matrix(transform: TransformStamped) -> np.ndarray:
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    quaternion = Quaternion(
        rotation.w,
        rotation.x,
        rotation.y,
        rotation.z,
    )

    matrix = np.eye(4)
    matrix[0:3, 3] = [translation.x, translation.y, translation.z]
    matrix[0:3, 0:3] = quaternion.rotation_matrix
    return matrix


# TODO: remove this function after ROS Jazzy is supported
def get_topic_metadata(name: str, topic_type: str) -> TopicMetadata:
    # for humble
    try:
        return TopicMetadata(
            name=name,
            type=topic_type,
            serialization_format="cdr",
        )
    # for jazzy
    except TypeError:
        return TopicMetadata(
            id=0,
            name=name,
            type=topic_type,
            serialization_format="cdr",
        )
