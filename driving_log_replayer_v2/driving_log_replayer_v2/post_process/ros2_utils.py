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
import os
from pathlib import Path
import sqlite3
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
from rosbag2_py import MetadataIo
from rosbag2_py import Reindexer
from rosbag2_py import SequentialReader
from rosbag2_py import SequentialWriter
from rosbag2_py import StorageFilter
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


class SqliteBagReader:
    """
    Reader of a one-file sqlite3 rosbag, with the interface of SequentialReader used here.

    rosbag2's sqlite3 plugin computes the bag metadata on open with a query that sorts every
    message row together with the QoS text of its topic; on a result bag of a long case that takes
    about 8 s, every time the bag is opened. This reader takes the topics from metadata.yaml and
    reads the messages in the order of the plugin (timestamp, then id). `open_or_none` returns None
    when the bag is anything else, and the caller uses SequentialReader.
    """

    _BATCH = 256

    def __init__(self, db_path: str, topics: list[TopicMetadata]) -> None:
        self._connection = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
        self._topics = topics
        self._filter: list[str] | None = None
        self._rows: list = []
        self._cursor = None

    @classmethod
    def open_or_none(cls, bag_dir: str) -> SqliteBagReader | None:
        if os.environ.get("DLR2_SQLITE_READER", "on") == "off":
            return None
        try:
            metadata = MetadataIo().read_metadata(bag_dir)
        except RuntimeError:
            return None
        files = list(metadata.relative_file_paths)
        if metadata.storage_identifier != "sqlite3" or len(files) != 1:
            return None
        db_path = Path(bag_dir, files[0])
        if not db_path.is_file():
            return None
        topics = [t.topic_metadata for t in metadata.topics_with_message_count]
        reader = cls(str(db_path), topics)
        db_topics = dict(reader._connection.execute("SELECT name, type FROM topics"))
        if db_topics != {t.name: t.type for t in topics}:
            return None  # metadata.yaml does not describe this db (e.g. an unfinished recording)
        return reader

    def get_all_topics_and_types(self) -> list[TopicMetadata]:
        return list(self._topics)

    def set_filter(self, storage_filter: StorageFilter) -> None:
        self._filter = list(storage_filter.topics)
        self._cursor = None
        self._rows = []

    def _query(self) -> None:
        sql = (
            "SELECT topics.name, messages.data, messages.timestamp FROM messages "
            "JOIN topics ON messages.topic_id = topics.id"
        )
        params: list[str] = []
        if self._filter:
            sql += f" WHERE topics.name IN ({','.join('?' * len(self._filter))})"
            params = self._filter
        sql += " ORDER BY messages.timestamp, messages.id"
        self._cursor = self._connection.execute(sql, params)

    def has_next(self) -> bool:
        if self._cursor is None:
            self._query()
        if not self._rows:
            self._rows = self._cursor.fetchmany(self._BATCH)
            self._rows.reverse()
        return bool(self._rows)

    def read_next(self) -> tuple[str, bytes, int]:
        if not self.has_next():
            err_msg = "no more messages"
            raise RuntimeError(err_msg)
        return self._rows.pop()


def open_bag_reader(
    storage_options: StorageOptions, converter_options: ConverterOptions
) -> SqliteBagReader | SequentialReader:
    """Open a SqliteBagReader when possible, otherwise rosbag2's SequentialReader."""
    reader = SqliteBagReader.open_or_none(storage_options.uri)
    if reader is None:
        reader = SequentialReader()
        reader.open(storage_options, converter_options)
    return reader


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
    RESULT_BAG_MODE_FULL = "full"
    RESULT_BAG_MODE_EVALUATION_ONLY = "evaluation_only"

    def __init__(
        self,
        bag_dir: str,
        output_bag_dir: str,
        storage_type: str,
        evaluation_topics: list[str],
        external_record_topics: list[TopicMetadata] | None = None,
        result_bag_mode: str = RESULT_BAG_MODE_FULL,
    ) -> None:
        """
        Initialize the rosbag reader, the rosbag writer and the tf buffer.

        Args:
            bag_dir (str): The directory of the input rosbag.
            output_bag_dir (str): The directory of the output rosbag.
            storage_type (str): The storage type of the output rosbag.
            evaluation_topics (list[str]): The topics to be yielded for evaluation.
            external_record_topics (list[TopicMetadata] | None): The topics written by `write_results`.
            result_bag_mode (str): "full" copies every message of the input rosbag to the output rosbag. "evaluation_only" reads and copies only the topics used by the post process (tf, kinematic state, processing time and evaluation topics).

        """
        if result_bag_mode not in (
            self.RESULT_BAG_MODE_FULL,
            self.RESULT_BAG_MODE_EVALUATION_ONLY,
        ):
            err_msg = f"Invalid result_bag_mode: {result_bag_mode}"
            raise ValueError(err_msg)
        self._reader: SequentialReader
        self._writer: SequentialWriter
        self._writer_storage_options: StorageOptions
        self._evaluation_topics: list[str]
        self._used_topics: frozenset[str]
        self._copy_all_topics: bool = result_bag_mode == self.RESULT_BAG_MODE_FULL
        self._topic_name2type: dict[str, str] = {}
        self._last_subscribed_timestamp_nanosec: int
        self._tf_buffer: Buffer
        self._localization_kinematic_state: Odometry | None
        self._node_processing_time: dict[
            str, dict[str, str]
        ] = {}  # node_name -> {node_name, header_timestamp}
        self._logger = logging.getLogger(__name__)

        converter_options = self._get_default_converter_options()

        # topics whose messages are used by this class or yielded for evaluation
        self._used_topics = frozenset(
            [
                self.TF,
                self.TF_STATIC,
                self.LOCALIZATION_KINEMATIC_STATE,
                self.PROCESSING_TIME_CHECKER_TOPIC,
                *evaluation_topics,
            ]
        )

        # rosbag reader
        storage_options = self._get_storage_options(bag_dir, "")  # Automatically detect storage id
        self._reader = open_bag_reader(storage_options, converter_options)
        if not self._copy_all_topics:
            # do not even read the unused messages from the storage
            self._reader.set_filter(StorageFilter(topics=sorted(self._used_topics)))

        # rosbag writer
        self._writer_storage_options = self._get_storage_options(output_bag_dir, storage_type)
        self._writer = SequentialWriter()
        self._writer.open(self._writer_storage_options, converter_options)

        # writer preparation
        for topic_type in self._reader.get_all_topics_and_types():
            if self._copy_all_topics or topic_type.name in self._used_topics:
                self._writer.create_topic(topic_type)
            self._topic_name2type[topic_type.name] = topic_type.type
        if external_record_topics is not None:
            for topic_type in external_record_topics:
                self._writer.create_topic(topic_type)

        self._evaluation_topics = evaluation_topics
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
            is_used = topic_name in self._used_topics
            if self._copy_all_topics or is_used:
                self._writer.write(topic_name, msg_bytes, subscribed_timestamp_nanosec)
            if not is_used:
                # NOTE: Unused messages (e.g. images and point clouds) are not deserialized.
                #       They change neither the tf buffer nor the pending queue, so the check of
                #       the pending queue below has the same result as in the previous iteration.
                continue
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
                if allow_future_tf:
                    pending.append((topic_name, msg, subscribed_timestamp_nanosec))
                    if len(pending) > self.MAX_PENDING_MESSAGES:
                        self._logger.warning(
                            "Pending queue exceeded maximum size. Oldest message will be dropped."
                        )
                        pending.popleft()
                else:
                    yield topic_name, msg, subscribed_timestamp_nanosec

            # yield messages for evaluation if transform can be looked up, otherwise keep in pending
            if allow_future_tf:
                while pending:
                    p_topic_name, p_msg, p_subscribed_timestamp_nanosec = pending[0]
                    if self._is_can_lookup_transform(get_header(p_msg).stamp):
                        pending.popleft()
                        yield p_topic_name, p_msg, p_subscribed_timestamp_nanosec
                    else:
                        break

        if pending:
            self._logger.warning(
                "Pending messages remain after reading all messages. These messages will be dropped."
            )

        self._last_subscribed_timestamp_nanosec = subscribed_timestamp_nanosec
        self._save_node_processing_time()
        del self._reader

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
