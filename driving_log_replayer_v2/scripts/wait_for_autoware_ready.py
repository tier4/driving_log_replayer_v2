#!/usr/bin/env python3

# Copyright (c) 2026 TIER IV.inc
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

"""
Wait until Autoware is ready to receive the rosbag, then exit.

The process always exits with 0 so that the launch chain goes on: when the timeout expires, it
logs a WARNING naming what was not ready and exits as the fixed delay would have done.
"""

import contextlib
from pathlib import Path
import re
import time

import rclpy
from rclpy.node import Node
import yaml


def agnocast_subscriber_count(topic: str) -> int:
    """
    Count the Agnocast subscribers of a topic, bridge endpoints excluded.

    With Agnocast on, the lidar drivers subscribe through the kernel module, which the ROS graph
    does not show until a ROS publisher appears and the bridge connects -- that is, until the
    rosbag plays. Returns 0 when Agnocast is not installed or not loaded.
    """
    try:
        from ros2agnocast._ioctl import _endpoints  # noqa: PLC0415
        from ros2agnocast._ioctl import _load_lib  # noqa: PLC0415
    except ImportError:
        return 0
    try:
        lib = _load_lib()
        if lib is None:
            return 0
        with _endpoints(lib, lib.get_agnocast_sub_nodes, topic) as subscribers:
            return sum(1 for endpoint in subscribers if not endpoint.is_bridge)
    except (OSError, ValueError, AttributeError, TypeError):
        return 0


def split_comma(text: str) -> list[str]:
    return [item.strip() for item in text.split(",") if item.strip() != ""]


def load_played_topics(
    input_bag: str, publish_topics: list[str], remap_topics: list[str]
) -> list[str]:
    """
    Return the topics that ros2 bag play is going to publish under their original name.

    Args:
        input_bag (str): Path to the directory containing metadata.yaml.
        publish_topics (list[str]): Topics passed to --topics. All topics are played if empty.
        remap_topics (list[str]): Topics remapped to another name by --remap.

    """
    with Path(input_bag, "metadata.yaml").open() as f:
        metadata = yaml.safe_load(f)
    played_topics = []
    for topic in metadata["rosbag2_bagfile_information"]["topics_with_message_count"]:
        name = topic["topic_metadata"]["name"]
        if topic["message_count"] == 0 or name in remap_topics:
            continue
        if len(publish_topics) != 0 and name not in publish_topics:
            continue
        played_topics.append(name)
    return played_topics


class WaitForAutowareReadyNode(Node):
    POLL_PERIOD = 0.2  # [s] wall time

    def __init__(self) -> None:
        super().__init__("wait_for_autoware_ready")

        self.declare_parameter("input_bag", "")
        self.declare_parameter("publish_topics", "")
        self.declare_parameter("remap_topics", "")
        self.declare_parameter("subscriber_topic_regex", "")
        self.declare_parameter("publisher_topics", "")
        self.declare_parameter("connected_topic_regex", "")
        self.declare_parameter("settle_time", 2.0)
        self.declare_parameter("timeout", 10.0)

        self._settle_time = self.get_parameter("settle_time").get_parameter_value().double_value
        self._timeout = self.get_parameter("timeout").get_parameter_value().double_value
        self._publisher_topics = split_comma(self._get_str("publisher_topics"))
        self._connected_patterns = [
            re.compile(pattern) for pattern in split_comma(self._get_str("connected_topic_regex"))
        ]

        # (a) the topics played from the rosbag that Autoware has to subscribe to
        subscriber_patterns = [
            re.compile(pattern) for pattern in split_comma(self._get_str("subscriber_topic_regex"))
        ]
        self._subscriber_topics: list[str] = []
        try:
            played_topics = load_played_topics(
                self._get_str("input_bag"),
                split_comma(self._get_str("publish_topics")),
                split_comma(self._get_str("remap_topics")),
            )
        except (OSError, KeyError, TypeError, yaml.YAMLError) as e:
            self.get_logger().warning(
                f"Could not read the topics of the rosbag, subscribers are not checked: {e!r}"
            )
        else:
            self._subscriber_topics = [
                topic
                for topic in played_topics
                if any(pattern.search(topic) for pattern in subscriber_patterns)
            ]

    def _get_str(self, name: str) -> str:
        return self.get_parameter(name).get_parameter_value().string_value

    def get_not_ready(self) -> list[str]:
        """Return the reasons why Autoware is not ready. Empty if it is ready."""
        # (a) rosbag topics that nobody subscribes to yet
        not_ready = [
            f"no subscriber: {topic}"
            for topic in self._subscriber_topics
            if self.count_subscribers(topic) == 0 and agnocast_subscriber_count(topic) == 0
        ]
        # (b) output topics that nobody publishes yet
        not_ready.extend(
            f"no publisher: {topic}"
            for topic in self._publisher_topics
            if self.count_publishers(topic) == 0
        )
        # (b') topics that a downstream node subscribes to, but whose upstream node has not been
        # constructed yet. A TensorRT node creates its publisher after loading its engine.
        if len(self._connected_patterns) != 0:
            for topic, _ in self.get_topic_names_and_types():
                if (
                    any(pattern.search(topic) for pattern in self._connected_patterns)
                    and self.count_subscribers(topic) != 0
                    and self.count_publishers(topic) == 0
                ):
                    not_ready.append(f"subscribed but no publisher: {topic}")
        return not_ready

    def wait(self) -> None:
        """Block until the ready condition has held for settle_time, or until timeout."""
        self.get_logger().info(
            f"Waiting for Autoware: timeout={self._timeout}s, settle_time={self._settle_time}s, "
            f"subscriber topics={self._subscriber_topics}, "
            f"publisher topics={self._publisher_topics}"
        )
        # Wall time. /clock is not published before the rosbag is played.
        start = time.monotonic()
        ready_since: float | None = None
        not_ready: list[str] = []
        while rclpy.ok():
            now = time.monotonic()
            not_ready = self.get_not_ready()
            if len(not_ready) != 0:
                ready_since = None
            elif ready_since is None:
                ready_since = now
            if ready_since is not None and now - ready_since >= self._settle_time:
                self.get_logger().info(f"Autoware is ready after {now - start:.1f}s")
                return
            if now - start >= self._timeout:
                reason = not_ready if len(not_ready) != 0 else ["settle_time has not elapsed"]
                self.get_logger().warning(
                    f"Autoware was NOT ready within {self._timeout}s, go on anyway: {reason}"
                )
                return
            time.sleep(self.POLL_PERIOD)


def main() -> None:
    rclpy.init()
    wait_for_autoware_ready_node = WaitForAutowareReadyNode()
    with contextlib.suppress(KeyboardInterrupt):
        wait_for_autoware_ready_node.wait()
    wait_for_autoware_ready_node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
