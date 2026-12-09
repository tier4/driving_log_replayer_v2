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

from pathlib import Path
import re
import sys

import pytest
import yaml

pytest.importorskip("rclpy")

SCRIPTS_DIR = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

from wait_for_autoware_ready import get_not_ready_reasons  # noqa: E402
from wait_for_autoware_ready import load_played_topics  # noqa: E402
from wait_for_autoware_ready import select_topics  # noqa: E402
from wait_for_autoware_ready import split_comma  # noqa: E402
from wait_for_autoware_ready import wait_until_ready  # noqa: E402

# default values of play_ready_subscriber_regex and play_ready_connected_regex
SUBSCRIBER_REGEX = r"^/sensing/lidar/.*_packets$,^/sensing/lidar/.*/pointcloud_raw(_ex)?$,^/tf$"
CONNECTED_REGEX = r"^/perception/object_recognition/detection/.*objects$"

LIDAR_PACKETS = "/sensing/lidar/top/pandar_packets"
TF = "/tf"
OBJECTS = "/perception/object_recognition/objects"
DETECTION = "/perception/object_recognition/detection/centerpoint/objects"


def _compile(regex: str) -> list[re.Pattern]:
    return [re.compile(pattern) for pattern in split_comma(regex)]


def _counter(counts: dict[str, int]):  # noqa: ANN202
    return lambda topic: counts.get(topic, 0)


def test_split_comma() -> None:
    assert split_comma(" /a, ,/b,") == ["/a", "/b"]
    assert split_comma("") == []


def test_select_topics_default_subscriber_regex() -> None:
    topics = [
        LIDAR_PACKETS,
        "/sensing/lidar/top/pointcloud_raw_ex",
        "/sensing/lidar/left/pointcloud_raw",
        "/sensing/lidar/concatenated/pointcloud",
        TF,
        "/tf_static",
        "/sensing/camera/camera0/image_rect_color/compressed",
    ]
    assert select_topics(topics, _compile(SUBSCRIBER_REGEX)) == [
        LIDAR_PACKETS,
        "/sensing/lidar/top/pointcloud_raw_ex",
        "/sensing/lidar/left/pointcloud_raw",
        TF,
    ]


def test_load_played_topics(tmp_path: Path) -> None:
    metadata = {
        "rosbag2_bagfile_information": {
            "topics_with_message_count": [
                {"topic_metadata": {"name": LIDAR_PACKETS}, "message_count": 10},
                {"topic_metadata": {"name": TF}, "message_count": 10},
                {"topic_metadata": {"name": "/empty"}, "message_count": 0},
                {"topic_metadata": {"name": OBJECTS}, "message_count": 10},
            ]
        }
    }
    tmp_path.joinpath("metadata.yaml").write_text(yaml.safe_dump(metadata))
    # empty topics are not played, remapped topics are played under another name
    assert load_played_topics(str(tmp_path), [], [OBJECTS]) == [LIDAR_PACKETS, TF]
    # --topics restricts the played topics
    assert load_played_topics(str(tmp_path), [TF, OBJECTS], []) == [TF, OBJECTS]


def test_not_ready_without_subscriber() -> None:
    reasons = get_not_ready_reasons(
        [LIDAR_PACKETS, TF],
        [],
        [],
        [],
        _counter({TF: 1}),
        _counter({}),
        count_agnocast_subscribers=_counter({}),
    )
    assert reasons == [f"no subscriber: {LIDAR_PACKETS}"]


def test_agnocast_subscriber_counts_as_subscriber() -> None:
    # with Agnocast, the lidar driver subscribes through Agnocast and is not in the ROS graph
    reasons = get_not_ready_reasons(
        [LIDAR_PACKETS, TF],
        [],
        [],
        [],
        _counter({TF: 1}),
        _counter({}),
        count_agnocast_subscribers=_counter({LIDAR_PACKETS: 1}),
    )
    assert reasons == []


def test_not_ready_without_publisher() -> None:
    reasons = get_not_ready_reasons(
        [],
        [OBJECTS],
        [],
        [],
        _counter({}),
        _counter({}),
        count_agnocast_subscribers=_counter({}),
    )
    assert reasons == [f"no publisher: {OBJECTS}"]
    assert (
        get_not_ready_reasons(
            [],
            [OBJECTS],
            [],
            [],
            _counter({}),
            _counter({OBJECTS: 1}),
            count_agnocast_subscribers=_counter({}),
        )
        == []
    )


def test_connected_regex() -> None:
    lidar_only = "/perception/object_recognition/detection/clustering/objects"
    graph = [DETECTION, lidar_only, OBJECTS]
    # DETECTION is subscribed but its publisher (a TensorRT node) is not constructed yet.
    # lidar_only has no subscriber: not required. OBJECTS does not match the regex.
    reasons = get_not_ready_reasons(
        [],
        [],
        _compile(CONNECTED_REGEX),
        graph,
        _counter({DETECTION: 1, OBJECTS: 1}),
        _counter({}),
        count_agnocast_subscribers=_counter({}),
    )
    assert reasons == [f"subscribed but no publisher: {DETECTION}"]
    reasons = get_not_ready_reasons(
        [],
        [],
        _compile(CONNECTED_REGEX),
        graph,
        _counter({DETECTION: 1, OBJECTS: 1}),
        _counter({DETECTION: 1}),
        count_agnocast_subscribers=_counter({}),
    )
    assert reasons == []


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def monotonic(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


def _wait(states: list[list[str]], settle_time: float, timeout: float) -> tuple:
    """Poll a scripted sequence of not-ready reasons (the last one repeats) every second."""
    clock = FakeClock()
    calls = iter(states)
    last: list[list[str]] = [states[-1]]

    def get_not_ready() -> list[str]:
        last[0] = next(calls, last[0])
        return last[0]

    return wait_until_ready(
        get_not_ready,
        settle_time,
        timeout,
        1.0,
        monotonic=clock.monotonic,
        sleep=clock.sleep,
    )


def test_wait_ready_after_settle_time() -> None:
    # not ready at t=0,1, ready from t=2: the condition holds for settle_time at t=4
    ready, elapsed, reasons = _wait([["no publisher: /a"], ["no publisher: /a"], []], 2.0, 10.0)
    assert ready
    assert elapsed == pytest.approx(4.0)
    assert reasons == []


def test_wait_settle_time_restarts_when_not_ready_again() -> None:
    states = [[], [], ["no publisher: /a"], [], [], []]
    ready, elapsed, _ = _wait(states, 2.0, 10.0)
    assert ready
    assert elapsed == pytest.approx(5.0)


def test_wait_timeout_falls_back_with_reasons() -> None:
    ready, elapsed, reasons = _wait([["no subscriber: /tf"]], 2.0, 10.0)
    assert not ready
    assert elapsed == pytest.approx(10.0)
    assert reasons == ["no subscriber: /tf"]


def test_wait_timeout_before_settle_time() -> None:
    # ready only from t=9: settle_time has not elapsed at the timeout
    ready, elapsed, reasons = _wait([["x"]] * 9 + [[]], 2.0, 10.0)
    assert not ready
    assert elapsed == pytest.approx(10.0)
    assert reasons == ["settle_time has not elapsed"]


def test_wait_stops_when_ros_shuts_down() -> None:
    ready, _, _ = wait_until_ready(lambda: ["x"], 2.0, 10.0, 1.0, is_ok=lambda: False)
    assert not ready
