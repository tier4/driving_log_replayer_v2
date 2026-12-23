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

from pathlib import Path

from autoware_perception_msgs.msg import PredictedObjects
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
import pytest
from rclpy.serialization import serialize_message
from rosbag2_py import ConverterOptions
from rosbag2_py import SequentialWriter
from rosbag2_py import StorageOptions
from tf2_msgs.msg import TFMessage

from driving_log_replayer_v2.post_process.ros2_utils import DroppedMessagesError
from driving_log_replayer_v2.post_process.ros2_utils import get_topic_metadata
from driving_log_replayer_v2.post_process.ros2_utils import RosBagManager

OBJECTS_TOPIC = "/perception/object_recognition/objects"
SECOND = 10**9


def _stamp(nanosec: int) -> Time:
    return Time(sec=nanosec // SECOND, nanosec=nanosec % SECOND)


def _tf(nanosec: int) -> TFMessage:
    transform = TransformStamped()
    transform.header.stamp = _stamp(nanosec)
    transform.header.frame_id = "map"
    transform.child_frame_id = "base_link"
    return TFMessage(transforms=[transform])


def _objects(nanosec: int) -> PredictedObjects:
    msg = PredictedObjects()
    msg.header.stamp = _stamp(nanosec)
    msg.header.frame_id = "map"
    return msg


def _read_object_stamps(tmp_path: Path, messages: list[tuple[str, object]]) -> list[int]:
    """Write the messages to a bag in the given order and return the stamps `read_messages` yields."""
    return _read(tmp_path, messages)[0]


def _read(tmp_path: Path, messages: list[tuple[str, object]]) -> tuple[list[int], RosBagManager]:
    """Write the messages to a bag in the given order, read it and return the stamps and the manager."""
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=tmp_path.joinpath("bag").as_posix(), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    writer.create_topic(get_topic_metadata("/tf", "tf2_msgs/msg/TFMessage"))
    writer.create_topic(
        get_topic_metadata(OBJECTS_TOPIC, "autoware_perception_msgs/msg/PredictedObjects")
    )
    for recorded_nanosec, (topic_name, msg) in enumerate(messages, start=1):
        writer.write(topic_name, serialize_message(msg), recorded_nanosec)
    del writer

    manager = RosBagManager(
        tmp_path.joinpath("bag").as_posix(),
        tmp_path.joinpath("out").as_posix(),
        "sqlite3",
        [OBJECTS_TOPIC],
    )
    stamps = [
        msg.header.stamp.sec * SECOND + msg.header.stamp.nanosec
        for _, msg, _ in manager.read_messages()
    ]
    manager.close_writer()
    return stamps, manager


def test_read_messages_message_older_than_tf_does_not_block(tmp_path: Path) -> None:
    # A short bag: fewer evaluation messages than MAX_PENDING_MESSAGES, so the queue never
    # overflows. The first two are stamped before the first /tf and never get a transform.
    assert RosBagManager.MAX_PENDING_MESSAGES > 20  # noqa: PLR2004
    start = 100 * SECOND
    step = SECOND // 10
    messages: list[tuple[str, object]] = [
        (OBJECTS_TOPIC, _objects(start - 2 * step)),
        (OBJECTS_TOPIC, _objects(start - step)),
    ]
    expected = []
    for i in range(20):
        messages.append(("/tf", _tf(start + i * step)))
        messages.append((OBJECTS_TOPIC, _objects(start + i * step)))
        expected.append(start + i * step)

    assert _read_object_stamps(tmp_path, messages) == expected


def test_read_messages_waits_for_future_tf(tmp_path: Path) -> None:
    # A message stamped between two /tf is yielded when the later one has been read, a message
    # stamped after the last /tf is dropped at the end, and the order is kept.
    start = 100 * SECOND
    step = SECOND // 10
    messages = [
        ("/tf", _tf(start)),
        (OBJECTS_TOPIC, _objects(start + step // 2)),
        (OBJECTS_TOPIC, _objects(start + step)),
        ("/tf", _tf(start + step)),
        (OBJECTS_TOPIC, _objects(start + 2 * step)),
    ]

    assert _read_object_stamps(tmp_path, messages) == [start + step // 2, start + step]


def test_read_messages_message_older_than_tf_cache_does_not_block(tmp_path: Path) -> None:
    # The tf buffer keeps 10 seconds. A message read after its transform has left the buffer is
    # dropped alone; the messages behind it are still yielded.
    start = 100 * SECOND
    step = SECOND // 10
    messages: list[tuple[str, object]] = [("/tf", _tf(start)), ("/tf", _tf(start + step))]
    messages.extend(("/tf", _tf(start + 11 * SECOND + i * step)) for i in range(3))
    messages.append((OBJECTS_TOPIC, _objects(start + step // 2)))
    messages.append((OBJECTS_TOPIC, _objects(start + 11 * SECOND + step)))

    assert _read_object_stamps(tmp_path, messages) == [start + 11 * SECOND + step]


START = 100 * SECOND
STEP = SECOND // 10


def test_one_message_after_the_last_tf_is_accepted(tmp_path: Path) -> None:
    # The usual end of a bag: the last message is stamped after the last /tf and remains.
    messages: list[tuple[str, object]] = []
    for i in range(20):
        messages.append(("/tf", _tf(START + i * STEP)))
        messages.append((OBJECTS_TOPIC, _objects(START + i * STEP)))
    messages.append((OBJECTS_TOPIC, _objects(START + 20 * STEP)))

    stamps, manager = _read(tmp_path, messages)

    assert len(stamps) == 20  # noqa: PLR2004
    assert manager.get_message_counts() == {
        "Read": 21,
        "Evaluated": 20,
        "DroppedOnOverflow": 0,
        "DroppedWithoutTransform": 0,
        "Remaining": 1,
    }
    manager.raise_if_messages_dropped()


def test_messages_before_the_first_tf_are_accepted(tmp_path: Path) -> None:
    # The usual start of a bag: messages stamped before the first /tf can never be evaluated.
    messages: list[tuple[str, object]] = [
        (OBJECTS_TOPIC, _objects(START - 2 * STEP)),
        (OBJECTS_TOPIC, _objects(START - STEP)),
    ]
    for i in range(20):
        messages.append(("/tf", _tf(START + i * STEP)))
        messages.append((OBJECTS_TOPIC, _objects(START + i * STEP)))

    _, manager = _read(tmp_path, messages)

    counts = manager.get_message_counts()
    assert counts["Evaluated"] == 20  # noqa: PLR2004
    assert counts["DroppedWithoutTransform"] == 2  # noqa: PLR2004
    manager.raise_if_messages_dropped()


def test_queue_overflow_is_an_error(tmp_path: Path) -> None:
    # The /tf stops for longer than the queue can hold: the oldest messages are dropped although
    # their transform arrives later.
    num_overflow = 5
    num_messages = RosBagManager.MAX_PENDING_MESSAGES + num_overflow
    messages: list[tuple[str, object]] = [("/tf", _tf(START))]
    messages.extend((OBJECTS_TOPIC, _objects(START + (i + 1) * STEP)) for i in range(num_messages))
    messages.append(("/tf", _tf(START + (num_messages + 1) * STEP)))

    stamps, manager = _read(tmp_path, messages)

    assert len(stamps) == RosBagManager.MAX_PENDING_MESSAGES
    assert manager.get_message_counts()["DroppedOnOverflow"] == num_overflow
    with pytest.raises(DroppedMessagesError, match="dropped on queue overflow 5"):
        manager.raise_if_messages_dropped()


def test_more_remaining_messages_than_topics_is_an_error(tmp_path: Path) -> None:
    # The /tf ends early: two messages of the only evaluation topic remain.
    messages = [
        ("/tf", _tf(START)),
        (OBJECTS_TOPIC, _objects(START + STEP // 2)),
        ("/tf", _tf(START + STEP)),
        (OBJECTS_TOPIC, _objects(START + 2 * STEP)),
        (OBJECTS_TOPIC, _objects(START + 3 * STEP)),
    ]

    stamps, manager = _read(tmp_path, messages)

    assert stamps == [START + STEP // 2]
    with pytest.raises(DroppedMessagesError, match=r"remaining at the end 2 \(up to 1 accepted\)"):
        manager.raise_if_messages_dropped()


def test_no_evaluated_message_is_an_error(tmp_path: Path) -> None:
    # Every message is stamped before the first /tf: nothing is evaluated.
    messages = [
        (OBJECTS_TOPIC, _objects(START - 2 * STEP)),
        (OBJECTS_TOPIC, _objects(START - STEP)),
        ("/tf", _tf(START)),
        ("/tf", _tf(START + STEP)),
    ]

    stamps, manager = _read(tmp_path, messages)

    assert stamps == []
    with pytest.raises(DroppedMessagesError, match="read 2, evaluated 0"):
        manager.raise_if_messages_dropped()


def test_bag_without_evaluation_message_is_not_a_dropped_message_error(tmp_path: Path) -> None:
    _, manager = _read(tmp_path, [("/tf", _tf(START)), ("/tf", _tf(START + STEP))])

    assert manager.get_message_counts()["Read"] == 0
    manager.raise_if_messages_dropped()


def test_perception_fails_the_case_after_the_results_are_written(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from driving_log_replayer_v2.perception import runner as perception_runner  # noqa: PLC0415

    calls: list[str] = []

    class FakeRunner:
        def __init__(self, *_: str) -> None:
            pass

        def evaluate(self) -> None:
            calls.append("evaluate")

        def raise_if_messages_dropped(self) -> None:
            calls.append("raise_if_messages_dropped")
            raise DroppedMessagesError

    monkeypatch.setattr(perception_runner, "PerceptionRunner", FakeRunner)
    with pytest.raises(DroppedMessagesError):
        perception_runner.evaluate(*[""] * 16)
    assert calls == ["evaluate", "raise_if_messages_dropped"]
