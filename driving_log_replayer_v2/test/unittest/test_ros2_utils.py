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

from autoware_perception_msgs.msg import DetectedObject
from autoware_perception_msgs.msg import DetectedObjects
from builtin_interfaces.msg import Time
import pytest
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from rosbag2_py import ConverterOptions
from rosbag2_py import SequentialReader
from rosbag2_py import SequentialWriter
from rosbag2_py import StorageFilter
from rosbag2_py import StorageOptions
from rosbag2_py import TopicMetadata
from std_msgs.msg import Header
from std_msgs.msg import String

from driving_log_replayer_v2.post_process import ros2_utils
from driving_log_replayer_v2.post_process.ros2_utils import header_from_cdr
from driving_log_replayer_v2.post_process.ros2_utils import LazyMessage
from driving_log_replayer_v2.post_process.ros2_utils import SqliteBagReader

OBJECTS = "/perception/object_recognition/objects"
TEXT = "/text"

needs_metadata_io = pytest.mark.skipif(
    ros2_utils.MetadataIo is None, reason="rosbag2_py.MetadataIo is not available (Humble)"
)


def _objects(sec: int, nanosec: int, frame_id: str, n: int) -> DetectedObjects:
    msg = DetectedObjects(header=Header(stamp=Time(sec=sec, nanosec=nanosec), frame_id=frame_id))
    msg.objects = [DetectedObject(existence_probability=0.1 * i) for i in range(n)]
    return msg


def _write_bag(bag_dir: Path, storage_id: str) -> None:
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(bag_dir), storage_id=storage_id), ConverterOptions("cdr", "cdr")
    )
    for i, (name, type_name) in enumerate(
        [(OBJECTS, "autoware_perception_msgs/msg/DetectedObjects"), (TEXT, "std_msgs/msg/String")]
    ):
        writer.create_topic(TopicMetadata(i, name, type_name, "cdr"))
    # equal timestamps across topics check the tie order (rosbag2: timestamp, then insertion)
    for i in range(20):
        stamp = 1_000_000_000 + (i // 2) * 100_000_000
        writer.write(
            OBJECTS, serialize_message(_objects(1, i, "map" if i % 3 else "", i % 4)), stamp
        )
        writer.write(TEXT, serialize_message(String(data=f"text {i}")), stamp)
    del writer


def _stream(reader: object, topics: list[str] | None) -> list:
    if topics is not None:
        reader.set_filter(StorageFilter(topics=topics))
    out = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        out.append((topic, bytes(data), stamp))
    return out


@pytest.mark.parametrize("topics", [None, [OBJECTS], [TEXT, OBJECTS]])
@needs_metadata_io
def test_sqlite_bag_reader_same_as_sequential_reader(
    tmp_path: Path, topics: list[str] | None
) -> None:
    bag_dir = tmp_path / "bag"
    _write_bag(bag_dir, "sqlite3")
    expected = SequentialReader()
    expected.open(
        StorageOptions(uri=str(bag_dir), storage_id="sqlite3"), ConverterOptions("cdr", "cdr")
    )
    reader = SqliteBagReader.open_or_none(str(bag_dir))
    assert reader is not None
    assert sorted(
        (t.name, t.type, t.serialization_format) for t in reader.get_all_topics_and_types()
    ) == sorted(
        (t.name, t.type, t.serialization_format) for t in expected.get_all_topics_and_types()
    )
    assert _stream(reader, topics) == _stream(expected, topics)


def test_sqlite_bag_reader_not_used_for_mcap(tmp_path: Path) -> None:
    bag_dir = tmp_path / "bag"
    _write_bag(bag_dir, "mcap")
    assert SqliteBagReader.open_or_none(str(bag_dir)) is None


def test_sqlite_bag_reader_not_used_without_metadata(tmp_path: Path) -> None:
    bag_dir = tmp_path / "bag"
    _write_bag(bag_dir, "sqlite3")
    (bag_dir / "metadata.yaml").unlink()
    assert SqliteBagReader.open_or_none(str(bag_dir)) is None


def test_sqlite_bag_reader_can_be_switched_off(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    bag_dir = tmp_path / "bag"
    _write_bag(bag_dir, "sqlite3")
    monkeypatch.setenv("DLR2_SQLITE_READER", "off")
    assert SqliteBagReader.open_or_none(str(bag_dir)) is None


@pytest.mark.parametrize(
    ("sec", "nanosec", "frame_id", "n"),
    [
        (1, 2, "map", 0),
        (-5, 999_999_999, "base_link", 3),
        (2**31 - 1, 0, "", 1),
        (0, 7, "a" * 255, 2),
    ],
)
def test_header_from_cdr(sec: int, nanosec: int, frame_id: str, n: int) -> None:
    msg = _objects(sec, nanosec, frame_id, n)
    assert header_from_cdr(serialize_message(msg)) == msg.header


def test_header_from_cdr_rejects_other_data() -> None:
    assert header_from_cdr(b"") is None
    assert header_from_cdr(b"\x00\x00\x00\x00" + bytes(20)) is None  # big endian CDR


def test_lazy_message() -> None:
    msg = _objects(3, 4, "map", 2)
    lazy = LazyMessage(serialize_message(msg), DetectedObjects, msg.header)
    assert lazy.header == msg.header
    assert lazy.footprint_error is None
    # compare decoded messages (existence_probability is float32 once serialized; CDR padding
    # bytes are not defined, so the serialized bytes are not compared)
    assert lazy.deserialize() == deserialize_message(serialize_message(msg), DetectedObjects)


def test_mcap_tail_same_messages_as_sequential_reader(tmp_path: Path) -> None:
    from driving_log_replayer_v2.perception.mcap_tail import McapTail  # noqa: PLC0415

    bag_dir = tmp_path / "bag"
    _write_bag(bag_dir, "mcap")
    mcap_file = next(bag_dir.glob("*.mcap"))
    expected = SequentialReader()
    expected.open(
        StorageOptions(uri=str(bag_dir), storage_id="mcap"), ConverterOptions("cdr", "cdr")
    )
    reference = sorted(_stream(expected, None), key=lambda m: (m[2], m[0], m[1]))
    tail = McapTail(mcap_file)
    mine = sorted(((t, d, ts) for t, _, ts, d in tail.read_new()), key=lambda m: (m[2], m[0], m[1]))
    assert tail.finished
    assert mine == reference
    assert tail.read_new() == []  # nothing new after the end
