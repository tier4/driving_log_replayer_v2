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

# cspell:ignore executemany

"""
Read-only access to sqlite3 bags: the speculative scorer's source and SqliteBagReader.

The speculative scorer reads the bag the recorder is writing; its connection must never hold a
lock (`immutable=1`), otherwise the recorder's next commit fails with "database is locked".
"""

from __future__ import annotations

from functools import cache
import sqlite3
from typing import TYPE_CHECKING

from autoware_perception_msgs.msg import DetectedObjects
from builtin_interfaces.msg import Time
import pytest
from rclpy.serialization import serialize_message
from rosbag2_py import ConverterOptions
from rosbag2_py import SequentialWriter
from rosbag2_py import StorageOptions
from std_msgs.msg import Header
from std_msgs.msg import String

from driving_log_replayer_v2.perception import speculative
from driving_log_replayer_v2.post_process import ros2_utils
from driving_log_replayer_v2.post_process.ros2_utils import SqliteBagReader

if TYPE_CHECKING:
    from pathlib import Path

OBJECTS = "/perception/object_recognition/objects"
OBJECTS_TYPE = "autoware_perception_msgs/msg/DetectedObjects"
TEXT = "/text"

needs_metadata_io = pytest.mark.skipif(
    ros2_utils.MetadataIo is None, reason="rosbag2_py.MetadataIo is not available (Humble)"
)


@cache
def _objects(i: int) -> bytes:
    # One serialization per message: on Humble the two padding bytes after frame_id are not
    # initialised, so serializing the same message twice can give different bytes.
    msg = DetectedObjects(header=Header(stamp=Time(sec=1, nanosec=i), frame_id="base_link"))
    return serialize_message(msg)


def _write_bag(bag_dir: Path, num_messages: int) -> Path:
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(bag_dir), storage_id="sqlite3"), ConverterOptions("cdr", "cdr")
    )
    writer.create_topic(ros2_utils.get_topic_metadata(OBJECTS, OBJECTS_TYPE))
    writer.create_topic(ros2_utils.get_topic_metadata(TEXT, "std_msgs/msg/String"))
    for i in range(num_messages):
        writer.write(OBJECTS, _objects(i), 1_000 + i)
        writer.write(TEXT, serialize_message(String(data=str(i))), 1_000 + i)
    del writer
    return next(bag_dir.glob("*.db3"))


def _append_objects(db_path: Path, first: int, count: int) -> None:
    """Append messages like the recorder does, in one write transaction."""
    connection = sqlite3.connect(db_path, timeout=0)  # fail at once if anything holds a lock
    try:
        (topic_id,) = connection.execute(
            "SELECT id FROM topics WHERE name = ?", [OBJECTS]
        ).fetchone()
        connection.executemany(
            "INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)",
            [(topic_id, 1_000 + i, _objects(i)) for i in range(first, first + count)],
        )
        connection.commit()
    finally:
        connection.close()


def test_sqlite_source_polls_new_object_messages(tmp_path: Path) -> None:
    db_path = _write_bag(tmp_path / "bag", 250)
    source = speculative._SqliteSource(db_path, [OBJECTS, TEXT])  # noqa: SLF001
    seen = []
    while batch := source.poll():
        seen += batch
    # only the object topics, in insertion order, in batches of at most 200
    assert seen == [(OBJECTS, OBJECTS_TYPE, 1_000 + i, _objects(i)) for i in range(250)]

    _append_objects(db_path, 250, 5)
    assert source.poll() == [
        (OBJECTS, OBJECTS_TYPE, 1_000 + i, _objects(i)) for i in range(250, 255)
    ]
    assert source.poll() == []


def test_sqlite_source_never_blocks_the_writer(tmp_path: Path) -> None:
    db_path = _write_bag(tmp_path / "bag", 3)
    connection = speculative._connect(db_path)  # noqa: SLF001
    try:
        cursor = connection.execute("SELECT data FROM messages")
        cursor.fetchone()  # a read in progress
        _append_objects(db_path, 3, 2)  # would fail with "database is locked" under a shared lock
    finally:
        connection.close()

    locking = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        cursor = locking.execute("SELECT data FROM messages")
        cursor.fetchone()
        with pytest.raises(sqlite3.OperationalError, match="locked"):
            _append_objects(db_path, 5, 1)  # the failure the immutable connection avoids
    finally:
        locking.close()


def test_sqlite_source_tolerates_missing_and_broken_files(tmp_path: Path) -> None:
    missing = speculative._SqliteSource(tmp_path / "missing.db3", [OBJECTS])  # noqa: SLF001
    assert missing.poll() == []
    broken_path = tmp_path / "broken.db3"
    broken_path.write_bytes(b"SQLite format 3\x00" + bytes(50))
    assert speculative._SqliteSource(broken_path, [OBJECTS]).poll() == []  # noqa: SLF001


@needs_metadata_io
def test_sqlite_bag_reader_is_read_only(tmp_path: Path) -> None:
    bag_dir = tmp_path / "bag"
    _write_bag(bag_dir, 3)
    reader = SqliteBagReader.open_or_none(str(bag_dir))
    assert reader is not None
    with pytest.raises(sqlite3.OperationalError, match="readonly"):
        reader._connection.execute("DELETE FROM messages")  # noqa: SLF001


@needs_metadata_io  # the inserted row uses the Jazzy topics schema
def test_sqlite_bag_reader_not_used_when_metadata_does_not_match_the_db(tmp_path: Path) -> None:
    bag_dir = tmp_path / "bag"
    db_path = _write_bag(bag_dir, 3)
    connection = sqlite3.connect(db_path)
    connection.execute(
        "INSERT INTO topics (name, type, serialization_format, offered_qos_profiles, type_description_hash) "
        "VALUES ('/late', 'std_msgs/msg/String', 'cdr', '', '')"
    )
    connection.commit()
    connection.close()
    assert SqliteBagReader.open_or_none(str(bag_dir)) is None  # e.g. an unfinished recording
