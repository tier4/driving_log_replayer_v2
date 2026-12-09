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

# cspell:ignore HIQQ QQQI libzstd

"""
McapTail on MCAP files that grow while they are read.

The files are written record by record here (the `mcap` package is not a dependency), with
messages outside chunks and in chunks compressed with none, zstd (libzstd) and lz4, and also
by rosbag2's MCAP writer with zstd chunks.
"""

from __future__ import annotations

import ctypes
import ctypes.util
import struct
from typing import TYPE_CHECKING

import pytest
from rclpy.serialization import serialize_message
from rosbag2_py import ConverterOptions
from rosbag2_py import SequentialReader
from rosbag2_py import SequentialWriter
from rosbag2_py import StorageOptions
from std_msgs.msg import String

from driving_log_replayer_v2.perception.mcap_tail import MAGIC
from driving_log_replayer_v2.perception.mcap_tail import McapTail
from driving_log_replayer_v2.post_process.ros2_utils import get_topic_metadata

if TYPE_CHECKING:
    from pathlib import Path

OBJECTS = "/perception/object_recognition/objects"
OBJECTS_TYPE = "autoware_perception_msgs/msg/DetectedObjects"
TEXT = "/text"
TEXT_TYPE = "std_msgs/msg/String"


def _string(value: str) -> bytes:
    return struct.pack("<I", len(value)) + value.encode()


def _record(opcode: int, body: bytes) -> bytes:
    return struct.pack("<BQ", opcode, len(body)) + body


def _header() -> bytes:
    return _record(0x01, _string("ros2") + _string("test"))


def _schema(schema_id: int, name: str) -> bytes:
    return _record(
        0x03,
        struct.pack("<H", schema_id) + _string(name) + _string("ros2msg") + struct.pack("<I", 0),
    )


def _channel(channel_id: int, schema_id: int, topic: str) -> bytes:
    body = struct.pack("<HH", channel_id, schema_id) + _string(topic) + _string("cdr")
    return _record(0x04, body + struct.pack("<I", 0))  # empty metadata map


def _message(channel_id: int, sequence: int, log_time: int, data: bytes) -> bytes:
    return _record(0x05, struct.pack("<HIQQ", channel_id, sequence, log_time, log_time) + data)


def _zstd_compress(data: bytes) -> bytes:
    zstd = ctypes.CDLL(ctypes.util.find_library("zstd") or "libzstd.so.1")
    zstd.ZSTD_compressBound.restype = ctypes.c_size_t
    zstd.ZSTD_compressBound.argtypes = [ctypes.c_size_t]
    zstd.ZSTD_compress.restype = ctypes.c_size_t
    zstd.ZSTD_compress.argtypes = [
        ctypes.c_void_p,
        ctypes.c_size_t,
        ctypes.c_char_p,
        ctypes.c_size_t,
        ctypes.c_int,
    ]
    capacity = zstd.ZSTD_compressBound(len(data))
    out = ctypes.create_string_buffer(capacity)
    n = zstd.ZSTD_compress(out, capacity, data, len(data), 3)
    return out.raw[:n]


def _chunk(records: bytes, compression: str) -> bytes:
    if compression == "zstd":
        payload = _zstd_compress(records)
    elif compression == "lz4":
        lz4_frame = pytest.importorskip("lz4.frame")
        payload = lz4_frame.compress(records)
    else:
        payload = records
    body = (
        struct.pack("<QQQI", 0, 0, len(records), 0)
        + _string(compression)
        + struct.pack("<Q", len(payload))
        + payload
    )
    return _record(0x06, body)


def _messages() -> list[tuple[str, str, int, bytes]]:
    out = []
    for i in range(30):
        stamp = 1_000_000_000 + i * 50_000_000
        out.append((OBJECTS, OBJECTS_TYPE, stamp, bytes([i]) * (i + 1)))
        out.append((TEXT, TEXT_TYPE, stamp, serialize_message(String(data=f"text {i}"))))
    return out


def _mcap_parts(compression: str | None) -> list[bytes]:
    """
    MCAP file content as the pieces a recorder appends, ending with the data end record.

    compression None: messages outside chunks. Else chunks of 10 messages with that compression.
    """
    channels = {OBJECTS: 1, TEXT: 2}
    definitions = (
        _schema(1, OBJECTS_TYPE)
        + _schema(2, TEXT_TYPE)
        + _channel(1, 1, OBJECTS)
        + _channel(2, 2, TEXT)
    )
    messages = [
        _message(channels[topic], seq, stamp, data)
        for seq, (topic, _, stamp, data) in enumerate(_messages())
    ]
    parts = [MAGIC + _header()]
    if compression is None:
        parts.append(definitions)
        parts.extend(messages)
    else:
        parts.append(_chunk(definitions + b"".join(messages[:10]), compression))
        parts.extend(
            _chunk(b"".join(messages[k : k + 10]), compression)
            for k in range(10, len(messages), 10)
        )
    parts.append(_record(0x0F, struct.pack("<I", 0)))  # data end
    parts.append(_record(0x02, struct.pack("<QQI", 0, 0, 0)) + MAGIC)  # footer
    return parts


COMPRESSIONS = [None, "", "zstd", "lz4"]


@pytest.mark.parametrize("compression", COMPRESSIONS)
def test_reads_the_whole_file(tmp_path: Path, compression: str | None) -> None:
    path = tmp_path / "bag.mcap"
    path.write_bytes(b"".join(_mcap_parts(compression)))
    tail = McapTail(path)
    assert tail.read_new() == _messages()
    assert tail.finished
    assert tail.read_new() == []


@pytest.mark.parametrize("compression", COMPRESSIONS)
def test_reads_messages_appended_across_polls(tmp_path: Path, compression: str | None) -> None:
    content = b"".join(_mcap_parts(compression))
    path = tmp_path / "bag.mcap"
    tail = McapTail(path)
    seen: list = []
    # appends of odd sizes, so that records and chunks are split between polls
    written = 0
    with path.open("wb") as f:
        while written < len(content):
            step = 1 + (written * 7) % 97
            f.write(content[written : written + step])
            f.flush()
            written += step
            new = tail.read_new()
            assert seen + new == _messages()[: len(seen) + len(new)]  # in order, no repeats
            seen += new
    assert seen == _messages()
    assert tail.finished


@pytest.mark.parametrize("compression", COMPRESSIONS)
def test_truncated_tail_gives_a_prefix(tmp_path: Path, compression: str | None) -> None:
    content = b"".join(_mcap_parts(compression))
    path = tmp_path / "bag.mcap"
    for size in range(len(content) + 1):
        path.write_bytes(content[:size])
        messages = McapTail(path).read_new()  # must not raise
        assert messages == _messages()[: len(messages)]


def test_not_an_mcap_file(tmp_path: Path) -> None:
    path = tmp_path / "bag.mcap"
    path.write_bytes(b"SQLite format 3\x00" + bytes(100))
    tail = McapTail(path)
    assert tail.read_new() == []
    assert not tail.finished


def test_corrupt_zstd_chunk_raises_value_error(tmp_path: Path) -> None:
    """The speculative MCAP source catches ValueError and polls again (see speculative.py)."""
    records = _schema(1, TEXT_TYPE) + _channel(1, 1, TEXT) + _message(1, 0, 1, b"x")
    chunk = bytearray(_chunk(records, "zstd"))
    # record header (9) + start/end time, size, crc (28) + "zstd" (8) + records length (8)
    payload = 9 + 28 + 8 + 8
    chunk[payload : payload + 4] = b"\x00\x00\x00\x00"  # not a zstd frame any more
    path = tmp_path / "bag.mcap"
    path.write_bytes(MAGIC + bytes(chunk))
    with pytest.raises(ValueError, match="zstd"):
        McapTail(path).read_new()


def test_rosbag2_zstd_chunks_same_as_sequential_reader(tmp_path: Path) -> None:
    bag_dir = tmp_path / "bag"
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(bag_dir), storage_id="mcap", storage_preset_profile="zstd_fast"),
        ConverterOptions("cdr", "cdr"),
    )
    writer.create_topic(get_topic_metadata(TEXT, TEXT_TYPE))
    for i in range(500):
        writer.write(TEXT, serialize_message(String(data=f"text {i}" * 20)), 1_000 + i)
    del writer
    mcap_file = next(bag_dir.glob("*.mcap"))
    assert b"zstd" in mcap_file.read_bytes()

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag_dir), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    expected = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        expected.append((topic, TEXT_TYPE, stamp, bytes(data)))
    tail = McapTail(mcap_file)
    assert tail.read_new() == expected
    assert tail.finished
