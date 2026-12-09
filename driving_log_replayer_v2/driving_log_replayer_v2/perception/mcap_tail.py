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
Read the messages of an MCAP file that is still being written (for speculative scoring).

Only complete records are parsed; a record (or chunk) the recorder has not finished yet is read
again on the next call. Chunks compressed with zstd (libzstd through ctypes), lz4 or none.
"""

from __future__ import annotations

import ctypes
import ctypes.util
import struct
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pathlib import Path

MAGIC = b"\x89MCAP0\r\n"
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_CHUNK = 0x06
OP_DATA_END = 0x0F

_zstd = None


def _zstd_decompress(data: bytes, size: int) -> bytes:
    global _zstd  # noqa: PLW0603
    if _zstd is None:
        _zstd = ctypes.CDLL(ctypes.util.find_library("zstd") or "libzstd.so.1")
        _zstd.ZSTD_decompress.restype = ctypes.c_size_t
        _zstd.ZSTD_decompress.argtypes = [
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_char_p,
            ctypes.c_size_t,
        ]
        _zstd.ZSTD_isError.restype = ctypes.c_uint
        _zstd.ZSTD_isError.argtypes = [ctypes.c_size_t]
    out = ctypes.create_string_buffer(size)
    n = _zstd.ZSTD_decompress(out, size, data, len(data))
    if _zstd.ZSTD_isError(n) or n != size:
        msg = "zstd decompression failed"
        raise ValueError(msg)
    return out.raw


def _string(buf: bytes | memoryview, pos: int) -> tuple[str, int]:
    (length,) = struct.unpack_from("<I", buf, pos)
    pos += 4
    return bytes(buf[pos : pos + length]).decode(), pos + length


class McapTail:
    """Messages of a growing MCAP file, in file order: (topic, schema name, log_time, data)."""

    def __init__(self, path: Path) -> None:
        self._path = path
        self._offset = len(MAGIC)
        self._schemas: dict[int, str] = {}
        self._channels: dict[int, tuple[str, int]] = {}
        self.finished = False

    def read_new(self) -> list[tuple[str, str, int, bytes]]:
        with self._path.open("rb") as f:
            if self._offset == len(MAGIC) and f.read(len(MAGIC)) != MAGIC:
                return []
            f.seek(self._offset)
            buf = f.read()
        out: list[tuple[str, str, int, bytes]] = []
        pos = 0
        while pos + 9 <= len(buf):
            opcode = buf[pos]
            (length,) = struct.unpack_from("<Q", buf, pos + 1)
            end = pos + 9 + length
            if end > len(buf):
                break  # the recorder is still writing this record
            self._record(opcode, memoryview(buf)[pos + 9 : end], out)
            pos = end
            if opcode == OP_DATA_END:
                self.finished = True
                break
        self._offset += pos
        return out

    def _record(self, opcode: int, body: memoryview, out: list) -> None:
        if opcode == OP_SCHEMA:
            (schema_id,) = struct.unpack_from("<H", body, 0)
            name, _ = _string(body, 2)
            self._schemas[schema_id] = name
        elif opcode == OP_CHANNEL:
            channel_id, schema_id = struct.unpack_from("<HH", body, 0)
            topic, _ = _string(body, 4)
            self._channels[channel_id] = (topic, schema_id)
        elif opcode == OP_MESSAGE:
            channel_id, _, log_time, _ = struct.unpack_from("<HIQQ", body, 0)
            topic, schema_id = self._channels.get(channel_id, (None, 0))
            if topic is not None:
                out.append((topic, self._schemas.get(schema_id, ""), log_time, bytes(body[22:])))
        elif opcode == OP_CHUNK:
            _, _, size, _ = struct.unpack_from("<QQQI", body, 0)
            compression, pos = _string(body, 28)
            (records_length,) = struct.unpack_from("<Q", body, pos)
            data = bytes(body[pos + 8 : pos + 8 + records_length])
            if compression == "zstd":
                data = _zstd_decompress(data, size)
            elif compression == "lz4":
                import lz4.frame  # noqa: PLC0415

                data = lz4.frame.decompress(data)
            elif compression:
                return
            inner = 0
            while inner + 9 <= len(data):
                op = data[inner]
                (length,) = struct.unpack_from("<Q", data, inner + 1)
                self._record(op, memoryview(data)[inner + 9 : inner + 9 + length], out)
                inner += 9 + length
