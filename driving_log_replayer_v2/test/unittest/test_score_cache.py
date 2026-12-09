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

# cspell:ignore delenv

from __future__ import annotations

from functools import partial
from typing import TYPE_CHECKING

from builtin_interfaces.msg import Time
import pytest
from std_msgs.msg import Header
from std_msgs.msg import String

from driving_log_replayer_v2.perception import score_cache
from driving_log_replayer_v2.post_process.ros2_utils import LazyMessage

if TYPE_CHECKING:
    from pathlib import Path

TOPIC = "/perception/object_recognition/objects"


def _pending(data: bytes, topic: str = TOPIC) -> tuple:
    lazy = LazyMessage(data, String, Header(stamp=Time(sec=1), frame_id="base_link"))
    return (None, {"estimated_objects": partial(print, 0, lazy, None)}, topic)


def _entry(name: str) -> tuple:
    return (name, None, b"blob", ("criteria", b"gt", b"results"))


@pytest.fixture
def cache(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    monkeypatch.setenv(score_cache.CACHE_ENV, str(tmp_path))
    monkeypatch.setattr(score_cache, "_namespace", "ns")
    score_cache.write_namespace(tmp_path, "ns")
    return tmp_path


def test_key_depends_on_every_byte_and_the_topic() -> None:
    data = bytes(range(64))
    base = score_cache.key(TOPIC, data)
    assert score_cache.key(TOPIC, bytearray(data)) == base  # same bytes, other buffer type
    for i in range(len(data)):
        changed = bytearray(data)
        changed[i] ^= 1
        assert score_cache.key(TOPIC, bytes(changed)) != base
    assert score_cache.key(TOPIC, data[:-1]) != base
    assert score_cache.key(TOPIC, data + b"\x00") != base
    assert score_cache.key(TOPIC + "2", data) != base
    # the separator keeps (topic, data) pairs apart
    assert score_cache.key("/a", b"b" + data) != score_cache.key("/ab", data)


def test_store_and_load_hit(cache: Path) -> None:
    score_cache.store(cache, score_cache.key(TOPIC, b"m0"), _entry("f0"))
    assert score_cache.has(cache, score_cache.key(TOPIC, b"m0"))
    assert not score_cache.has(cache, score_cache.key(TOPIC, b"m1"))
    assert not list(cache.glob(".*.tmp"))  # the temporary file was renamed
    found = score_cache.load_all([_pending(b"m1"), _pending(b"m0")], need={1: object()})
    assert found == {1: _entry("f0")}


def test_load_drops_the_criteria_of_frames_not_written_as_valid(cache: Path) -> None:
    score_cache.store(cache, score_cache.key(TOPIC, b"m0"), _entry("f0"))
    found = score_cache.load_all([_pending(b"m0")], need={})
    assert found == {0: ("f0", None, b"blob", None)}


def test_load_misses_on_other_bytes_or_topic(cache: Path) -> None:
    score_cache.store(cache, score_cache.key(TOPIC, b"m0"), _entry("f0"))
    pending = [_pending(b"m0 "), _pending(b"M0"), _pending(b"m0", "/other/objects")]
    assert score_cache.load_all(pending, need={0: 0, 1: 0, 2: 0}) == {}


def test_load_ignores_frames_without_message_bytes(cache: Path) -> None:
    score_cache.store(cache, score_cache.key(TOPIC, b"m0"), _entry("f0"))
    not_lazy = (None, {"estimated_objects": partial(print, 0, b"m0", None)}, TOPIC)
    plain = (None, {"estimated_objects": []}, TOPIC)
    assert score_cache.load_all([not_lazy, plain], need={0: 0, 1: 0}) == {}


@pytest.mark.parametrize("content", [b"", b"\x80\x05garbage", b"not a pickle"])
def test_load_skips_corrupt_entries(cache: Path, content: bytes) -> None:
    (cache / score_cache.key(TOPIC, b"bad")).write_bytes(content)
    score_cache.store(cache, score_cache.key(TOPIC, b"good"), _entry("f1"))
    found = score_cache.load_all([_pending(b"bad"), _pending(b"good")], need={0: 0, 1: 0})
    assert found == {1: _entry("f1")}


def test_load_needs_the_namespace_of_this_run(cache: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    score_cache.store(cache, score_cache.key(TOPIC, b"m0"), _entry("f0"))
    pending, need = [_pending(b"m0")], {0: 0}
    assert score_cache.load_all(pending, need) == {0: _entry("f0")}

    monkeypatch.setattr(score_cache, "_namespace", "other")
    assert score_cache.load_all(pending, need) == {}
    monkeypatch.setattr(score_cache, "_namespace", None)  # configure() not called
    assert score_cache.load_all(pending, need) == {}

    monkeypatch.setattr(score_cache, "_namespace", "ns")
    (cache / score_cache.NAMESPACE_FILE).unlink()
    assert score_cache.load_all(pending, need) == {}


def test_load_without_cache_directory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(score_cache, "_namespace", "ns")
    pending, need = [_pending(b"m0")], {0: 0}
    monkeypatch.delenv(score_cache.CACHE_ENV, raising=False)
    assert score_cache.cache_dir() is None
    assert score_cache.load_all(pending, need) == {}
    monkeypatch.setenv(score_cache.CACHE_ENV, str(tmp_path / "missing"))
    assert score_cache.load_all(pending, need) == {}


def test_namespace_separates_scenarios_and_datasets(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(score_cache, "_namespace", None)
    scenario_a, scenario_b = tmp_path / "a.yaml", tmp_path / "b.yaml"
    scenario_a.write_text("Evaluation: {Conditions: {PassRate: 95.0}}\n")
    scenario_b.write_text("Evaluation: {Conditions: {PassRate: 96.0}}\n")
    dataset_a, dataset_b = tmp_path / "dataset_a", tmp_path / "dataset_b"

    base = score_cache.configure(str(scenario_a), str(dataset_a))
    assert score_cache._namespace == base  # noqa: SLF001
    assert score_cache.configure(str(scenario_a), str(dataset_a)) == base  # deterministic
    assert score_cache.configure(str(scenario_b), str(dataset_a)) != base
    assert score_cache.configure(str(scenario_a), str(dataset_b)) != base
    # the dataset path is resolved: another spelling of the same directory is the same input
    assert score_cache.configure(str(scenario_a), str(tmp_path / "x" / ".." / "dataset_a")) == base
