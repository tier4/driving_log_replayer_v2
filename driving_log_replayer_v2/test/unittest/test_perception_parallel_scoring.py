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

"""
Parallel scoring writes the same results as serial scoring, in the original order.

The perception_eval side (matching, frame evaluation, criteria) is replaced by deterministic
fakes; what is tested is the dispatch layer of PerceptionRunner: deferred frames computed in
forked workers (`_resolve_deferred_frames`), the replay of the deferred writes
(`_replay_deferred_writes`) and the score cache lookup, against the serial path that calls
`_write_perception_result` / `_write_ignored_frame` frame by frame.
"""

from __future__ import annotations

from functools import partial
import pickle
import time
from types import SimpleNamespace
from typing import TYPE_CHECKING

from builtin_interfaces.msg import Time
import pytest
from rclpy.serialization import serialize_message
import simplejson
from std_msgs.msg import Header
from std_msgs.msg import String

from driving_log_replayer_v2.perception import runner as perception_runner
from driving_log_replayer_v2.perception import score_cache
from driving_log_replayer_v2.perception.evaluator import PendingFrame
from driving_log_replayer_v2.perception.evaluator import PerceptionInvalidReason
from driving_log_replayer_v2.post_process.evaluator import FrameResult
from driving_log_replayer_v2.post_process.ros2_utils import LazyMessage

if TYPE_CHECKING:
    from pathlib import Path

TOPIC = "/perception/object_recognition/objects"
NUM_FRAMES = 60


class FakeFrame:
    """Picklable stand-in for PerceptionFrameResult."""

    def __init__(self, frame_name: str, unix_time: int, num_objects: int) -> None:
        self.frame_name = frame_name
        self.unix_time = unix_time
        self.num_objects = num_objects
        self.detection_frame = None

    def __eq__(self, other: object) -> bool:
        return isinstance(other, FakeFrame) and vars(self) == vars(other)

    def __hash__(self) -> int:
        return hash(self.frame_name)


class FakeManager:
    """Stand-in for PerceptionEvaluationManager: add_frame_result appends like the real one."""

    def __init__(self) -> None:
        self.frame_results: list = []

    def add_frame_result(
        self,
        unix_time: int,
        ground_truth_now_frame: str,
        estimated_objects: list,
        critical_object_filter_config: object,  # noqa: ARG002
        frame_pass_fail_config: int,
    ) -> FakeFrame:
        assert estimated_objects == []  # the deferred conversion ran
        # uneven work so that the workers finish out of order
        time.sleep(0.001 * (unix_time % 4))
        frame = FakeFrame(ground_truth_now_frame, unix_time, frame_pass_fail_config)
        self.frame_results.append(frame)
        return frame


class FakePerceptionResult:
    """Stand-in for PerceptionResult: two criteria, objects with NaN like real descriptions."""

    def __init__(self) -> None:
        self.frame: dict = {}

    def compute(self, frame: FakeFrame) -> list[tuple]:
        return [
            (
                criterion,
                {"score": frame.unix_time * 0.5 + criterion},
                {"TP": frame.num_objects},
                [
                    {"uuid": f"{frame.frame_name}-{k}", "x": float("nan") if k == 0 else k}
                    for k in range(frame.num_objects)
                ],
            )
            for criterion in range(2)
        ]

    def set_frame(
        self,
        frame: FakeFrame,
        skip: int,
        map_to_baselink: dict,
        precomputed: list[tuple] | None = None,
    ) -> None:
        computed = precomputed if precomputed is not None else self.compute(frame)
        self.frame = {
            "FrameName": frame.frame_name,
            "FrameSkip": skip,
            "Ego": map_to_baselink,
            "Criteria": [
                {"Result": r, "Scores": s, "Info": i, "Objects": o} for r, s, i, o in computed
            ],
        }

    def set_info_frame(self, msg: dict, skip: int) -> None:
        self.frame = {"Info": msg, "FrameSkip": skip}

    def set_warn_frame(self, msg: dict, skip: int) -> None:
        self.frame = {"Warn": msg, "FrameSkip": skip}


class FakeResultWriter:
    def __init__(self) -> None:
        self.lines: list[str] = []

    def write_result_with_time(self, result: FakePerceptionResult, stamp: int) -> str:
        line = simplejson.dumps({"Stamp": stamp, "Frame": result.frame}, ignore_nan=True)
        self.lines.append(line)
        return line


class FakeBagManager:
    def __init__(self) -> None:
        self.writes: list[tuple] = []

    def write_results(self, topic: str, msg: object, stamp: Time) -> None:
        self.writes.append((topic, serialize_message(msg), stamp.sec, stamp.nanosec))

    def write_serialized_results(self, topic: str, data: bytes, stamp: Time) -> None:
        self.writes.append((topic, bytes(data), stamp.sec, stamp.nanosec))


def _fake_convert_to_ros_msg(frame: FakeFrame, header: Header) -> tuple[String, String]:
    return (
        String(data=f"gt {frame.frame_name} {header.frame_id}"),
        String(data=f"results {frame.frame_name} {frame.num_objects}"),
    )


def _convert_stub(_timestamp: int, _lazy: LazyMessage, _config: object) -> list:
    """Deferred conversion of the estimated objects (shape of runner._convert_lazy)."""
    return []


def _message_data(i: int) -> bytes:
    return serialize_message(String(data=f"objects message {i}"))


def _scenario() -> list[tuple]:
    """Frame kinds in reading order, covering every write path of the runner."""
    kinds = []
    for i in range(NUM_FRAMES):
        if i % 11 == 3:  # noqa: PLR2004
            kinds.append(("no_gt", i))
        elif i % 13 == 5:  # noqa: PLR2004
            kinds.append(("invalid_objects", i))
        elif i % 17 == 7:  # noqa: PLR2004
            kinds.append(("tail_ignored", i))
        elif i % 19 == 2:  # noqa: PLR2004
            kinds.append(("ignored_after_matching", i))  # first:N, the frame is still added
        elif i % 23 == 9:  # noqa: PLR2004
            kinds.append(("not_deferred", i))  # e.g. a frame of a tracking-metrics manager
        else:
            kinds.append(("valid", i))
    return kinds


def _header(i: int) -> Header:
    return Header(stamp=Time(sec=100 + i, nanosec=i * 1000), frame_id="base_link")


def _kwargs(i: int) -> dict:
    lazy = LazyMessage(_message_data(i), String, _header(i))
    return {
        "unix_time": 1_000 + i,
        "ground_truth_now_frame": f"gt{i:03d}",
        "estimated_objects": partial(_convert_stub, 1_000 + i, lazy, None),
        "critical_object_filter_config": None,
        "frame_pass_fail_config": i % 5,
    }


def _make_runner(
    workers: int, *, metrics_details: bool, deferred: bool
) -> perception_runner.PerceptionRunner:
    runner = perception_runner.PerceptionRunner.__new__(perception_runner.PerceptionRunner)
    runner._use_cases = {  # noqa: SLF001
        "perception": SimpleNamespace(
            result=FakePerceptionResult(), result_writer=FakeResultWriter()
        )
    }
    runner._rosbag_manager = FakeBagManager()  # noqa: SLF001
    runner._score_workers = workers  # noqa: SLF001
    runner._enable_metrics_details = "true" if metrics_details else "false"  # noqa: SLF001
    runner._deferred_writes = [] if deferred else None  # noqa: SLF001
    return runner


def _feed(runner: perception_runner.PerceptionRunner, *, deferred: bool) -> tuple:
    """
    Drive the runner like `evaluate` does, frame by frame in reading order.

    Serial: frames are computed on arrival. Deferred: the deferrable frames become PendingFrame
    entries of `pending` (what PerceptionEvaluator does in parallel mode).
    """
    manager, direct_manager = FakeManager(), FakeManager()
    pending: list = []
    skip = 0
    for kind, i in _scenario():
        header, stamp = _header(i), 5_000_000 + i
        ego = {"x": float(i), "frame": "map"}
        if kind == "tail_ignored":
            skip += 1
            runner._write_ignored_frame(skip, header, stamp)  # noqa: SLF001
            continue
        if kind in ("no_gt", "invalid_objects"):
            skip += 1
            reason = (
                PerceptionInvalidReason.NO_GROUND_TRUTH
                if kind == "no_gt"
                else PerceptionInvalidReason.INVALID_ESTIMATED_OBJECTS
            )
            result = FrameResult(is_valid=False, invalid_reason=reason, skip_counter=skip)
        else:
            kwargs = _kwargs(i)
            if deferred and kind != "not_deferred":
                data = PendingFrame(len(pending))
                pending.append((manager, kwargs, TOPIC))
            else:
                target = direct_manager if kind == "not_deferred" else manager
                data = target.add_frame_result(
                    **{**kwargs, "estimated_objects": kwargs["estimated_objects"]()}
                )
            if kind == "ignored_after_matching":
                skip += 1
                result = FrameResult(
                    is_valid=False,
                    data=data,
                    invalid_reason=PerceptionInvalidReason.IGNORED_FRAME,
                    skip_counter=skip,
                )
            else:
                result = FrameResult(is_valid=True, data=data, skip_counter=skip)
        runner._write_perception_result(  # noqa: SLF001
            result, header, stamp, map_to_baselink_dict=ego if result.is_valid else None
        )
    if deferred:
        runner._resolve_deferred_frames(pending)  # noqa: SLF001
        runner._replay_deferred_writes()  # noqa: SLF001
    return manager, direct_manager, pending


def _outputs(runner: perception_runner.PerceptionRunner, manager: FakeManager) -> tuple:
    return (
        runner._use_cases["perception"].result_writer.lines,  # noqa: SLF001
        runner._rosbag_manager.writes,  # noqa: SLF001
        # scene_result.pkl content: PickledFrameResult pickles as the frame itself
        pickle.loads(pickle.dumps(manager.frame_results)),
    )


@pytest.fixture(autouse=True)
def _fake_markers(monkeypatch: pytest.MonkeyPatch) -> None:
    # patched before the pool forks, so the workers use it too
    monkeypatch.setattr(perception_runner, "convert_to_ros_msg", _fake_convert_to_ros_msg)
    monkeypatch.delenv(score_cache.CACHE_ENV, raising=False)


def _serial(*, metrics_details: bool) -> tuple:
    runner = _make_runner(1, metrics_details=metrics_details, deferred=False)
    manager, direct_manager, _ = _feed(runner, deferred=False)
    return _outputs(runner, manager), direct_manager.frame_results


@pytest.mark.parametrize("metrics_details", [False, True])
@pytest.mark.parametrize("workers", [1, 4])
def test_parallel_scoring_writes_the_same_results_in_order(
    workers: int, *, metrics_details: bool
) -> None:
    expected, expected_direct = _serial(metrics_details=metrics_details)
    lines, writes, frames = expected
    assert len(lines) == NUM_FRAMES  # one result line per frame
    assert len(writes) == NUM_FRAMES + 2 * sum(  # + two marker messages per valid frame
        '"FrameName"' in line for line in lines
    )

    runner = _make_runner(workers, metrics_details=metrics_details, deferred=True)
    manager, direct_manager, pending = _feed(runner, deferred=True)
    assert pending  # the deferred path was taken
    assert runner._deferred_writes is None  # noqa: SLF001 - replayed
    assert _outputs(runner, manager) == expected
    assert direct_manager.frame_results == expected_direct
    assert [f.frame_name for f in manager.frame_results] == [f.frame_name for f in frames]


def _store_cache(directory: Path, namespace: str, entries: dict[bytes, tuple]) -> None:
    score_cache.write_namespace(directory, namespace)
    for data, value in entries.items():
        score_cache.store(directory, score_cache.key(TOPIC, data), value)


def _computed_entry(i: int) -> tuple:
    """Return what the speculative scorer stores for frame i (always with the criteria part)."""
    return perception_runner.compute_frame(
        FakeManager(), _kwargs(i), _header(i), FakePerceptionResult(), compact=True
    )


def _run_with_cache(monkeypatch: pytest.MonkeyPatch, cache: Path | None) -> tuple:
    if cache is not None:
        monkeypatch.setenv(score_cache.CACHE_ENV, str(cache))
    monkeypatch.setattr(score_cache, "_namespace", "this-run")
    runner = _make_runner(4, metrics_details=False, deferred=True)
    manager, _, _ = _feed(runner, deferred=True)
    return _outputs(runner, manager)


def _deferred_ids() -> list[int]:
    return [i for kind, i in _scenario() if kind in ("valid", "ignored_after_matching")]


def test_cached_frames_give_the_same_results(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    expected = _run_with_cache(monkeypatch, None)
    ids = _deferred_ids()
    _store_cache(tmp_path, "this-run", {_message_data(i): _computed_entry(i) for i in ids[::2]})
    assert _run_with_cache(monkeypatch, tmp_path) == expected


def test_broken_cache_entries_fall_back_to_computing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    expected = _run_with_cache(monkeypatch, None)
    ids = _deferred_ids()
    _store_cache(tmp_path, "this-run", {_message_data(i): _computed_entry(i) for i in ids[:3]})
    whole = pickle.dumps(_computed_entry(ids[3]), protocol=pickle.HIGHEST_PROTOCOL)
    broken = {
        ids[3]: whole[: len(whole) // 2],  # partial write
        ids[4]: b"",  # empty file
        ids[5]: b"not a pickle",  # corrupt
        ids[6]: pickle.dumps(("too", "short")),  # wrong shape
    }
    for i, content in broken.items():
        (tmp_path / score_cache.key(TOPIC, _message_data(i))).write_bytes(content)
    assert _run_with_cache(monkeypatch, tmp_path) == expected


def test_missing_cache_directory_falls_back_to_computing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    expected = _run_with_cache(monkeypatch, None)
    assert _run_with_cache(monkeypatch, tmp_path / "missing") == expected


def _marked_entry(i: int) -> tuple:
    frame_name, detection_frame, _, extra = _computed_entry(i)
    marked = FakeFrame("FROM-CACHE", 1_000 + i, 0)
    return (frame_name, detection_frame, pickle.dumps(marked), extra)


def test_cache_is_used_only_for_identical_bytes_and_namespace(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    ids = _deferred_ids()
    hit, changed = ids[0], ids[1]
    _store_cache(
        tmp_path,
        "this-run",
        {
            _message_data(hit): _marked_entry(hit),
            _message_data(changed) + b"\x00": _marked_entry(changed),  # one byte more
        },
    )
    *_, frames = _run_with_cache(monkeypatch, tmp_path)
    by_time = {f.unix_time: f.frame_name for f in frames}
    assert by_time[1_000 + hit] == "FROM-CACHE"  # a hit replaces the computation
    assert by_time[1_000 + changed] == f"gt{changed:03d}"

    other = tmp_path / "other"
    _store_cache(other, "another-run", {_message_data(hit): _marked_entry(hit)})
    *_, frames = _run_with_cache(monkeypatch, other)
    assert "FROM-CACHE" not in {f.frame_name for f in frames}


def test_parallel_scoring_closes_the_writers_when_scoring_raises(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A failure line appended by the caller must not be overwritten by a writer left open."""
    closed: list[str] = []
    runner = perception_runner.PerceptionRunner.__new__(perception_runner.PerceptionRunner)
    runner._use_cases = {  # noqa: SLF001
        "perception": SimpleNamespace(
            result_writer=SimpleNamespace(close=lambda: closed.append("result_writer"))
        )
    }
    runner._rosbag_manager = SimpleNamespace(  # noqa: SLF001
        read_messages=lambda: iter(()), close_writer=lambda: closed.append("bag_writer")
    )
    runner._score_workers = 2  # noqa: SLF001
    runner._degradation_topics = []  # noqa: SLF001
    monkeypatch.setenv("DLR2_SCORE_LAZY", "off")
    monkeypatch.setattr(runner, "_flush_tail_ignore_buffer", lambda: None)

    def crash(_pending: list) -> None:
        msg = "need at least one array to stack"
        raise ValueError(msg)

    monkeypatch.setattr(runner, "_resolve_deferred_frames", crash)
    with pytest.raises(ValueError, match="stack"):
        runner.evaluate()
    assert closed == ["result_writer", "bag_writer"]
