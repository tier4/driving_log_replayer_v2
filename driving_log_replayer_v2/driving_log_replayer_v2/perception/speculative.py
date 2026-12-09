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
Speculative perception scoring while the result bag is being recorded.

Runs next to the recorder (launch argument `score_speculative:=true`). It reads the objects
messages from the growing sqlite3 result bag, puts each through the same evaluator as the post
process and computes the frame with `runner.compute_frame` at low priority, storing the result in
the score cache (perception/score_cache.py). The post process later reads the finished bag as
usual and takes a frame from the cache only when the topic and message bytes are the same, so
the result does not depend on what this process managed to do.
"""

from __future__ import annotations

import argparse
import contextlib
import os
from pathlib import Path
import sqlite3
import struct
import tempfile
import time

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from driving_log_replayer_v2.launch.perception import EVALUATION_DETECTION_TOPIC_REGEX
from driving_log_replayer_v2.launch.perception import EVALUATION_PREDICTION_TOPIC_REGEX
from driving_log_replayer_v2.launch.perception import EVALUATION_TRACKING_TOPIC_REGEX
from driving_log_replayer_v2.perception import runner as perception_runner
from driving_log_replayer_v2.perception import score_cache
import driving_log_replayer_v2.perception.evaluator as perception_evaluator
from driving_log_replayer_v2.perception.mcap_tail import McapTail
import driving_log_replayer_v2.perception_eval_conversions as eval_conversions
from driving_log_replayer_v2.post_process import runner as post_process_runner
from driving_log_replayer_v2.post_process.ros2_utils import header_from_cdr
from driving_log_replayer_v2.post_process.ros2_utils import LazyMessage


class _NoBagManager:
    """Stand-in for RosBagManager: the speculative scorer reads the bag itself."""

    def __init__(self, *_args: object, **_kwargs: object) -> None:
        self.types: dict[str, str] = {}

    def topic_type(self, topic_name: str) -> str | None:
        return self.types.get(topic_name)


def _connect(db_path: Path) -> sqlite3.Connection:
    """
    Open the bag being recorded WITHOUT any lock (`immutable=1`).

    A normal read-only connection takes shared locks, and the recorder then fails its next commit
    with "database is locked" (it aborts). Without locks a read can see a half-written state; that
    gives errors or bytes that no finished message has, i.e. cache entries that are never used,
    since the post process looks frames up by the hash of the finished bag's bytes.
    """
    return sqlite3.connect(f"file:{db_path}?mode=ro&immutable=1", uri=True)


class _SqliteSource:
    """New objects messages of a sqlite3 bag being recorded (lock-free reads, see _connect)."""

    def __init__(self, path: Path, topics: list[str]) -> None:
        self._path = path
        self._topics = topics
        self._last_id = 0

    def poll(self) -> list[tuple[str, str, int, bytes]]:
        connection = None
        try:
            connection = _connect(self._path)  # again for every poll: immutable connections cache
            types = dict(connection.execute("SELECT name, type FROM topics"))
            wanted = [t for t in self._topics if types.get(t) in perception_runner._LAZY_TYPES]  # noqa: SLF001
            if not wanted:
                return []
            placeholders = ",".join("?" * len(wanted))  # values are bound, not formatted
            query = (
                "SELECT messages.id, topics.name, messages.timestamp, messages.data FROM messages "  # noqa: S608 - only "?" placeholders are inserted
                "JOIN topics ON messages.topic_id = topics.id "
                "WHERE messages.id > ? AND topics.name IN (" + placeholders + ") "
                "ORDER BY messages.id LIMIT 200"
            )
            rows = connection.execute(query, [self._last_id, *wanted]).fetchall()
        except sqlite3.Error:
            return []
        finally:
            if connection is not None:
                connection.close()
        if rows:
            self._last_id = rows[-1][0]
        return [(topic, types[topic], stamp, data) for _, topic, stamp, data in rows]


class _McapSource:
    """New objects messages of an MCAP bag being recorded."""

    def __init__(self, path: Path, topics: list[str]) -> None:
        self._tail = McapTail(path)
        self._topics = set(topics)

    def poll(self) -> list[tuple[str, str, int, bytes]]:
        try:
            messages = self._tail.read_new()
        except (OSError, ValueError, struct.error):
            return []
        return [
            m
            for m in messages
            if m[0] in self._topics and m[1] in perception_runner._LAZY_TYPES  # noqa: SLF001
        ]


def _find_bag_file(bag_dir: Path, wait: float) -> Path | None:
    deadline = time.monotonic() + wait
    while True:
        found = (
            sorted([*bag_dir.glob("*.db3"), *bag_dir.glob("*.mcap")]) if bag_dir.is_dir() else []
        )
        if found:
            return found[0]
        if time.monotonic() > deadline:
            return None
        time.sleep(1.0)


def run(args: argparse.Namespace) -> None:
    bag_dir = Path(args.result_bag_dir)
    cache_dir = Path(args.cache_dir)
    bag_file = _find_bag_file(bag_dir, args.wait_for_bag)
    if bag_file is None:
        return

    scratch = Path(tempfile.mkdtemp(prefix="dlr2_speculative_"))
    (scratch / "result_archive").mkdir()
    post_process_runner.RosBagManager = _NoBagManager  # the runner must not open or create bags
    runner = perception_runner.PerceptionRunner(
        args.scenario_path,
        str(bag_dir),
        args.t4_dataset_path,
        str(scratch / "result.jsonl"),
        str(scratch / "result_archive"),
        "sqlite3",
        perception_runner.load_evaluation_topics(
            args.evaluation_detection_topic_regex,
            args.evaluation_tracking_topic_regex,
            args.evaluation_prediction_topic_regex,
        ),
        args.degradation_topic,
        args.ignore_frames,
        args.ignore_target_uuids,
        "false",  # compact frames, the post process caches only those
        "false",
        "150",
        "150",
    )
    score_cache.write_namespace(
        cache_dir, score_cache.configure(args.scenario_path, args.t4_dataset_path)
    )
    perception_evaluator.DEFERRED_FRAMES = []
    topics = [
        topic
        for use_case in runner._use_cases.values()  # noqa: SLF001
        for topic in use_case.evaluation_manager.get_evaluation_topics()
    ]
    source = (
        _McapSource(bag_file, topics)
        if bag_file.suffix == ".mcap"
        else _SqliteSource(bag_file, topics)
    )
    idle_since = time.monotonic()
    while True:
        messages = source.poll()
        if not messages:
            if time.monotonic() - idle_since > args.idle_exit:
                return
            time.sleep(0.5)
            continue
        idle_since = time.monotonic()
        for topic, type_name, stamp, data in messages:
            try:
                _score_one(runner, cache_dir, topic, type_name, stamp, data)
            except Exception:  # noqa: BLE001 - a torn read; the post process computes the frame
                perception_evaluator.DEFERRED_FRAMES.clear()


def _score_one(
    runner: perception_runner.PerceptionRunner,
    cache_dir: Path,
    topic: str,
    type_name: str,
    stamp: int,
    data: bytes,
) -> None:
    entry_key = score_cache.key(topic, data)
    if score_cache.has(cache_dir, entry_key):
        return
    header = header_from_cdr(data)
    if header is None:
        return
    msg_type = get_message(type_name)
    lazy = LazyMessage(data, msg_type, header)
    lazy.footprint_error = eval_conversions.find_invalid_footprint(
        deserialize_message(data, msg_type).objects
    )
    if lazy.footprint_error is not None:
        return  # an invalid frame: the post process does not compute it either
    pending = perception_evaluator.DEFERRED_FRAMES
    before = len(pending)
    converted = runner._convert_ros_msg_to_data(topic, lazy, stamp)  # noqa: SLF001
    runner._use_cases[topic].evaluation_manager.evaluate_frame(topic, converted)  # noqa: SLF001
    if len(pending) == before:
        return  # no ground truth: nothing to compute
    manager, kwargs, _ = pending[-1]
    pending.clear()
    result = perception_runner.compute_frame(
        manager, kwargs, header, runner.perc_result, compact=True
    )
    score_cache.store(cache_dir, entry_key, result)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result-bag-dir", required=True)
    parser.add_argument("--cache-dir", required=True)
    parser.add_argument("--scenario-path", required=True)
    parser.add_argument("--t4-dataset-path", required=True)
    # same defaults as the launch arguments of the perception use case
    parser.add_argument(
        "--evaluation-detection-topic-regex", default=EVALUATION_DETECTION_TOPIC_REGEX
    )
    parser.add_argument(
        "--evaluation-tracking-topic-regex", default=EVALUATION_TRACKING_TOPIC_REGEX
    )
    parser.add_argument(
        "--evaluation-prediction-topic-regex", default=EVALUATION_PREDICTION_TOPIC_REGEX
    )
    parser.add_argument("--degradation-topic", default="")
    parser.add_argument("--ignore-frames", default="")
    parser.add_argument("--ignore-target-uuids", default="false")
    parser.add_argument("--wait-for-bag", type=float, default=600.0)
    parser.add_argument("--idle-exit", type=float, default=3600.0)
    args = parser.parse_args()
    os.nice(19)
    # the simulation launch ends with SIGINT; the cache written so far is complete
    with contextlib.suppress(KeyboardInterrupt):
        run(args)


if __name__ == "__main__":
    main()
