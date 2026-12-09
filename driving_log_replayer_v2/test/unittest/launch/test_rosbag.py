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

import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import pytest
import yaml

# rosbag.py resolves the package share directory at import time.
with patch("ament_index_python.packages.get_package_share_directory", return_value="/tmp"):  # noqa: S108
    from driving_log_replayer_v2.launch.rosbag import get_delay_before_play_rosbag
    from driving_log_replayer_v2.launch.rosbag import get_ready_publisher_topics
    from driving_log_replayer_v2.launch.rosbag import get_rosbag_timestamp_offset
    from driving_log_replayer_v2.launch.rosbag import playback_duration_until_last_ground_truth
    from driving_log_replayer_v2.launch.rosbag import user_defined_remap

CONCAT_TOPIC = "/sensing/lidar/concatenated/pointcloud"
CONCAT_REMAP = f"{CONCAT_TOPIC}:=/unused{CONCAT_TOPIC}"
OTHER_REMAP = "/perception/objects:=/unused/perception/objects"


def _make_conf(with_autoware: str, sensing: str | None) -> dict:
    conf = {
        "with_autoware": with_autoware,
        "remap_arg": f"{CONCAT_TOPIC},/perception/objects",
        "remap_profile": "",
        "publish_profile": "",
    }
    if sensing is not None:
        conf["sensing"] = sensing
    return conf


def test_user_defined_remap_sensing_true() -> None:
    assert user_defined_remap(_make_conf("true", "true")) == [CONCAT_REMAP, OTHER_REMAP]


def test_user_defined_remap_sensing_false_excludes_concat() -> None:
    assert user_defined_remap(_make_conf("true", "false")) == [OTHER_REMAP]


def test_user_defined_remap_without_autoware_keeps_concat() -> None:
    # sensing is not evaluated when autoware is not launched
    assert user_defined_remap(_make_conf("false", None)) == [CONCAT_REMAP, OTHER_REMAP]
    assert user_defined_remap(_make_conf("false", "false")) == [CONCAT_REMAP, OTHER_REMAP]


def _make_ready_conf(tmp_path: Path, scenario_degradation_topic: str | None = None) -> dict:
    scenario: dict = {"Evaluation": {}}
    if scenario_degradation_topic is not None:
        scenario["Evaluation"]["degradation_topic"] = scenario_degradation_topic
    scenario_path = tmp_path.joinpath("scenario.yaml")
    scenario_path.write_text(yaml.safe_dump(scenario))
    return {
        "scenario_path": scenario_path.as_posix(),
        "play_ready_publisher_topics": "",
        "degradation_topic": "",
    }


def test_get_ready_publisher_topics_argument(tmp_path: Path) -> None:
    conf = _make_ready_conf(tmp_path, "/scenario/objects")
    conf["degradation_topic"] = "/argument/objects"
    conf["play_ready_publisher_topics"] = "/a,/b"
    assert get_ready_publisher_topics(conf) == "/a,/b"
    conf["play_ready_publisher_topics"] = "None"
    assert get_ready_publisher_topics(conf) == ""


def test_get_ready_publisher_topics_degradation_topic(tmp_path: Path) -> None:
    conf = _make_ready_conf(tmp_path, "/scenario/objects")
    conf["degradation_topic"] = "/argument/objects"
    # the launch argument has priority over the scenario
    assert get_ready_publisher_topics(conf) == "/argument/objects"
    conf["degradation_topic"] = "None"
    assert get_ready_publisher_topics(conf) == "/scenario/objects"


def test_get_ready_publisher_topics_default(tmp_path: Path) -> None:
    conf = _make_ready_conf(tmp_path)
    assert get_ready_publisher_topics(conf) == "/perception/object_recognition/objects"


def _make_delay_context(tmp_path: Path, play_start: str) -> SimpleNamespace:
    conf = _make_ready_conf(tmp_path)
    conf |= {
        "play_start": play_start,
        "play_delay": "10.0",
        "input_bag": tmp_path.joinpath("input_bag").as_posix(),
        "play_ready_subscriber_regex": "^/tf$",
        "play_ready_connected_regex": "None",
        "play_ready_settle_time": "2.0",
    }
    return SimpleNamespace(launch_configurations=conf)


def test_get_delay_before_play_rosbag_delay(tmp_path: Path) -> None:
    on_exit = ExecuteProcess(cmd=["true"])
    action = get_delay_before_play_rosbag(
        _make_delay_context(tmp_path, "delay"), "wait", ["--topics"], ["--remap"], on_exit
    )
    # default: same fixed sleep as before
    assert isinstance(action, ExecuteProcess)
    assert not isinstance(action, Node)
    assert [part[0].text for part in action.cmd] == ["sleep", "10.0"]


def test_get_delay_before_play_rosbag_ready(tmp_path: Path) -> None:
    on_exit = ExecuteProcess(cmd=["true"])
    action = get_delay_before_play_rosbag(
        _make_delay_context(tmp_path, "ready"),
        "wait",
        ["--topics", "/tf", "/sensing/lidar/top/pandar_packets"],
        ["--remap", "/perception/objects:=/unused/perception/objects"],
        on_exit,
    )
    assert isinstance(action, Node)
    assert action.node_executable == "wait_for_autoware_ready.py"


BAG_START_NS = 1_700_000_000_000_000_000
BAG_DURATION_S = 60.0


def _make_dataset(tmp_path: Path, sample_offsets_s: list[float]) -> Path:
    """T4 dataset whose annotated frames are at the given seconds after the bag start."""
    tmp_path.joinpath("annotation").mkdir()
    samples = [
        {"token": str(i), "timestamp": (BAG_START_NS + int(offset * 1e9)) // 1000}
        for i, offset in enumerate(sample_offsets_s)
    ]
    tmp_path.joinpath("annotation", "sample.json").write_text(json.dumps(samples))
    tmp_path.joinpath("input_bag").mkdir()
    metadata = {
        "rosbag2_bagfile_information": {
            "starting_time": {"nanoseconds_since_epoch": BAG_START_NS},
            "duration": {"nanoseconds": int(BAG_DURATION_S * 1e9)},
        }
    }
    tmp_path.joinpath("input_bag", "metadata.yaml").write_text(yaml.safe_dump(metadata))
    return tmp_path


def _last_gt_conf(dataset: Path, margin: str | None = None) -> dict:
    conf = {"t4_dataset_path": dataset.as_posix()}
    if margin is not None:
        conf["play_until_last_gt_margin"] = margin
    return conf


def test_playback_duration_until_last_ground_truth(tmp_path: Path) -> None:
    # unordered samples: the last annotated frame is at 40.5 s
    dataset = _make_dataset(tmp_path, [10.0, 40.5, 20.0])
    duration = playback_duration_until_last_ground_truth(_last_gt_conf(dataset))
    assert duration == pytest.approx(41.5)  # default margin 1.0 s
    duration = playback_duration_until_last_ground_truth(_last_gt_conf(dataset, "3.0"))
    assert duration == pytest.approx(43.5)


def test_playback_duration_not_shorter_than_bag(tmp_path: Path) -> None:
    # last frame + margin reaches the end of the bag: no cut
    dataset = _make_dataset(tmp_path, [10.0, BAG_DURATION_S - 0.5])
    assert playback_duration_until_last_ground_truth(_last_gt_conf(dataset)) is None


def test_playback_duration_unreadable_dataset(tmp_path: Path) -> None:
    assert playback_duration_until_last_ground_truth(_last_gt_conf(tmp_path)) is None
    dataset = _make_dataset(tmp_path, [])  # no annotated frame
    assert playback_duration_until_last_ground_truth(_last_gt_conf(dataset)) is None
    dataset.joinpath("annotation", "sample.json").write_text("not json")
    assert playback_duration_until_last_ground_truth(_last_gt_conf(dataset)) is None


def _offset_context(
    dataset: Path, play_until_last_gt: str | None, time_offset: str
) -> SimpleNamespace:
    conf = {"t4_dataset_path": dataset.as_posix(), "time_offset": time_offset, "play_rate": "1.0"}
    if play_until_last_gt is not None:
        conf["play_until_last_gt"] = play_until_last_gt
    return SimpleNamespace(launch_configurations=conf)


def test_get_rosbag_timestamp_offset_play_until_last_gt(tmp_path: Path) -> None:
    dataset = _make_dataset(tmp_path, [10.0, 40.5])
    play_cmd = get_rosbag_timestamp_offset(
        ["ros2", "bag", "play"], _offset_context(dataset, "true", "{}")
    )
    assert play_cmd == ["ros2", "bag", "play", "--playback-duration", "41.500"]


def test_get_rosbag_timestamp_offset_default_unchanged(tmp_path: Path) -> None:
    dataset = _make_dataset(tmp_path, [10.0, 40.5])
    for flag in (None, "false"):
        play_cmd = get_rosbag_timestamp_offset(
            ["ros2", "bag", "play"], _offset_context(dataset, flag, "{}")
        )
        assert play_cmd == ["ros2", "bag", "play"]


def test_get_rosbag_timestamp_offset_time_offset_has_priority(tmp_path: Path) -> None:
    # the scenario's time_offset keeps its own start/duration handling
    dataset = _make_dataset(tmp_path, [10.0, 40.5])
    context = _offset_context(dataset, "true", json.dumps({"start": 5.0}))
    play_cmd = get_rosbag_timestamp_offset(["ros2", "bag", "play"], context)
    assert play_cmd == ["ros2", "bag", "play", "--start-offset", "5.0"]
