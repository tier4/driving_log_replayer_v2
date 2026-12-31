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

import simplejson as json

from driving_log_replayer_v2_analyzer.config.obstacle_segmentation import Config
from driving_log_replayer_v2_analyzer.config.obstacle_segmentation import FpDistance
from driving_log_replayer_v2_analyzer.data import DistType
from driving_log_replayer_v2_analyzer.data.obstacle_segmentation import JsonlParser


def _make_config() -> Config:
    return Config(
        overhang_from_baselink=0.0,
        bird_view_scale="auto",
        bird_view_origin=True,
        fp_distance=FpDistance(very_near=10.0, near=20.0, medium=40.0, far=80.0),
    )


def _make_record(
    frame_name: str,
    x: float,
    detection_frame_result: str,
    non_detection_frame_result: str = "Success",
) -> dict:
    return {
        "Stamp": {"System": 1.0 + int(frame_name), "ROS": 1.0 + int(frame_name)},
        "Frame": {
            "FrameName": frame_name,
            "Ego": {
                "TransformStamped": {
                    "transform": {"translation": {"x": 0.0, "y": 0.0, "z": 0.0}},
                },
            },
            "Detection": {
                "Result": {"Total": "Success", "Frame": detection_frame_result},
                "Info": {
                    "DetectionSuccess": {
                        "Annotation": {
                            "UUID": "0123456789abcdef",
                            "Position": {"position": {"x": x, "y": 0.0, "z": 0.0}},
                        },
                        "PointCloud": {
                            "NumPoints": 1,
                            "Nearest": [x, 0.0, 0.0],
                        },
                    },
                },
            },
            "NonDetection": {
                "Result": {"Total": "Success", "Frame": non_detection_frame_result},
                "Info": {
                    "PointCloud": {"NumPoints": 0, "Distance": {"0-1": 0}},
                },
            },
        },
    }


def _write_jsonl(tmp_path: Path) -> Path:
    records = [
        {"Stamp": {"System": 1.0}, "Frame": {}},
        _make_record("1", 10.0, "Success"),
        _make_record("2", 20.0, "Success"),
        _make_record("3", 30.0, "Fail"),
    ]
    jsonl_path = tmp_path / "result.jsonl"
    jsonl_path.write_text("\n".join(json.dumps(r) for r in records) + "\n")
    return jsonl_path


def test_detection_and_non_detection_extract_frame_result_string(tmp_path: Path) -> None:
    cfg = _make_config()
    parser = JsonlParser(_write_jsonl(tmp_path), cfg, DistType.EUCLID)
    parser.summary.update(parser)

    bb_pos = parser.get_bb_position()
    assert [row[2] for row in bb_pos] == ["Success", "Success", "Fail"]

    bb_dist = parser.get_bb_distance()
    assert bb_dist == [
        [10.0, 1, "Success"],
        [20.0, 1, "Success"],
        [30.0, 0, "Fail"],
    ]

    bb_stamp = parser.get_bb_dist_with_stamp()
    assert [row["color"] for row in bb_stamp] == ["Success", "Success", "Fail"]

    nd_pts = parser.get_non_detection_frame_points(cfg.fp_distance)
    assert [row["color"] for row in nd_pts] == ["", "Success", "Success", "Success"]

    nd_pos = parser.get_non_detection_position(cfg.fp_distance)
    assert len(nd_pos) == 3  # noqa: PLR2004

    assert parser.summary.visible_range_one_frame == 20.0  # noqa: PLR2004
    assert parser.summary.visible_range_three_frame == 30.0  # noqa: PLR2004
