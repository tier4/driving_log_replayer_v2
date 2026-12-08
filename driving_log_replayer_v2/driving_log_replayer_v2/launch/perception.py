# Copyright (c) 2024 TIER IV.inc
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

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from pydantic import ValidationError
import yaml

from driving_log_replayer_v2.perception.models import PerceptionScenario
from driving_log_replayer_v2.scenario import load_scenario


def autoware_disable(conf: dict) -> dict[str, str]:
    default = {
        "localization": "false",
        "planning": "false",
        "control": "false",
    }

    try:
        scenario = load_scenario(Path(conf["scenario_path"]), PerceptionScenario)
    except (FileNotFoundError, PermissionError, yaml.YAMLError, ValidationError, KeyError):
        return default
    if scenario.include_use_case is not None:
        return {
            "localization": "false",
        }
    return default


AUTOWARE_DISABLE = autoware_disable

AUTOWARE_ARGS = {}

NODE_PARAMS: dict[str, LaunchConfiguration] = {}

EVALUATION_DETECTION_TOPIC_REGEX = """\
^/perception/object_recognition/detection/objects$\
|^/perception/object_recognition/detection/centerpoint/objects$\
|^/perception/object_recognition/detection/clustering/objects$\
|^/perception/object_recognition/detection/detection_by_tracker/objects$\
|^/perception/object_recognition/detection/clustering/camera_lidar_fusion/objects$\
|^/sensing/radar/detected_objects$\
"""

EVALUATION_TRACKING_TOPIC_REGEX = """\
^/perception/object_recognition/tracking/objects$\
"""

EVALUATION_PREDICTION_TOPIC_REGEX = """\
^/perception/object_recognition/objects$\
"""

USE_CASE_ARGS: list[DeclareLaunchArgument] = [
    DeclareLaunchArgument(
        "evaluation_detection_topic_regex",
        default_value=EVALUATION_DETECTION_TOPIC_REGEX,
        description="Regex pattern for evaluation detection topic name. Must start with '^' and end with '$'. Wildcards (e.g. '.*', '+', '?', '[...]') are not allowed. If you do not want to use this feature, set it to '' or 'None'.",
    ),
    DeclareLaunchArgument(
        "evaluation_tracking_topic_regex",
        default_value=EVALUATION_TRACKING_TOPIC_REGEX,
        description="Regex pattern for evaluation tracking topic name. Must start with '^' and end with '$'. Wildcards (e.g. '.*', '+', '?', '[...]') are not allowed. If you do not want to use this feature, set it to '' or 'None'.",
    ),
    DeclareLaunchArgument(
        "evaluation_prediction_topic_regex",
        default_value=EVALUATION_PREDICTION_TOPIC_REGEX,
        description="Regex pattern for evaluation prediction topic name. Must start with '^' and end with '$'. Wildcards (e.g. '.*', '+', '?', '[...]') are not allowed. If you do not want to use this feature, set it to '' or 'None'.",
    ),
    DeclareLaunchArgument(
        "degradation_topic",
        default_value="",
        description="Topic name for degradation information. If you do not want to override the scenario setting, set it to '' or 'None'.",
    ),
    DeclareLaunchArgument(
        "ignore_frames",
        default_value="",
        description="Comma-separated list of frame indices to ignore during evaluation. If you do not want to ignore any frames, set it to '' or 'None'.",
    ),
    DeclareLaunchArgument(
        "ignore_target_uuids",
        default_value="false",
        description="Whether to ignore target UUIDs during evaluation. If you do not want to ignore target UUIDs, set it to 'false'. It is possible to override scenario setting by setting it to 'true'.",
    ),
    DeclareLaunchArgument(
        "enable_metrics_details",
        default_value="true",
        description="Enable to include metrics details in the evaluation result.",
    ),
    DeclareLaunchArgument(
        "enable_analysis",
        default_value="true",
        description="Enable analysis.",
    ),
    DeclareLaunchArgument(
        "analysis_max_distance",
        default_value="150",
        description="Maximum distance for analysis.",
    ),
    DeclareLaunchArgument(
        "analysis_distance_interval",
        default_value="150",
        description="Distance interval for analysis.",
    ),
    DeclareLaunchArgument(
        "result_bag_mode",
        default_value="full",
        description="Topics written to the output rosbag in post process. 'full' copies all topics of the input rosbag. 'evaluation_only' reads and copies only the topics used by the evaluation.",
    ),
    DeclareLaunchArgument(
        "play_until_last_gt",
        default_value="false",
        description="Stop the playback at the last annotated frame plus play_until_last_gt_margin (bag seconds): the rest of the bag is not evaluated.",
    ),
    DeclareLaunchArgument(
        "play_until_last_gt_margin",
        default_value="1.0",
        description="Bag seconds played after the last annotated frame when play_until_last_gt is true.",
    ),
    DeclareLaunchArgument(
        "camera_2d_container",
        default_value="false",
        description="Run the decompressor and YOLOX of each 2D detector camera in one component container (zero-copy images, as on the vehicle) instead of standalone processes.",
    ),
    DeclareLaunchArgument(
        "score_speculative",
        default_value="false",
        description="Score the frames while the result bag is recorded (low priority, sqlite3 or mcap); the post process then reuses those results. The result is the same either way.",
    ),
    DeclareLaunchArgument(
        "score_workers",
        default_value="1",
        description="Processes that score the frames in post process. '1' scores in the launch process; 'auto' uses the CPUs available to the process (at most 16). The result is the same for any value.",
    ),
]
