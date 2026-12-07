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
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import TimerAction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from driving_log_replayer_v2.launch.profile import build_record_topic_regex
from driving_log_replayer_v2.launch.profile import load_publish_remap_topics
from driving_log_replayer_v2.shutdown_once import ShutdownOnce

PACKAGE_SHARE = get_package_share_directory("driving_log_replayer_v2")
QOS_PROFILE_PATH_STR = Path(PACKAGE_SHARE, "config", "qos.yaml").as_posix()


def is_set_goal(goal_method: str, goal_pose: str | dict) -> bool:
    is_set_goal_from_scenario = goal_method == "set_goal_from_scenario" and goal_pose != "{}"
    is_set_goal_from_rosbag = goal_method == "set_goal_from_rosbag"
    return is_set_goal_from_scenario or is_set_goal_from_rosbag


def remap_str(topic: str) -> str:
    if topic == "/localization/kinematic_state":
        return "/localization/kinematic_state:=/localization/reference_kinematic_state"
    if topic == "/planning/trajectory":
        return "/planning/trajectory:=/planning/reference_trajectory"
    return f"{topic}:=/unused{topic}"


def add_remap(topic: str, remap_list: list) -> None:
    remap_list.append(remap_str(topic))


def system_defined_remap(conf: dict) -> list[str]:
    remap_list = []
    if conf["use_case"] == "localization":
        add_remap("/tf", remap_list)
        add_remap("/localization/kinematic_state", remap_list)
        add_remap("/localization/acceleration", remap_list)
        if conf["initial_pose"] != "{}" or conf["direct_initial_pose"] != "{}":
            add_remap("/initialpose", remap_list)
    if is_set_goal(conf["goal_method"], conf["goal_pose"]):
        add_remap("/planning/mission_planning/route", remap_list)
    return remap_list


def user_defined_publish(conf: dict) -> list[str]:
    publish_list = []
    if conf["publish_profile"] != "":
        publish_list.extend(load_publish_remap_topics(conf["publish_profile"], "publish"))
    return publish_list


def user_defined_remap(conf: dict) -> list[str]:
    remap_list = []
    # user defined remap
    user_remap_topics: list[str] = (
        conf["remap_arg"].split(",")
        if conf["remap_arg"] != ""
        else load_publish_remap_topics(conf["remap_profile"], "remap")
    )

    if conf["publish_profile"] != "":  # we support to remap topics in publish profile
        user_remap_topics.extend(load_publish_remap_topics(conf["publish_profile"], "remap"))

    for topic in user_remap_topics:
        if topic.startswith("/"):
            user_remap_str = remap_str(topic)
            if user_remap_str not in remap_list:
                remap_list.append(user_remap_str)
    return remap_list


def get_pre_task_before_play_rosbag(
    context: LaunchContext, on_exit: ExecuteProcess
) -> Node | ExecuteProcess:
    conf = context.launch_configurations
    if conf["publish_topic_from_rosbag"] != "":
        return Node(
            package="driving_log_replayer_v2",
            namespace="/driving_log_replayer_v2",
            executable="publish_topic_from_rosbag_node.py",
            output="screen",
            name="publish_topic_from_rosbag_node",
            parameters=[
                {
                    "use_sim_time": False,  # In order to trigger the timer without play rosbag
                    "input_bag": conf["input_bag"],
                    "publish_topic_from_rosbag": conf["publish_topic_from_rosbag"],
                }
            ],
            on_exit=[on_exit],
        )
    return TimerAction(  # dummy timer for logging
        period=0.0,
        actions=[
            LogInfo(msg="pre-task before play rosbag is not activated"),
            on_exit,
        ],
    )


def get_ready_publisher_topics(conf: dict) -> str:
    """Return the comma separated topics that must be published before playing the rosbag."""
    if conf["play_ready_publisher_topics"] == "None":
        return ""
    if conf["play_ready_publisher_topics"] != "":
        return conf["play_ready_publisher_topics"]
    # NOTE: argument has higher priority than scenario setting
    if conf.get("degradation_topic", "") not in ("", "None"):
        return conf["degradation_topic"]
    with Path(conf["scenario_path"]).open("r") as f:
        scenario_data = yaml.safe_load(f)
    degradation_topic = scenario_data.get("Evaluation", {}).get("degradation_topic")
    if isinstance(degradation_topic, str) and degradation_topic != "":
        return degradation_topic
    return "/perception/object_recognition/objects"


def get_delay_before_play_rosbag(
    context: LaunchContext,
    name: str,
    publish_list: list[str],
    remap_list: list[str],
    on_exit: Node | ExecuteProcess | TimerAction,
) -> Node | ExecuteProcess:
    """
    Return the action that delays on_exit.

    With play_start:=ready, it waits until Autoware is ready, at most play_delay seconds.
    Otherwise, it sleeps play_delay seconds.
    """
    conf = context.launch_configurations
    if conf["play_start"] != "ready":
        return ExecuteProcess(cmd=["sleep", conf["play_delay"]], on_exit=[on_exit])
    connected_regex = conf["play_ready_connected_regex"]
    str_params = {
        "input_bag": conf["input_bag"],
        "publish_topics": ",".join(publish_list[1:]),
        "remap_topics": ",".join(remap.split(":=")[0] for remap in remap_list[1:]),
        "subscriber_topic_regex": conf["play_ready_subscriber_regex"],
        "publisher_topics": get_ready_publisher_topics(conf),
        "connected_topic_regex": "" if connected_regex == "None" else connected_regex,
    }
    return Node(
        package="driving_log_replayer_v2",
        namespace="/driving_log_replayer_v2",
        executable="wait_for_autoware_ready.py",
        output="screen",
        name=name,
        parameters=[
            {
                "use_sim_time": False,  # /clock is not published before play rosbag
                "settle_time": float(conf["play_ready_settle_time"]),
                "timeout": float(conf["play_delay"]),
            }
            # keep a regex as a string, do not let launch parse it as yaml
            | {k: ParameterValue(v, value_type=str) for k, v in str_params.items()}
        ],
        on_exit=[on_exit],
    )


def playback_duration_until_last_ground_truth(conf: dict) -> float | None:
    """
    Bag seconds from the bag start to the last annotated frame plus `play_until_last_gt_margin`.

    The bag after the last ground-truth frame is not evaluated; playing it only costs time
    (0-9 s of 15-60 s bags). None when the dataset or the bag metadata cannot be read.
    """
    try:
        dataset = Path(conf["t4_dataset_path"])
        samples = json.loads(dataset.joinpath("annotation", "sample.json").read_text())
        last_us = max(sample["timestamp"] for sample in samples)
        metadata = yaml.safe_load(dataset.joinpath("input_bag", "metadata.yaml").read_text())
        info = metadata["rosbag2_bagfile_information"]
        start_ns = info["starting_time"]["nanoseconds_since_epoch"]
        bag_ns = info["duration"]["nanoseconds"]
    except (OSError, KeyError, ValueError, TypeError):
        return None
    margin = float(conf.get("play_until_last_gt_margin", "1.0"))
    duration = (last_us * 1000 - start_ns) / 1e9 + margin
    return duration if 0.0 < duration < bag_ns / 1e9 else None


def get_rosbag_timestamp_offset(play_cmd: list[str], context: LaunchContext) -> list[str]:
    conf = context.launch_configurations
    if conf["time_offset"] == "{}":
        if conf.get("play_until_last_gt", "false") == "true":
            duration = playback_duration_until_last_ground_truth(conf)
            if duration is not None:
                play_cmd.extend(["--playback-duration", f"{duration:.3f}"])
        return play_cmd
    time_offset = json.loads(conf["time_offset"])
    start = time_offset.get("start", None)
    if start is not None:
        play_cmd.extend(["--start-offset", str(start)])
    duration = time_offset.get("duration", None)
    if duration is not None:
        # The player's own bound, in bag seconds. The former `timeout <duration / rate>` wrapper
        # was unreliable: 2026-12-04, of 5 runs 2 played the whole bag and 2 ended NoData.
        play_cmd.extend(["--playback-duration", str(duration)])
    return play_cmd


def launch_bag_player(
    context: LaunchContext,
) -> IncludeLaunchDescription:
    conf = context.launch_configurations
    play_cmd = [
        "ros2",
        "bag",
        "play",
        conf["input_bag"],
        "--rate",
        conf["play_rate"],
        "--clock",
        "200",
        "--qos-profile-overrides-path",
        QOS_PROFILE_PATH_STR,
    ]
    # timestamp offset
    play_cmd = get_rosbag_timestamp_offset(play_cmd, context)
    # topics
    publish_list = ["--topics"]
    publish_list.extend(user_defined_publish(conf))
    if len(publish_list) != 1:
        play_cmd.extend(publish_list)
    # remap
    remap_list = ["--remap"]
    remap_list.extend(system_defined_remap(conf))
    remap_list.extend(user_defined_remap(conf))
    if len(remap_list) != 1:
        play_cmd.extend(remap_list)
    if conf.get("player_control", "none") == "gated":
        # Completion-gated playback: one camera cycle at a time (scripts/gated_player.py).
        controller = (
            Path(get_package_prefix("driving_log_replayer_v2"))
            .joinpath("lib", "driving_log_replayer_v2", "gated_player.py")
            .as_posix()
        )
        play_cmd = ["python3", controller, "--cameras", conf.get("camera_ids", "0,1,2,3,4,5"), "--", *play_cmd]
    if conf.get("player_control", "none") == "stepped":
        # The controller starts the player paused and drives it through its pause/resume
        # services, so playback never runs ahead of the done topic by more than the tolerance.
        controller = (
            Path(get_package_prefix("driving_log_replayer_v2"))
            .joinpath("lib", "driving_log_replayer_v2", "stepped_player.py")
            .as_posix()
        )
        play_cmd = [
            "python3",
            controller,
            "--done-topic",
            conf["player_done_topic"],
            "--done-tolerance",
            conf["player_done_tolerance"],
            "--step-sec",
            conf["player_step_sec"],
            "--max-rate-hint",
            conf["player_max_rate"],
            "--step-timeout",
            conf["player_step_timeout"],
            *(
                ["--trigger-topic", conf["player_trigger_topic"]]
                if conf.get("player_trigger_topic", "")
                else []
            ),
            "--",
            *play_cmd,
        ]
    bag_player = (
        ExecuteProcess(
            cmd=play_cmd,
            output="screen",
            on_exit=[ExecuteProcess(cmd=["sleep", "3"], on_exit=[ShutdownOnce()])],
        )  # If compression is enabled, it takes a long time to write the record, and if the play finishes immediately, the record will not be finished in time.
        if conf["record_only"] == "true"
        else ExecuteProcess(cmd=play_cmd, output="screen")
    )
    delay_player_for_pre_task = get_delay_before_play_rosbag(
        context, "wait_for_autoware_ready_after_pre_task", publish_list, remap_list, bag_player
    )
    pre_task_player = get_pre_task_before_play_rosbag(context, on_exit=delay_player_for_pre_task)
    delay_player_for_autoware = get_delay_before_play_rosbag(
        context,
        "wait_for_autoware_ready_before_pre_task",
        publish_list,
        remap_list,
        pre_task_player,
    )
    return [
        delay_player_for_autoware,
        LogInfo(msg=f"remap_command is {remap_list}, topics_command is {publish_list}"),
    ]


def launch_bag_recorder(context: LaunchContext) -> list:
    conf = context.launch_configurations
    record_topic_regex = build_record_topic_regex(conf)
    if not record_topic_regex:
        return [
            LogInfo(
                msg=(
                    "Skip bag recorder because no record topics are configured "
                    f"(use_case={conf.get('use_case')}, "
                    f"record_profile={conf.get('record_profile', '')})."
                )
            )
        ]

    record_cmd = [
        "ros2",
        "bag",
        "record_agnocast" if os.getenv("ENABLE_AGNOCAST") == "1" else "record",
        "-s",
        conf["storage"],
        "-o",
        conf["result_bag_path"],
        "--qos-profile-overrides-path",
        QOS_PROFILE_PATH_STR,
        "-e",
        record_topic_regex,
    ]
    # For perception_reproducer, use real time instead of sim time.
    if conf["use_case"] != "perception_reproducer":
        record_cmd += ["--use-sim-time"]
    if conf["storage"] == "mcap":
        record_cmd += ["--storage-preset-profile", "zstd_fast"]
    return [ExecuteProcess(cmd=record_cmd), *launch_speculative_scorer(conf)]


def speculative_cache_dir(conf: dict) -> str:
    return Path(conf["result_bag_path"]).parent.joinpath("score_cache").as_posix()


def launch_speculative_scorer(conf: dict) -> list:
    """Score the perception frames while they are recorded (see perception/speculative.py)."""
    if (
        conf.get("score_speculative", "false") != "true"
        or conf["use_case"] != "perception"
        or conf["storage"] not in ("sqlite3", "mcap")
    ):
        return []
    cmd = [
        "python3",
        "-m",
        "driving_log_replayer_v2.perception.speculative",
        "--result-bag-dir",
        conf["result_bag_path"],
        "--cache-dir",
        speculative_cache_dir(conf),
        "--scenario-path",
        conf["scenario_path"],
        "--t4-dataset-path",
        conf["t4_dataset_path"],
        "--evaluation-detection-topic-regex",
        conf["evaluation_detection_topic_regex"],
        "--evaluation-tracking-topic-regex",
        conf["evaluation_tracking_topic_regex"],
        "--evaluation-prediction-topic-regex",
        conf["evaluation_prediction_topic_regex"],
        "--degradation-topic",
        conf["degradation_topic"],
        "--ignore-frames",
        conf["ignore_frames"],
        "--ignore-target-uuids",
        conf["ignore_target_uuids"],
    ]
    return [ExecuteProcess(cmd=cmd, output="log")]


def _append_perception_reproducer_options(cmd: list[str], reproducer_config: dict) -> None:
    bool_flags = (
        ("noise", False, "--noise"),
        ("tracked_object", False, "--tracked-object"),
        ("replay_route", False, "--replay-route"),
        ("auto_tackle_stuck", True, "--auto-tackle-stuck"),
        ("output_metrics", True, "--output-metrics"),
    )
    value_flags = (
        ("search_radius", "--search-radius"),
        ("reproduce_cool_down", "--reproduce-cool-down"),
        ("stuck_duration", "--stuck-duration"),
        ("expand_radius_scale", "--expand-radius-scale"),
        ("perturb_distance", "--perturb-distance"),
    )
    value_defaults = {
        "search_radius": 1.5,
        "reproduce_cool_down": 999.0,
        "stuck_duration": 5.0,
        "expand_radius_scale": 3.0,
        "perturb_distance": 0.5,
    }
    for key, default, flag in bool_flags:
        if reproducer_config.get(key, default):
            cmd.append(flag)
    for key, flag in value_flags:
        value = reproducer_config[key] if key in reproducer_config else value_defaults.get(key)
        if value is not None:
            cmd.extend([flag, str(value)])


def launch_perception_reproducer(context: LaunchContext) -> list:
    """Launch perception_reproducer node from planning_debug_tools."""
    conf = context.launch_configurations

    # Read scenario YAML to get PerceptionReproducerConfig
    scenario_path = Path(conf["scenario_path"])
    with scenario_path.open("r") as f:
        scenario_data = yaml.safe_load(f)

    evaluation = scenario_data.get("Evaluation", {})
    reproducer_config = evaluation.get("perception_reproducer_config", {})

    rosbag_path = Path(conf["input_bag"])
    mcap_files = list(rosbag_path.glob("*.mcap"))
    rosbag_format = "mcap" if mcap_files else "sqlite3"

    executable = Path(
        get_package_prefix("planning_debug_tools"),
        "lib",
        "planning_debug_tools",
        "perception_reproducer",
    ).as_posix()

    cmd = [executable, "-b", conf["input_bag"], "-f", rosbag_format]
    _append_perception_reproducer_options(cmd, reproducer_config)

    return [ExecuteProcess(cmd=cmd, output="screen", on_exit=ShutdownOnce())]
