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

import datetime
from importlib import import_module
import json
from pathlib import Path
import subprocess
import tempfile

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
import yaml

HUMBLE_ROSBAG2_METADATA_VERSION = 5


def create_output_dir(output_dir_str: str, scenario_path: Path) -> Path:
    if output_dir_str != "":
        output_dir = Path(output_dir_str)
        output_dir.mkdir(exist_ok=True, parents=True)
        return output_dir
    # create output_dir in scenario path
    time_now = datetime.datetime.now().strftime("%Y-%m%d-%H%M%S")  # noqa
    output_dir = scenario_path.parent.joinpath("out", time_now)
    output_dir.mkdir(exist_ok=True, parents=True)
    symlink_dst = output_dir.parent.joinpath("latest").as_posix()
    update_symlink = ["ln", "-snf", output_dir.as_posix(), symlink_dst]
    subprocess.run(update_symlink, check=False)
    return output_dir


def get_dataset_index(idx_str: str, dataset_length: int) -> int | str:
    if idx_str == "":  # default value
        if dataset_length == 1:
            return 0
        return "You need to set dataset_index"
    try:
        idx_int = int(idx_str)
        if idx_int < 0 or idx_int > dataset_length:
            return f"dataset_index {idx_int} not in index range"
    except ValueError:
        return f"cannot parser dataset_index {idx_str}"
    else:
        return idx_int


def extract_index_from_id(t4_dataset_id: str, datasets: list[dict]) -> int | str:
    for idx, dataset_dict in enumerate(datasets):
        for dataset_id in dataset_dict:
            if t4_dataset_id == dataset_id:
                # this block is for local usage
                return idx
    return "index not found"


def check_launch_component(conf: dict) -> dict:
    if conf["with_autoware"] != "true":
        return {"autoware": "false"}
    launch_config = import_module(f"driving_log_replayer_v2.launch.{conf['use_case']}")
    arg_disable = launch_config.AUTOWARE_DISABLE
    if callable(arg_disable):
        arg_disable = arg_disable(conf)
    # update autoware component launch or not
    autoware_components = ["sensing", "localization", "perception", "planning", "control"]
    launch_component = {}
    for component in autoware_components:
        # argument has higher priority than the launch_config.py setting.
        if conf.get(component) is None and arg_disable.get(component) is not None:
            conf[component] = arg_disable[component]
        launch_component[component] = conf.get(component, "true")  # only for logging
    return launch_component


def get_launch_arguments() -> list:
    """
    Set and return launch argument.

    scenario_path
    output_dir
    dataset_dir
    dataset_index
    t4_dataset_path
    play_rate
    play_delay
    play_start
    play_ready_subscriber_regex
    play_ready_publisher_topics
    play_ready_connected_regex
    play_ready_settle_time
    with_autoware
    record_only
    override_topics_regex
    storage
    remap_arg
    remap_profile
    publish_profile
    record_profile
    publish_topic_from_rosbag
    with_optional_nodes
    """
    launch_arguments = []

    def add_launch_arg(
        name: str,
        default_value: str | None = None,
        description: str = "",
    ) -> None:
        launch_arguments.append(
            DeclareLaunchArgument(name, default_value=default_value, description=description),
        )

    add_launch_arg("scenario_path", description="scenario file path")
    add_launch_arg(
        "output_dir",
        default_value="",
        description="Directory to output evaluation results. If omitted, the out/${datetime} directory is created in the same directory as scenario. Mount in read-write mode when using docker",
    )
    add_launch_arg(
        "dataset_dir",
        default_value="",
        description="Directory where the dataset is located. If not specified, the directory where the scenario is located.",
    )
    add_launch_arg(
        "dataset_index",
        default_value="",
        description="index number of dataset. t4_dataset_path = dataset_dir.joinpath(Datasets[dataset_index])",
    )
    add_launch_arg(
        "t4_dataset_path",
        default_value="",
        description="Set t4_dataset_path directly. Compatible with v1. Mutually exclusive with dataset_dir.",
    )
    add_launch_arg(
        "t4_dataset_id",
        default_value="",
        description="Required when passing t4_dataset_path. Specify the Datasets[i].key",
    )
    add_launch_arg("play_rate", default_value="1.0", description="ros2 bag play rate")
    add_launch_arg("play_delay", default_value="10.0", description="ros2 bag play delay")
    add_launch_arg(
        "play_start",
        default_value="delay",
        description="When to start ros2 bag play. delay: sleep play_delay before and after the pre-task. ready: wait until Autoware is ready instead of sleeping, with play_delay as the timeout of each wait.",
    )
    add_launch_arg(
        "player_control",
        default_value="none",
        description="none: ros2 bag play runs at play_rate. stepped: a controller pauses the player whenever the done topic lags behind the bag clock, and lets it run at player_max_rate while Autoware keeps up.",
    )
    add_launch_arg(
        "player_done_topic",
        default_value="/perception/object_recognition/objects",
        description="Used with player_control:=stepped. Output topic whose header stamp shows how far Autoware has processed the bag.",
    )
    add_launch_arg(
        "player_max_rate",
        default_value="1.0",
        description="Used with player_control:=stepped. Player rate while Autoware keeps up.",
    )
    add_launch_arg(
        "player_step_timeout",
        default_value="5.0",
        description="Used with player_control:=stepped. Wall seconds to wait for the done topics before playing on (a scan a node drops never produces output).",
    )
    add_launch_arg(
        "player_trigger_topic",
        default_value="",
        description="Used with player_control:=stepped. A played topic with one message per lidar scan; the player is held after each message until the done topics have reached it. Empty: fixed steps of player_step_sec.",
    )
    add_launch_arg(
        "player_step_sec",
        default_value="0.1",
        description="Used with player_control:=stepped. Bag seconds between two checks of the done topic.",
    )
    add_launch_arg(
        "player_done_tolerance",
        default_value="0.3",
        description="Used with player_control:=stepped. Bag seconds the done topic may lag behind the bag clock.",
    )
    add_launch_arg(
        "play_ready_subscriber_regex",
        default_value=r"^/sensing/lidar/.*_packets$,^/sensing/lidar/.*/pointcloud_raw(_ex)?$,^/tf$",
        description="Used with play_start:=ready. Comma separated regexes. Every topic played from the rosbag that matches one of them must have a subscriber.",
    )
    add_launch_arg(
        "play_ready_publisher_topics",
        default_value="",
        description="Used with play_start:=ready. Comma separated topics that must have a publisher. If omitted, the degradation topic (argument, then scenario, then /perception/object_recognition/objects). Set 'None' to disable.",
    )
    add_launch_arg(
        "play_ready_connected_regex",
        default_value=r"^/perception/object_recognition/detection/.*objects$",
        description="Used with play_start:=ready. Comma separated regexes. Every matching topic that has a subscriber must also have a publisher. Set 'None' to disable.",
    )
    add_launch_arg(
        "play_ready_settle_time",
        default_value="2.0",
        description="Used with play_start:=ready. Seconds (wall time) for which the ready condition must hold continuously.",
    )
    add_launch_arg(
        "with_autoware",
        default_value="true",
        description="Whether to launch Autoware or not. set false if Autoware is started on a different PC.",
    )
    add_launch_arg(
        "record_only",
        default_value="false",
        description="Do only bag record without starting evaluator node",
    )
    add_launch_arg(
        "override_topics_regex",
        default_value="",
        description=r"use allowlist. Ex: override_topics_regex:=\^/tf\$\|/sensing/lidar/concatenated/pointcloud\|\^/perception/.\*/objects\$",
    )
    add_launch_arg(
        "storage",
        default_value="mcap",
        description="select output rosbag storage type mcap or sqlite3",
    )
    add_launch_arg(
        "remap_arg",
        default_value="",
        description="use comma separated string. Ex: remap_arg:=/tf,/sensing/lidar/concatenated/pointcloud",
    )
    add_launch_arg(
        "remap_profile",
        default_value="",
        description="Specify the name of the remap profile to remap topics. config/publish_and_remap/{profile_name}.yaml. Ex: remap_profile:=x2",
    )
    add_launch_arg(
        "publish_profile",
        default_value="",
        description="Specify the name of the topics profile to publish topics. config/publish_and_remap/{profile_name}.yaml. Ex: publish_profile:=planning_control",
    )
    add_launch_arg(
        "record_profile",
        default_value="",
        description="Specify the name of the record profile to control which topics are recorded. config/record/{profile_name}.yaml. Defaults to use_case name. Ex: record_profile:=planning_control",
    )
    add_launch_arg(
        "publish_topic_from_rosbag",
        default_value="",
        description="The topic to publish in rosbag before play rosbag. Using comma separated string.",
    )
    add_launch_arg(
        "with_optional_nodes",
        default_value="",
        description="Launch other optional nodes. Using comma separated string. Currently available is 2d_detector and 3d_detector. Ex: with_optional_nodes:=2d_detector",
    )
    return launch_arguments


def is_arg_valid(conf: dict) -> LogInfo | None:
    # check conf
    if conf["dataset_dir"] != "" and conf["t4_dataset_path"] != "":
        return [
            LogInfo(
                msg="Both dataset_dir and t4_dataset_path are specified. Only one of them can be specified."
            )
        ]
    if conf["t4_dataset_path"] != "" and conf["t4_dataset_id"] == "":
        return [LogInfo(msg="t4_dataset_id is required when passing t4_dataset_path.")]
    if conf["remap_arg"] != "" and conf["remap_profile"] != "":
        return [
            LogInfo(
                msg="Both remap_arg and remap_profile are specified. Only one of them can be specified."
            )
        ]
    return None


def load_scenario(scenario_path: Path) -> dict:
    with scenario_path.open() as scenario_file:
        return yaml.safe_load(scenario_file)


def get_dataset_index_from_conf(conf: dict, datasets: list[dict]) -> int | str:
    if conf["t4_dataset_path"] != "":
        return extract_index_from_id(conf["t4_dataset_id"], datasets)
    return get_dataset_index(conf["dataset_index"], len(datasets))


def update_conf_with_dataset_info(
    conf: dict,
    t4_dataset_path: Path,
    yaml_obj: dict,
    dataset_info: dict,
    output_dir: Path,
) -> None:
    conf["vehicle_id"] = dataset_info["VehicleId"]
    # TODO: validate the content of InitialPose, DirectInitialPose, GoalPose, and GoalMethod
    conf["initial_pose"] = json.dumps(dataset_info.get("InitialPose", {}))
    conf["direct_initial_pose"] = json.dumps(dataset_info.get("DirectInitialPose", {}))
    conf["goal_pose"] = json.dumps(dataset_info.get("GoalPose", {}))
    conf["goal_method"] = dataset_info.get("goal_method", "set_goal_from_scenario")
    conf["time_offset"] = json.dumps(dataset_info.get("time_offset", {}))
    conf["t4_dataset_path"] = t4_dataset_path.as_posix()
    if "vehicle_model" not in conf:
        conf["vehicle_model"] = yaml_obj["VehicleModel"]
    if "sensor_model" not in conf:
        conf["sensor_model"] = yaml_obj["SensorModel"]
    conf["map_path"] = t4_dataset_path.joinpath("map").as_posix()
    conf["input_bag"] = t4_dataset_path.joinpath("input_bag").as_posix()
    conf["result_jsonl_path"] = output_dir.joinpath("result.jsonl").as_posix()
    conf["result_bag_path"] = output_dir.joinpath("result_bag").as_posix()
    conf["result_archive_path"] = output_dir.joinpath("result_archive").as_posix()
    conf["use_case"] = yaml_obj["Evaluation"]["UseCaseName"]

    if conf["use_case"] in [
        "all_components",
        "perception",
        "perception_fp",
        "ground_segmentation",
        "time_step_based_trajectory",
    ]:
        conf["record_only"] = "true"

    if conf["use_case"] in ["perception_reproducer"]:
        conf["timeout_s"] = yaml_obj["Evaluation"]["Conditions"]["timeout_s"]

    # higher priority to argument than scenario
    if conf["publish_profile"] == "" and yaml_obj.get("publish_profile"):
        conf["publish_profile"] = yaml_obj["publish_profile"]


def prepare_paths(conf: dict) -> tuple[Path, Path, Path]:
    scenario_path = Path(conf["scenario_path"])
    dataset_dir = scenario_path.parent if conf["dataset_dir"] == "" else Path(conf["dataset_dir"])
    output_dir = create_output_dir(conf["output_dir"], scenario_path)
    conf["output_dir"] = output_dir.as_posix()
    return scenario_path, dataset_dir, output_dir


def keep_rosbag_compatibility(input_bag: str) -> str:
    """Keep compatibility of metadata.yaml between rosbag2 version humble and jazzy."""
    # check rosbag format version by checking metadata.yaml
    metadata_file = Path(input_bag) / "metadata.yaml"
    with metadata_file.open("r") as f:
        metadata = yaml.safe_load(f)
    rosbag2_bagfile_information = metadata["rosbag2_bagfile_information"]

    # create tmp directory
    tmp_dir = Path(tempfile.mkdtemp(prefix="humble_bag_"))
    tmp_metadata_file = tmp_dir / "metadata.yaml"
    mcap_files = list(Path(input_bag).glob("*.mcap"))
    db3_files = list(Path(input_bag).glob("*.db3"))
    if mcap_files and db3_files:
        err_msg = f"Both mcap and sqlite3 files exist in the rosbag directory: {input_bag}"
        raise RuntimeError(err_msg)
    for bag_path in mcap_files + db3_files:
        tmp_bag_path = tmp_dir / bag_path.name
        tmp_bag_path.symlink_to(bag_path.resolve())

    # create metadata.yaml in tmp directory
    mapping = {
        "reliable": 1,
        "best_effort": 2,
        "transient_local": 1,
        "volatile": 2,
        "keep_last": 1,
        "automatic": 1,
    }

    rosbag2_bagfile_information["version"] = HUMBLE_ROSBAG2_METADATA_VERSION
    for topic_with_message_count in rosbag2_bagfile_information["topics_with_message_count"]:
        topic_metadata = topic_with_message_count["topic_metadata"]

        if isinstance(topic_metadata["offered_qos_profiles"], str):  # serialized as str in humble
            offered_qos_profiles = yaml.safe_load(topic_metadata["offered_qos_profiles"])
            if offered_qos_profiles is None:
                continue
            topic_metadata["offered_qos_profiles"] = offered_qos_profiles
        for offered_qos_profiles in topic_metadata["offered_qos_profiles"]:
            offered_qos_profiles["reliability"] = mapping.get(
                offered_qos_profiles["reliability"], offered_qos_profiles["reliability"]
            )
            offered_qos_profiles["durability"] = mapping.get(
                offered_qos_profiles["durability"], offered_qos_profiles["durability"]
            )
            offered_qos_profiles["history"] = mapping.get(
                offered_qos_profiles["history"], offered_qos_profiles["history"]
            )
            offered_qos_profiles["liveliness"] = mapping.get(
                offered_qos_profiles["liveliness"], offered_qos_profiles["liveliness"]
            )
        topic_metadata["offered_qos_profiles"] = yaml.safe_dump(
            topic_metadata["offered_qos_profiles"], default_flow_style=False
        ).strip()
    with tmp_metadata_file.open("w") as f:
        yaml.safe_dump(metadata, f, sort_keys=False)
    return tmp_dir.as_posix()


def ensure_arg_compatibility(context: LaunchContext) -> list:
    conf = context.launch_configurations
    is_valid = is_arg_valid(conf)
    if is_valid is not None:
        return is_valid

    scenario_path, dataset_dir, output_dir = prepare_paths(conf)
    yaml_obj = load_scenario(scenario_path)
    datasets = yaml_obj["Evaluation"]["Datasets"]
    dataset_index = get_dataset_index_from_conf(conf, datasets)
    if isinstance(dataset_dir, str):
        return [LogInfo(msg=dataset_index)]

    k, v = next(iter(datasets[dataset_index].items()))
    t4_dataset_path = (
        Path(conf["t4_dataset_path"]) if conf["t4_dataset_path"] != "" else dataset_dir.joinpath(k)
    )  # Do not update if t4_dataset_path is set by argument. If not, create t4_dataset_path from data_dir
    update_conf_with_dataset_info(conf, t4_dataset_path, yaml_obj, v, output_dir)

    # TODO: remove this when DLR update jazzy and all rosbags are in jazzy format.
    conf["input_bag"] = keep_rosbag_compatibility(conf["input_bag"])

    return [
        LogInfo(
            msg=f"{t4_dataset_path=}, {dataset_index=}, {output_dir=}, use_case={conf['use_case']}",
        ),
        LogInfo(
            msg=f"{check_launch_component(conf)=}",
        ),
        LogInfo(
            msg=f"{conf['time_offset']=}",
        ),
        LogInfo(
            msg=f"{conf['initial_pose']=}, {conf['direct_initial_pose']=}",
        ),
        LogInfo(
            msg=f"{conf['goal_pose']=}",
        ),
        LogInfo(
            msg=f"goal_method={conf.get('goal_method')}",
        ),
    ]


def add_use_case_arguments(context: LaunchContext) -> list:
    conf = context.launch_configurations
    launch_config = import_module(f"driving_log_replayer_v2.launch.{conf['use_case']}")
    use_case_launch_arg: list = launch_config.USE_CASE_ARGS
    if len(use_case_launch_arg) == 0:
        return [LogInfo(msg="no use case launch argument")]
    return use_case_launch_arg
