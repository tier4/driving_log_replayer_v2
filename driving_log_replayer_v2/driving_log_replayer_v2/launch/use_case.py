# Copyright (c) 2022 TIER IV.inc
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


from importlib import import_module
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import UnsetEnvironmentVariable
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import Node
from launch_ros.actions import PushRosNamespace
from launch_ros.actions import SetParameter
from rosidl_runtime_py import message_to_ordereddict

from driving_log_replayer_v2.launch.argument import add_use_case_arguments
from driving_log_replayer_v2.launch.rosbag import is_set_goal
from driving_log_replayer_v2.launch.rosbag import launch_bag_player
from driving_log_replayer_v2.launch.rosbag import launch_bag_recorder
from driving_log_replayer_v2.launch.util import output_dummy_result_jsonl
from driving_log_replayer_v2.rosbag import RosbagReader
from driving_log_replayer_v2.shutdown_once import ShutdownOnce


def launch_autoware(context: LaunchContext) -> list:
    conf = context.launch_configurations
    if conf["with_autoware"] != "true":
        return [LogInfo(msg="Autoware is not launched. Only the evaluation node is launched.")]

    launch_args = {
        "map_path": conf["map_path"],
        "vehicle_model": conf["vehicle_model"],
        "sensor_model": conf["sensor_model"],
        "vehicle_id": conf["vehicle_id"],
    }

    # For perception_reproducer, use planning_simulator instead of logging_simulator
    if conf["use_case"] == "perception_reproducer":
        autoware_launch_file = Path(
            get_package_share_directory("autoware_launch"),
            "launch",
            "planning_simulator.launch.xml",
        )
    else:
        autoware_launch_file = Path(
            get_package_share_directory("autoware_launch"),
            "launch",
            "logging_simulator.launch.xml",
        )
        launch_args["launch_vehicle_interface"] = "true"
        launch_args["launch_system_monitor"] = "true"

    launch_config = import_module(f"driving_log_replayer_v2.launch.{conf['use_case']}")
    launch_args |= launch_config.AUTOWARE_ARGS
    return [
        GroupAction(
            [
                # launch Autoware after removing Qt plugin path set by cv2 (opencv-python)
                # in perception, install opencv-python through nuscenes-devkit, which sets QT_QPA_PLATFORM_PLUGIN_PATH and QT_PLUGIN_PATH
                UnsetEnvironmentVariable("QT_QPA_PLATFORM_PLUGIN_PATH"),
                UnsetEnvironmentVariable("QT_PLUGIN_PATH"),
                IncludeLaunchDescription(
                    AnyLaunchDescriptionSource(
                        autoware_launch_file.as_posix(),
                    ),
                    launch_arguments=launch_args.items(),
                ),
            ],
            scoped=True,  # Scoped to the Autoware group only, close the environment change
            forwarding=True,
        ),
    ]


def launch_camera_2d_detector(context: LaunchContext) -> list:
    """
    Launch the 2D detector (tensorrt_yolox, optionally bytetrack) for each camera of camera_ids.

    Runs the same single camera pipeline, model and parameter files as the vehicle; they are
    set in autoware_single_camera_2d_detection_launch and autoware_perception_config.
    """
    conf = context.launch_configurations
    camera_ids = [camera_id.strip() for camera_id in conf.get("camera_ids", "").split(",")]
    camera_ids = [camera_id for camera_id in camera_ids if camera_id]
    if not camera_ids:
        return [
            LogInfo(
                msg="2D detector cannot be launched because no camera IDs specified for 2D detector."
            )
        ]
    detector_launch_file = Path(
        get_package_share_directory("autoware_single_camera_2d_detection_launch"),
        "launch",
        "single_camera_2d_detection.launch.xml",
    )
    image_type = conf.get("image_type", "image_raw")
    # camera_2d_container: one component container per camera, so the decompressor and YOLOX
    # share the decoded image without a copy (intra-process), as on the vehicle. Without it the
    # detection launch starts them as standalone processes and every decoded image (~16 MB) is
    # serialized and copied between them.
    use_container = conf.get("camera_2d_container", "false") == "true"
    actions = []
    for camera_id in camera_ids:
        container_name = f"camera{camera_id}_2d_detection_container"
        arguments = {
            "camera_namespace": f"camera{camera_id}",
            "camera_index": camera_id,
            "input/image": f"/sensing/camera/camera{camera_id}/{image_type}",
            "use_bytetrack": conf.get("use_bytetrack", "false"),
        }
        group = [PushRosNamespace("/perception/object_recognition/detection")]
        if use_container:
            group.append(
                ComposableNodeContainer(
                    name=container_name,
                    namespace="",
                    package="rclcpp_components",
                    executable="component_container_mt",
                    output="screen",
                )
            )
            arguments["container"] = f"/perception/object_recognition/detection/{container_name}"
        group.append(
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(detector_launch_file.as_posix()),
                launch_arguments=arguments.items(),
            )
        )
        # scoped: the arguments of one camera do not leak into the next
        actions.append(GroupAction(group, scoped=True))
    return actions


def launch_optional_nodes(context: LaunchContext) -> list:
    nodes_list = context.launch_configurations["with_optional_nodes"].split(",")
    optional_nodes = []
    if "2d_detector" in nodes_list:
        optional_nodes.append(LogInfo(msg="launching 2D detector......"))
        optional_nodes.extend(launch_camera_2d_detector(context))
    if "3d_detector" in nodes_list:
        optional_nodes.append(LogInfo(msg="launching 3D detector......"))
        detector_launch_file = Path(
            get_package_share_directory("edge_auto_jetson_launch"),
            "launch",
            "camera_streampetr",
            "tensorrt_stream_petr.x2.launch.xml",
        )
        optional_nodes.append(
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(detector_launch_file.as_posix()),
            )
        )
    if len(optional_nodes) == 0:
        optional_nodes.append(LogInfo(msg="no optional nodes to launch."))
    return optional_nodes


def launch_map_height_fitter(context: LaunchContext) -> list:
    # Autoware specifications
    if context.launch_configurations.get("localization", "true") != "true":
        return [LogInfo(msg="map_height_fitter is not launched because localization is false")]

    fitter_launch_file = Path(
        get_package_share_directory("autoware_map_height_fitter"),
        "launch",
        "map_height_fitter.launch.xml",
    )
    return [IncludeLaunchDescription(AnyLaunchDescriptionSource(fitter_launch_file.as_posix()))]


def launch_evaluator_node(context: LaunchContext) -> list:
    conf = context.launch_configurations
    if conf["record_only"] != "false":
        # output dummy result for Evaluator
        output_dummy_result_jsonl(conf["result_jsonl_path"])
        return [LogInfo(msg="evaluator_node is not launched due to record only mode")]
    params = {
        # if use_case is perception_reproducer, use_sim_time is overridden to False
        "use_sim_time": conf["use_case"] != "perception_reproducer",
        "scenario_path": conf["scenario_path"],
        "t4_dataset_path": conf["t4_dataset_path"],
        "result_jsonl_path": conf["result_jsonl_path"],
        "result_archive_path": conf["result_archive_path"],
        "dataset_index": conf["dataset_index"],
        "rosbag_path": conf["input_bag"],
    }
    launch_config = import_module(f"driving_log_replayer_v2.launch.{conf['use_case']}")
    params |= launch_config.NODE_PARAMS

    evaluator_name = conf["use_case"] + "_evaluator"

    return [
        Node(
            package="driving_log_replayer_v2",
            namespace="/driving_log_replayer_v2",
            executable=evaluator_name + "_node.py",
            output="screen",
            name=evaluator_name,
            parameters=[params],
            on_exit=ShutdownOnce(),
        ),
    ]


def launch_topic_state_monitor(context: LaunchContext) -> list:
    conf = context.launch_configurations
    if conf["use_case"] != "localization":
        return [
            LogInfo(msg="topic_state_monitor is not launched because use_case is not localization.")
        ]
    # autoware_component_state_monitor launch
    component_state_monitor_launch_file = Path(
        get_package_share_directory("autoware_component_state_monitor"),
        "launch",
        "component_state_monitor.launch.py",
    )
    topic_monitor_config_path = Path(
        get_package_share_directory("driving_log_replayer_v2"),
        "config",
        conf["use_case"],
        "topic_state_monitor.yaml",
    )
    return [
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(component_state_monitor_launch_file.as_posix()),
            launch_arguments={
                "file": topic_monitor_config_path.as_posix(),
                "mode": "logging_simulation",
            }.items(),
        ),
    ]


def launch_initial_pose_node(context: LaunchContext) -> list:
    conf = context.launch_configurations
    initial_pose = conf["initial_pose"]
    direct_initial_pose = conf["direct_initial_pose"]

    if initial_pose == "{}" and direct_initial_pose == "{}":
        return [LogInfo(msg="initial_pose_node is not activated")]

    params = {
        # if use_case is perception_reproducer, use_sim_time is overridden to False
        "use_sim_time": conf["use_case"] != "perception_reproducer",
        "initial_pose": initial_pose,
        "direct_initial_pose": direct_initial_pose,
    }

    return [
        Node(
            package="driving_log_replayer_v2",
            namespace="/driving_log_replayer_v2",
            executable="initial_pose_node.py",
            output="screen",
            name="initial_pose_node",
            parameters=[params],
        ),
    ]


def launch_goal_pose_node(context: LaunchContext) -> list:
    conf = context.launch_configurations
    goal_method = conf.get("goal_method")
    goal_pose = conf["goal_pose"]

    if not is_set_goal(goal_method, goal_pose):
        return [
            LogInfo(msg="goal_pose_node is not activated (goal_method: play_route_from_rosbag)")
        ]

    if goal_method == "set_goal_from_rosbag":
        topic = "/localization/kinematic_state"
        reader = RosbagReader(conf["input_bag"], [topic])
        odom_msgs = reader.read_last_messages()
        if len(odom_msgs) == 0:
            return [
                LogInfo(
                    msg=f"goal_pose_node is not activated: {topic} message not found in rosbag: {conf['input_bag']}"
                ),
            ]
        goal_pose = json.dumps(message_to_ordereddict(odom_msgs[0][1].pose.pose))

    if goal_pose == "{}":
        return [
            LogInfo(
                msg="goal_pose_node is not activated (goal_method: set_goal_from_scenario but GoalPose is not specified)"
            )
        ]

    params = {
        # if use_case is perception_reproducer, use_sim_time is overridden to False
        "use_sim_time": conf["use_case"] != "perception_reproducer",
        "goal_pose": goal_pose,
    }

    return [
        Node(
            package="driving_log_replayer_v2",
            namespace="/driving_log_replayer_v2",
            executable="goal_pose_node.py",
            output="screen",
            name="goal_pose_node",
            parameters=[params],
        ),
    ]


def launch_use_case() -> list:
    return [
        # Once for all DLR-side nodes. Survives Autoware's scoped GroupAction (forwarding=True).
        SetParameter(name="use_sim_time", value=True),
        OpaqueFunction(function=add_use_case_arguments),  # after ensure_arg_compatibility
        OpaqueFunction(function=launch_autoware),
        OpaqueFunction(function=launch_optional_nodes),
        OpaqueFunction(function=launch_map_height_fitter),
        OpaqueFunction(function=launch_evaluator_node),
        OpaqueFunction(function=launch_bag_player),
        OpaqueFunction(function=launch_bag_recorder),
        OpaqueFunction(function=launch_topic_state_monitor),
        OpaqueFunction(function=launch_initial_pose_node),
        OpaqueFunction(function=launch_goal_pose_node),
    ]
