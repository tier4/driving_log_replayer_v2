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

# cspell:ignore getaffinity

from collections.abc import Callable
from dataclasses import dataclass
import json
import os
from os.path import expandvars
from pathlib import Path
import shutil

from launch import LaunchContext
from launch import LaunchDescription
from launch.action import Action
from launch.actions import ExecuteLocal
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit

from driving_log_replayer_v2.ground_segmentation.runner import (
    evaluate as evaluate_ground_segmentation,
)
from driving_log_replayer_v2.launch.argument import add_use_case_arguments
from driving_log_replayer_v2.launch.argument import ensure_arg_compatibility
from driving_log_replayer_v2.launch.argument import get_launch_arguments
from driving_log_replayer_v2.perception.runner import evaluate as evaluate_perception
from driving_log_replayer_v2.perception_fp.runner import evaluate as evaluate_perception_fp
from driving_log_replayer_v2.result import append_post_process_error
from driving_log_replayer_v2.result import MultiResultEditor
from driving_log_replayer_v2.result import ResultAnalyzer
from driving_log_replayer_v2.rosbag import create_metadata_yaml
from driving_log_replayer_v2.traffic_light.runner import evaluate as evaluate_traffic_light


def _evaluate_or_mark_failed(
    result_jsonl_path: str, evaluate: Callable[..., None], *args: str
) -> None:
    """Run a use case's evaluation; on error, append a failed result line and re-raise."""
    try:
        evaluate(*args)
    except Exception as e:
        append_post_process_error(result_jsonl_path, e)
        raise


@dataclass(frozen=True, slots=True)
class ProcessInfo:
    process_list: list[Action]
    last_action: Action | None


def localization(conf: dict[str, str]) -> ProcessInfo:
    if conf["enable_analysis"] != "true":
        return ProcessInfo(
            process_list=[LogInfo(msg="skip localization analysis.")], last_action=None
        )
    localization_analysis_cmd = [
        "ros2",
        "run",
        "autoware_localization_evaluation_scripts",
        "analyze_rosbags_parallel.py",
        f"{conf['output_dir']}",
        "--save_dir_relative",
        "result_archive",
        "--topic_reference",
        "/localization/reference_kinematic_state",
        "--scenario_file",
        f"{conf['scenario_path']}",
    ]
    localization_analysis = ExecuteProcess(
        cmd=localization_analysis_cmd, output="screen", name="localization_analyze"
    )
    localization_update_jsonl_cmd = [
        "ros2",
        "run",
        "driving_log_replayer_v2",
        "localization_update_result_jsonl.py",
        f"{conf['output_dir']}/result.jsonl",
        f"{conf['output_dir']}/result_archive",
    ]
    localization_update_jsonl = ExecuteProcess(
        cmd=localization_update_jsonl_cmd, output="screen", name="localization_update"
    )
    localization_update_event_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=localization_analysis,
            on_exit=[localization_update_jsonl],
        )
    )
    return ProcessInfo(
        process_list=[
            LogInfo(msg="run localization analysis."),
            localization_analysis,
            localization_update_event_handler,
        ],
        last_action=localization_update_jsonl,
    )


def last_result_success(result_jsonl: Path) -> bool:
    """Return Result.Success of the last line of result.jsonl (False if it cannot be read)."""
    try:
        last = result_jsonl.read_text().strip().splitlines()[-1]
        return bool(json.loads(last)["Result"]["Success"])
    except (OSError, IndexError, KeyError, ValueError):
        return False


def score_workers(value: str) -> int:
    """Return the number of scoring processes for the `score_workers` launch argument."""
    if value.strip().lower() == "auto":
        return max(1, min(16, len(os.sched_getaffinity(0)), _cgroup_cpu_limit()))
    return max(1, int(value))


def _cgroup_cpu_limit() -> int:
    """CPUs allowed by the cgroup v2 quota (cpu.max), e.g. a pod CPU limit; 1024 if unlimited."""
    try:
        quota, period = Path("/sys/fs/cgroup/cpu.max").read_text().split()[:2]
    except (OSError, ValueError):
        return 1024
    if quota == "max":
        return 1024
    return max(1, int(int(quota) // int(period)))


def perception() -> ProcessInfo:
    def _run_perception_and_replace_rosbag(context: LaunchContext) -> list:
        conf = context.launch_configurations

        absolute_result_jsonl_path = Path(expandvars(conf["result_jsonl_path"]))
        absolute_result_jsonl_path.unlink()
        # evaluation_only_on_success: always write the small copy; once the verdict is known,
        # a passed case keeps only the small copy, a failed one keeps the full replay bag for
        # review (and the small copy, with the evaluation topics, in the result archive).
        on_success = conf["result_bag_mode"] == "evaluation_only_on_success"
        # an explicit DLR2_SCORE_WORKERS in the environment wins over the launch argument
        os.environ.setdefault(
            "DLR2_SCORE_WORKERS", str(score_workers(conf.get("score_workers", "1")))
        )
        cache_dir = Path(conf["result_bag_path"]).parent.joinpath("score_cache")
        if conf.get("score_speculative", "false") == "true":
            os.environ.setdefault("DLR2_SCORE_CACHE", cache_dir.as_posix())
        _evaluate_or_mark_failed(
            conf["result_jsonl_path"],
            evaluate_perception,
            conf["scenario_path"],
            conf["result_bag_path"],
            conf["t4_dataset_path"],
            conf["result_jsonl_path"],
            conf["result_archive_path"],
            conf["storage"],
            conf["evaluation_detection_topic_regex"],
            conf["evaluation_tracking_topic_regex"],
            conf["evaluation_prediction_topic_regex"],
            conf["degradation_topic"],
            conf["ignore_frames"],
            conf["ignore_target_uuids"],
            conf["enable_metrics_details"],
            conf["enable_analysis"],
            conf["analysis_max_distance"],
            conf["analysis_distance_interval"],
            "evaluation_only" if on_success else conf["result_bag_mode"],
        )
        shutil.rmtree(cache_dir, ignore_errors=True)  # speculative scoring results, not a result
        copy_path = Path(conf["result_archive_path"]).joinpath("result_bag")
        if on_success and not last_result_success(absolute_result_jsonl_path):
            shutil.move(
                copy_path.as_posix(), copy_path.with_name("result_bag_evaluation").as_posix()
            )
            return [
                LogInfo(msg="perception post process finished (failed case: full result bag kept).")
            ]
        shutil.rmtree(
            Path(conf["result_bag_path"]).as_posix(),
        )
        shutil.move(
            copy_path.as_posix(),
            Path(conf["result_bag_path"]).as_posix(),
        )
        return [LogInfo(msg="perception post process finished.")]

    perception_action = OpaqueFunction(function=_run_perception_and_replace_rosbag)
    return ProcessInfo(
        process_list=[LogInfo(msg="run perception analysis."), perception_action],
        last_action=perception_action,
    )


def perception_fp() -> ProcessInfo:
    def _run_perception_fp(context: LaunchContext) -> list:
        conf = context.launch_configurations

        absolute_result_jsonl_path = Path(expandvars(conf["result_jsonl_path"]))
        absolute_result_jsonl_path.unlink()
        _evaluate_or_mark_failed(
            conf["result_jsonl_path"],
            evaluate_perception_fp,
            conf["scenario_path"],
            conf["result_bag_path"],
            conf["t4_dataset_path"],
            conf["result_jsonl_path"],
            conf["result_archive_path"],
            conf["storage"],
            conf["evaluation_pointcloud_topic"],
            conf["evaluation_object_topic"],
            conf["enable_analysis"],
        )
        shutil.rmtree(
            Path(conf["result_bag_path"]).as_posix(),
        )
        shutil.move(
            Path(conf["result_archive_path"]).joinpath("result_bag").as_posix(),
            Path(conf["result_bag_path"]).as_posix(),
        )
        return [LogInfo(msg="perception_fp post process finished.")]

    perception_fp_action = OpaqueFunction(function=_run_perception_fp)
    return ProcessInfo(
        process_list=[LogInfo(msg="run perception_fp analysis."), perception_fp_action],
        last_action=perception_fp_action,
    )


def ground_segmentation() -> ProcessInfo:
    def _run_ground_segmentation(context: LaunchContext) -> list:
        conf = context.launch_configurations

        absolute_result_jsonl_path = Path(expandvars(conf["result_jsonl_path"]))
        absolute_result_jsonl_path.unlink()
        _evaluate_or_mark_failed(
            conf["result_jsonl_path"],
            evaluate_ground_segmentation,
            conf["scenario_path"],
            conf["result_bag_path"],
            conf["t4_dataset_path"],
            conf["result_jsonl_path"],
            conf["result_archive_path"],
            conf["storage"],
            conf["evaluation_topic"],
            conf["enable_analysis"],
        )
        shutil.rmtree(
            Path(conf["result_bag_path"]).as_posix(),
        )
        shutil.move(
            Path(conf["result_archive_path"]).joinpath("result_bag").as_posix(),
            Path(conf["result_bag_path"]).as_posix(),
        )
        return [LogInfo(msg="ground_segmentation post process finished.")]

    ground_segmentation_action = OpaqueFunction(function=_run_ground_segmentation)
    return ProcessInfo(
        process_list=[LogInfo(msg="run ground_segmentation analysis."), ground_segmentation_action],
        last_action=ground_segmentation_action,
    )


def traffic_light() -> ProcessInfo:
    def _run_traffic_light(context: LaunchContext) -> list:
        conf = context.launch_configurations

        absolute_result_jsonl_path = Path(expandvars(conf["result_jsonl_path"]))
        absolute_result_jsonl_path.unlink()
        _evaluate_or_mark_failed(
            conf["result_jsonl_path"],
            evaluate_traffic_light,
            conf["scenario_path"],
            conf["result_bag_path"],
            conf["t4_dataset_path"],
            conf["result_jsonl_path"],
            conf["result_archive_path"],
            conf["storage"],
            "",  # use degradation_topic of the scenario
            conf["enable_analysis"],
        )
        shutil.rmtree(
            Path(conf["result_bag_path"]).as_posix(),
        )
        shutil.move(
            Path(conf["result_archive_path"]).joinpath("result_bag").as_posix(),
            Path(conf["result_bag_path"]).as_posix(),
        )
        return [LogInfo(msg="traffic_light post process finished.")]

    traffic_light_action = OpaqueFunction(function=_run_traffic_light)
    return ProcessInfo(
        process_list=[LogInfo(msg="run traffic_light analysis."), traffic_light_action],
        last_action=traffic_light_action,
    )


def planning_control(conf: dict[str, str]) -> ProcessInfo:
    # merge diagnostic result.jsonl
    diag_result_path = Path(conf["result_archive_path"]).joinpath("diag_result.jsonl")
    planning_factor_result_path = Path(conf["result_archive_path"]).joinpath(
        "planning_factor_result.jsonl"
    )
    metric_result_path = Path(conf["result_archive_path"]).joinpath("metric_result.jsonl")
    result_paths = [Path(conf["result_jsonl_path"]).as_posix()]

    if diag_result_path.exists():
        result_paths.append(diag_result_path.as_posix())
    if planning_factor_result_path.exists():
        result_paths.append(planning_factor_result_path.as_posix())
    if metric_result_path.exists():
        result_paths.append(metric_result_path.as_posix())

    if len(result_paths) == 1:
        process_list = [LogInfo(msg="No additional result.jsonl found. Abort merging result.jsonl")]
    else:
        multi_result_editor = MultiResultEditor(result_paths)
        multi_result_editor.write_back_result()
        process_list = [LogInfo(msg="Merge results")]

    ts_info = time_step_based_trajectory(conf)
    process_list.extend(ts_info.process_list)
    return ProcessInfo(process_list=process_list, last_action=ts_info.last_action)


def time_step_based_trajectory(conf: dict[str, str]) -> ProcessInfo:
    # This use_case is record_only so not create result_archive directory.
    Path(conf["result_archive_path"]).mkdir(parents=True, exist_ok=True)
    optimized_result_archive_path = Path(conf["result_archive_path"]).joinpath("optimized")
    raw_result_archive_path = Path(conf["result_archive_path"]).joinpath("raw")
    optimized_result_archive_path.mkdir(parents=True, exist_ok=True)
    raw_result_archive_path.mkdir(parents=True, exist_ok=True)

    optimized_analysis_cmd = [
        "ros2",
        "launch",
        "autoware_planning_data_analyzer",
        "planning_data_analyzer.launch.xml",
        f"bag_path:={conf['result_bag_path']}/result_bag_0.mcap",
        f"output_dir:={optimized_result_archive_path}",
        f"vehicle_model:={conf['vehicle_model']}",
        "trajectory_topic:=/planning/trajectory",
        "open_loop_metric_variant:=optimized",
        f"gt_source_mode:={conf['gt_source_mode']}",
        f"gt_trajectory_topic:={conf['gt_trajectory_topic']}",
        f"gt_sync_tolerance_ms:={conf['gt_sync_tolerance_ms']}",
    ]
    raw_analysis_cmd = [
        "ros2",
        "launch",
        "autoware_planning_data_analyzer",
        "planning_data_analyzer.launch.xml",
        f"bag_path:={conf['result_bag_path']}/result_bag_0.mcap",
        f"output_dir:={raw_result_archive_path}",
        f"vehicle_model:={conf['vehicle_model']}",
        "trajectory_topic:=/planning/trajectory_generator/neural_network_based_planner/diffusion_planner_node/output/trajectory",
        "open_loop_metric_variant:=raw",
        f"gt_source_mode:={conf['gt_source_mode']}",
        f"gt_trajectory_topic:={conf['gt_trajectory_topic']}",
        f"gt_sync_tolerance_ms:={conf['gt_sync_tolerance_ms']}",
    ]

    optimized_analysis = ExecuteProcess(
        cmd=optimized_analysis_cmd, output="screen", name="time_step_analysis_optimized"
    )
    raw_analysis = ExecuteProcess(
        cmd=raw_analysis_cmd, output="screen", name="time_step_analysis_raw"
    )
    start_raw_analysis_on_optimized_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=optimized_analysis,
            on_exit=[
                LogInfo(
                    msg="run time_step_based_trajectory analysis for raw diffusion trajectory."
                ),
                raw_analysis,
            ],
        )
    )

    return ProcessInfo(
        process_list=[
            LogInfo(msg="run time_step_based_trajectory analysis for optimized trajectory."),
            optimized_analysis,
            start_raw_analysis_on_optimized_exit,
        ],
        last_action=raw_analysis,
    )


def post_process(context: LaunchContext) -> list:
    conf = context.launch_configurations
    create_metadata_yaml(conf["result_bag_path"])

    use_case_process = {
        "localization": lambda: localization(conf),
        "perception": perception,
        "perception_fp": perception_fp,
        "ground_segmentation": ground_segmentation,
        "traffic_light": traffic_light,
        "planning_control": lambda: planning_control(conf),
        "time_step_based_trajectory": lambda: time_step_based_trajectory(conf),
    }
    if conf["use_case"] in use_case_process:
        process_info = use_case_process[conf["use_case"]]()
    else:
        process_info = ProcessInfo(
            process_list=[LogInfo(msg=f"{conf['use_case']} does not have specific post process.")],
            last_action=None,
        )

    def _run_analyze_results(context: LaunchContext) -> list:
        conf = context.launch_configurations

        result_analyzer = ResultAnalyzer(
            Path(conf["result_jsonl_path"]),
            Path(conf["result_archive_path"]),
        )
        result_analyzer.analyze_results()
        return [LogInfo(msg="analyze results finished.")]

    if isinstance(process_info.last_action, ExecuteLocal):
        return [
            *process_info.process_list,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=process_info.last_action,
                    on_exit=[
                        LogInfo(msg="start analyzing results."),
                        OpaqueFunction(function=_run_analyze_results),
                    ],
                )
            ),
        ]
    if isinstance(process_info.last_action, OpaqueFunction):
        # NOTE: OpaqueFunction blocks the launch thread so seems to guarantee the execution order.
        return [
            *process_info.process_list,
            LogInfo(msg="start analyzing results."),
            OpaqueFunction(function=_run_analyze_results),
        ]

    return [
        *process_info.process_list,
        LogInfo(msg="start analyzing results."),
        OpaqueFunction(function=_run_analyze_results),
    ]


def generate_launch_description() -> LaunchDescription:
    launch_arguments = get_launch_arguments()
    return LaunchDescription(
        [
            *launch_arguments,
            OpaqueFunction(function=ensure_arg_compatibility),
            OpaqueFunction(function=add_use_case_arguments),
            OpaqueFunction(function=post_process),
        ],
    )
