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

from launch import LaunchContext
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events.process import ProcessExited

from driving_log_replayer_v2.launch.argument import ensure_arg_compatibility
from driving_log_replayer_v2.launch.argument import get_launch_arguments


def parse_launch_arguments(context: LaunchContext) -> list:
    launch_args = []
    conf = context.launch_configurations
    for k, v in conf.items():
        if v != "" and v is not None:
            launch_args.append(f"{k}:={v}")
    return launch_args


def fail_on_post_process_error(event: ProcessExited, _context: LaunchContext) -> None:
    """
    Make the whole launch exit non-zero when the post process (scoring) failed.

    The child launches run as separate processes, so without this the top-level launch exits 0
    even when scoring died, and a caller cannot tell a finished case from a crashed one.
    """
    if event.returncode != 0:
        msg = f"post_process exited with code {event.returncode}: the evaluation did not finish"
        raise RuntimeError(msg)


def launch_setup(context: LaunchContext) -> list:
    arguments = parse_launch_arguments(context)
    launch_base_cmd = ["ros2", "launch", "driving_log_replayer_v2"]
    # Specify the output dir from the parent because it will be created in the child process if the output dir is not specified.
    output_dir = context.launch_configurations.get("output_dir")
    launch_post_fix = [f"output_dir:={output_dir}", *arguments]

    pre_process_cmd = [*launch_base_cmd, "pre_process.launch.py", *launch_post_fix]
    pre_process = ExecuteProcess(cmd=pre_process_cmd, output="screen", name="pre_process")
    simulation_cmd = [*launch_base_cmd, "simulation.launch.py", *launch_post_fix]
    simulation = ExecuteProcess(cmd=simulation_cmd, output="screen", name="simulation")
    start_simulation = RegisterEventHandler(
        OnProcessExit(
            target_action=pre_process,
            on_exit=[LogInfo(msg="Pre-process done. start Simulation"), simulation],
        )
    )
    post_process_cmd = [*launch_base_cmd, "post_process.launch.py", *launch_post_fix]
    post_process = ExecuteProcess(cmd=post_process_cmd, output="screen", name="post_process")
    start_post_process = RegisterEventHandler(
        OnProcessExit(
            target_action=simulation,
            on_exit=[LogInfo(msg="Simulation done. start Post-process"), post_process],
        )
    )
    fail_on_post_process_exit = RegisterEventHandler(
        OnProcessExit(target_action=post_process, on_exit=fail_on_post_process_error)
    )
    log_args = LogInfo(msg=f"{arguments=}")

    return [log_args, pre_process, start_simulation, start_post_process, fail_on_post_process_exit]


def generate_launch_description() -> LaunchDescription:
    launch_arguments = get_launch_arguments()
    return LaunchDescription(
        [
            *launch_arguments,
            OpaqueFunction(function=ensure_arg_compatibility),
            OpaqueFunction(function=launch_setup),
        ],
    )
