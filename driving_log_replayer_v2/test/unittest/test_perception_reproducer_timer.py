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
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")

SCRIPTS_DIR = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

from perception_reproducer_evaluator_node import EvaluatorState  # noqa: E402
from perception_reproducer_evaluator_node import PerceptionReproducerEvaluator  # noqa: E402

from driving_log_replayer_v2.evaluator import DLREvaluatorV2  # noqa: E402


def test_timer_cb_invokes_ros_clock_stopped_handler(monkeypatch: pytest.MonkeyPatch) -> None:
    evaluator = object.__new__(PerceptionReproducerEvaluator)
    stamp = SimpleNamespace(sec=10, nanosec=0)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp))
    state = EvaluatorState(all_evaluators={}, timeout_s=120.0)
    result_writer = MagicMock()
    pass_writer = MagicMock()
    fail_writer = MagicMock()
    write_and_publish = MagicMock()

    monkeypatch.setattr(evaluator, "get_clock", lambda: clock, raising=False)
    monkeypatch.setattr(evaluator, "_prev_time", stamp, raising=False)
    monkeypatch.setattr(evaluator, "_current_time", stamp, raising=False)
    monkeypatch.setattr(
        evaluator, "_clock_stop_counter", DLREvaluatorV2.COUNT_SHUTDOWN_NODE - 1, raising=False
    )
    monkeypatch.setattr(evaluator, "_evaluator_state", state, raising=False)
    monkeypatch.setattr(evaluator, "_result_writer", result_writer, raising=False)
    monkeypatch.setattr(evaluator, "_pass_result_writer", pass_writer, raising=False)
    monkeypatch.setattr(evaluator, "_fail_result_writer", fail_writer, raising=False)
    monkeypatch.setattr(evaluator, "_pub_result", MagicMock(), raising=False)
    monkeypatch.setattr(evaluator, "_check_timeout_conditions", MagicMock(), raising=False)
    monkeypatch.setattr(
        evaluator,
        "_aggregate_results",
        MagicMock(return_value={"Result": {"Summary": "{}"}}),
        raising=False,
    )
    monkeypatch.setattr(evaluator, "_write_and_publish_result", write_and_publish, raising=False)
    monkeypatch.setattr(evaluator, "get_logger", MagicMock(), raising=False)
    monkeypatch.setattr("perception_reproducer_evaluator_node.rclpy.shutdown", MagicMock())
    monkeypatch.setattr("driving_log_replayer_v2.evaluator.rclpy.shutdown", MagicMock())

    evaluator.timer_cb()

    assert state.test_ended is True
    write_and_publish.assert_called_once()
    main_result = write_and_publish.call_args.args[0]
    assert main_result["Result"]["Success"] is False
    assert main_result["Frame"]["TerminationReason"] == "ROS Clock Stopped"
    pass_writer.close.assert_called_once()
    fail_writer.close.assert_called_once()
    assert result_writer.close.call_count == 2  # noqa: PLR2004
