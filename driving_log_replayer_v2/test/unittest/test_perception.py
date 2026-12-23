# Copyright (c) 2023 TIER IV.inc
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

import sys

from perception_eval.common import DynamicObject
from perception_eval.common.dataset import FrameGroundTruth
from perception_eval.common.evaluation_task import EvaluationTask
from perception_eval.common.label import AutowareLabel
from perception_eval.common.label import Label
from perception_eval.common.schema import FrameID
from perception_eval.common.shape import Shape
from perception_eval.common.shape import ShapeType
from perception_eval.config import PerceptionEvaluationConfig
from perception_eval.evaluation.metrics import MetricsScoreConfig
from perception_eval.evaluation.result.object_result import DynamicObjectWithPerceptionResult
from perception_eval.evaluation.result.perception_frame_config import CriticalObjectFilterConfig
from perception_eval.evaluation.result.perception_frame_config import PerceptionPassFailConfig
from perception_eval.evaluation.result.perception_frame_result import PerceptionFrameResult
from pyquaternion import Quaternion
import pytest

from driving_log_replayer_v2.perception.models import Conditions
from driving_log_replayer_v2.perception.models import Criteria
from driving_log_replayer_v2.perception.models import Filter
from driving_log_replayer_v2.perception.models import Perception
from driving_log_replayer_v2.perception.models import PerceptionResult
from driving_log_replayer_v2.perception.models import PerceptionScenario
from driving_log_replayer_v2.scenario import load_sample_scenario


def test_scenario() -> None:
    scenario: PerceptionScenario = load_sample_scenario("perception", PerceptionScenario)
    assert scenario.Evaluation.Conditions.Criterion[0].CriteriaMethod == "num_gt_tp"
    assert scenario.Evaluation.Conditions.Criterion[1].CriteriaLevel == "easy"
    assert (
        scenario.include_use_case.Conditions.PlanningFactorConditions[0].topic
        == "/planning/planning_factors/obstacle_stop"
    )
    assert scenario.include_use_case.Conditions.PlanningFactorConditions[0].behavior == ["STOP"]


def test_scenario_criteria_custom_level() -> None:
    scenario: PerceptionScenario = load_sample_scenario(
        "perception",
        PerceptionScenario,
        "scenario.criteria.custom.yaml",
    )
    assert scenario.Evaluation.Conditions.Criterion[0].CriteriaMethod == [
        "metrics_score",
        "metrics_score_maph",
    ]
    assert scenario.Evaluation.Conditions.Criterion[0].CriteriaLevel == [10.0, 10.0]
    assert scenario.Evaluation.Conditions.Criterion[0].Filter.Distance is None


def test_filter_distance_omit_upper_limit() -> None:
    filter_condition = Filter(Distance="1.0-")
    assert filter_condition.Distance[0] == 1.0
    assert filter_condition.Distance[1] == sys.float_info.max


def test_filter_distance_is_not_number() -> None:
    with pytest.raises(ValueError):  # noqa
        Filter(Distance="a-b")


def test_filter_distance_element_is_not_two() -> None:
    with pytest.raises(ValueError):  # noqa
        Filter(Distance="1.0-2.0-3.0")


def test_filter_distance_min_max_reversed() -> None:
    with pytest.raises(ValueError):  # noqa
        Filter(Distance="2.0-1.0")


@pytest.fixture
def create_frame_result() -> PerceptionFrameResult:
    scenario: PerceptionScenario = load_sample_scenario("perception", PerceptionScenario)
    evaluation_config_dict = scenario.Evaluation.PerceptionEvaluationConfig[
        "evaluation_config_dict"
    ]
    critical_object_filter_config = scenario.Evaluation.CriticalObjectFilterConfig
    perception_pass_fail_config = scenario.Evaluation.PerceptionPassFailConfig
    evaluation_config_dict["label_prefix"] = "autoware"
    m_params: dict = {
        "target_labels": evaluation_config_dict["target_labels"],
        "center_distance_thresholds": evaluation_config_dict.get("center_distance_thresholds"),
        "plane_distance_thresholds": evaluation_config_dict.get("plane_distance_thresholds"),
        "iou_2d_thresholds": evaluation_config_dict.get("iou_2d_thresholds"),
        "iou_3d_thresholds": evaluation_config_dict.get("iou_3d_thresholds"),
    }
    evaluation_config: PerceptionEvaluationConfig = PerceptionEvaluationConfig(
        dataset_paths=["/tmp/dlr"],  # noqa
        frame_id="base_link",
        result_root_directory="/tmp/dlr/result/{TIME}",  # noqa
        evaluation_config_dict=evaluation_config_dict,
        load_raw_data=False,
    )

    return PerceptionFrameResult(
        object_results=None,
        nuscene_object_results=[],
        frame_ground_truth=FrameGroundTruth(123, "12", []),
        metrics_config=MetricsScoreConfig(
            EvaluationTask.DETECTION,
            **m_params,
        ),
        critical_object_filter_config=CriticalObjectFilterConfig(
            evaluation_config,
            critical_object_filter_config["target_labels"],
            max_x_position_list=critical_object_filter_config["max_x_position_list"],
            max_y_position_list=critical_object_filter_config["max_y_position_list"],
        ),
        frame_pass_fail_config=PerceptionPassFailConfig(
            evaluation_config,
            perception_pass_fail_config["target_labels"],
            matching_threshold_list=perception_pass_fail_config["matching_threshold_list"],
        ),
        unix_time=123,
        target_labels=[AutowareLabel.CAR],
    )


@pytest.fixture
def create_tp_normal() -> Perception:
    return Perception(
        name="criteria0",
        condition=Criteria(
            PassRate=95.0,
            CriteriaMethod="num_tp",
            CriteriaLevel="normal",
            Filter=Filter(Distance=None),
        ),
        total=99,
        passed=94,
    )


@pytest.fixture
def create_tp_hard() -> Perception:
    return Perception(
        name="criteria0",
        condition=Criteria(
            PassRate=95.0,
            CriteriaMethod="num_tp",
            CriteriaLevel="hard",
            Filter=Filter(Distance=None),
        ),
        total=99,
        passed=94,
    )


@pytest.fixture
def create_dynamic_object() -> DynamicObjectWithPerceptionResult:
    dynamic_obj = DynamicObject(
        123,
        FrameID.BASE_LINK,
        (1.0, 2.0, 3.0),
        Quaternion(),
        Shape(ShapeType.BOUNDING_BOX, (1.0, 1.0, 1.0)),
        (1.0, 2.0, 3.0),
        0.5,
        Label(AutowareLabel.CAR, "car"),
    )
    return DynamicObjectWithPerceptionResult(dynamic_obj, None, True)  # noqa


def test_perception_fail_has_no_object(
    create_tp_normal: Perception,
    create_frame_result: PerceptionFrameResult,
) -> None:
    evaluation_item = create_tp_normal
    result = create_frame_result
    # add no tp_object_results, fp_object_results
    frame_dict = evaluation_item.set_frame(result)
    # check total is not changed (skip count)
    assert evaluation_item.total == 99  # noqa
    assert evaluation_item.success is True  # default is True
    assert frame_dict == {"NoGTNoObj": 1}


def test_perception_success_tp_normal(
    create_tp_normal: Perception,
    create_frame_result: PerceptionFrameResult,
    create_dynamic_object: DynamicObjectWithPerceptionResult,
) -> None:
    evaluation_item = create_tp_normal
    result = create_frame_result
    tp_objects_results: list[DynamicObjectWithPerceptionResult] = [
        create_dynamic_object for i in range(5)
    ]
    fp_objects_results: list[DynamicObjectWithPerceptionResult] = [
        create_dynamic_object for i in range(5)
    ]
    result.pass_fail_result.tp_object_results = tp_objects_results
    result.pass_fail_result.fp_object_results = fp_objects_results
    # score 50.0 >= NORMAL(50.0)
    frame_dict = evaluation_item.set_frame(result)
    assert evaluation_item.success is True
    assert evaluation_item.summary == "criteria0 (Success): 95 / 100 -> 95.00%"
    assert frame_dict["PassFail"] == {
        "Result": {"Total": "Success", "Frame": "Success"},
        "Info": {
            "TP": "5 [car, car, car, car, car]",
            "FP": "5 [car, car, car, car, car]",
            "FN": "0 []",
            "TN": "null",
        },
    }
    assert frame_dict["Scores"] == {"num_tp": 50.0}


def test_perception_fail_tp_normal(
    create_tp_normal: Perception,
    create_frame_result: PerceptionFrameResult,
    create_dynamic_object: DynamicObjectWithPerceptionResult,
) -> None:
    evaluation_item = create_tp_normal
    result = create_frame_result
    tp_objects_results: list[DynamicObjectWithPerceptionResult] = [
        create_dynamic_object for i in range(5)
    ]
    fp_objects_results: list[DynamicObjectWithPerceptionResult] = [
        create_dynamic_object for i in range(10)
    ]
    result.pass_fail_result.tp_object_results = tp_objects_results
    result.pass_fail_result.fp_object_results = fp_objects_results
    # score 33.3 < NORMAL(50.0)
    frame_dict = evaluation_item.set_frame(result)
    assert evaluation_item.success is False
    assert evaluation_item.summary == "criteria0 (Fail): 94 / 100 -> 94.00%"
    assert frame_dict["PassFail"] == {
        "Result": {"Total": "Fail", "Frame": "Fail"},
        "Info": {
            "TP": "5 [car, car, car, car, car]",
            "FP": "10 [car, car, car, car, car, car, car, car, car, car]",
            "FN": "0 []",
            "TN": "null",
        },
    }
    # only check PassFail part because Scores will be 3.3333...


def test_perception_fail_tp_hard(
    create_tp_hard: Perception,
    create_frame_result: PerceptionFrameResult,
    create_dynamic_object: DynamicObjectWithPerceptionResult,
) -> None:
    evaluation_item = create_tp_hard
    result = create_frame_result
    tp_objects_results: list[DynamicObjectWithPerceptionResult] = [
        create_dynamic_object for i in range(5)
    ]
    fp_objects_results: list[DynamicObjectWithPerceptionResult] = [
        create_dynamic_object for i in range(5)
    ]
    result.pass_fail_result.tp_object_results = tp_objects_results
    result.pass_fail_result.fp_object_results = fp_objects_results
    # score 50.0 < HARD(75.0)
    frame_dict = evaluation_item.set_frame(result)
    assert evaluation_item.success is False
    assert evaluation_item.summary == "criteria0 (Fail): 94 / 100 -> 94.00%"
    assert frame_dict["PassFail"] == {
        "Result": {"Total": "Fail", "Frame": "Fail"},
        "Info": {
            "TP": "5 [car, car, car, car, car]",
            "FP": "5 [car, car, car, car, car]",
            "FN": "0 []",
            "TN": "null",
        },
    }
    assert frame_dict["Scores"] == {"num_tp": 50.0}


@pytest.fixture
def create_perception_result() -> PerceptionResult:
    condition = Conditions(
        Criterion=[
            Criteria(
                PassRate=95.0,
                CriteriaMethod="num_tp",
                CriteriaLevel="normal",
                Filter=Filter(Distance=None),
            )
        ]
    )
    return PerceptionResult(condition)


def test_perception_result_info_frame(create_perception_result: PerceptionResult) -> None:
    """Test that the skip line carries the reason why the frame was not evaluated."""
    result = create_perception_result

    result.set_info_frame({"Reason": "NO_GROUND_TRUTH"}, 3)
    assert result.frame == {"Info": {"Reason": "NO_GROUND_TRUTH"}, "FrameSkip": 3}

    result.set_info_frame({"Reason": "IGNORED_FRAME"}, 4)
    assert result.frame == {"Info": {"Reason": "IGNORED_FRAME"}, "FrameSkip": 4}

    result.set_warn_frame({"Reason": "INVALID_ESTIMATED_OBJECTS"}, 5)
    assert result.frame == {"Warning": {"Reason": "INVALID_ESTIMATED_OBJECTS"}, "FrameSkip": 5}


def test_perception_result_final_metrics(create_perception_result: PerceptionResult) -> None:
    """Test that the coverage is reported next to the metrics, without changing FinalScore."""
    result = create_perception_result

    final_metrics = {"Score": {}, "Error": {}, "ConfusionMatrix": {}}
    frames_with_gt = {"FramesWithGt": {"criteria_0": {"Total": 0, "Passed": 0}}}
    result.set_final_metrics(final_metrics)
    assert result.frame == {"FinalScore": final_metrics, **frames_with_gt}

    frame_coverage = {
        "GtFrames": 320,
        "GtFramesEvaluated": 300,
        "Coverage": 0.9375,
        "SkipReasons": {"IGNORED_FRAME": 3, "NO_GROUND_TRUTH": 17},
    }
    result.set_final_metrics(final_metrics, frame_coverage)
    assert result.frame == {"FinalScore": final_metrics, **frame_coverage, **frames_with_gt}


@pytest.fixture
def create_gt_tp_perfect() -> Perception:
    return Perception(
        name="criteria0",
        condition=Criteria(
            PassRate=99.0,
            CriteriaMethod="num_gt_tp",
            CriteriaLevel="perfect",
            Filter=Filter(Distance=None),
        ),
    )


def test_perception_frames_with_gt_are_counted_separately(
    create_gt_tp_perfect: Perception,
    create_frame_result: PerceptionFrameResult,
    create_dynamic_object: DynamicObjectWithPerceptionResult,
) -> None:
    """A frame without ground truth is a Success of num_gt_tp, and is told apart in FramesWithGt."""
    evaluation_item = create_gt_tp_perfect
    result = create_frame_result

    # no ground truth, one unrelated estimated object: counted as Success
    result.pass_fail_result.fp_object_results = [create_dynamic_object]
    frame_dict = evaluation_item.set_frame(result)
    assert frame_dict["PassFail"]["Result"] == {"Total": "Success", "Frame": "Success"}
    assert evaluation_item.summary == "criteria0 (Success): 1 / 1 -> 100.00%"
    assert frame_dict["FramesWithGt"] == {"Total": 0, "Passed": 0}

    # one ground truth, detected
    result.pass_fail_result.fp_object_results = []
    result.pass_fail_result.tp_object_results = [create_dynamic_object]
    frame_dict = evaluation_item.set_frame(result)
    assert evaluation_item.summary == "criteria0 (Success): 2 / 2 -> 100.00%"
    assert frame_dict["FramesWithGt"] == {"Total": 1, "Passed": 1}

    # one ground truth, missed
    result.pass_fail_result.tp_object_results = []
    result.pass_fail_result.fn_objects = [create_dynamic_object.estimated_object]
    frame_dict = evaluation_item.set_frame(result)
    assert frame_dict["PassFail"]["Result"] == {"Total": "Fail", "Frame": "Fail"}
    assert evaluation_item.summary == "criteria0 (Fail): 2 / 3 -> 66.67%"
    assert frame_dict["FramesWithGt"] == {"Total": 2, "Passed": 1}


def test_perception_result_reports_frames_with_gt(
    create_frame_result: PerceptionFrameResult,
    create_dynamic_object: DynamicObjectWithPerceptionResult,
) -> None:
    """The verdict and the summary rest on frames without ground truth; FramesWithGt shows it."""
    condition = Conditions(
        Criterion=[
            Criteria(
                PassRate=99.0,
                CriteriaMethod="num_gt_tp",
                CriteriaLevel="perfect",
                Filter=Filter(Distance=None),
            )
        ]
    )
    result = PerceptionResult(condition)
    frame = create_frame_result
    frame.pass_fail_result.fp_object_results = [create_dynamic_object]
    for _ in range(3):
        result.set_frame(frame, 0, {})

    assert result.success is True
    assert result.summary == "Passed: criteria_0 (Success): 3 / 3 -> 100.00%"
    assert result.frame["criteria_0"]["FramesWithGt"] == {"Total": 0, "Passed": 0}

    result.set_final_metrics({})
    assert result.success is True
    assert result.summary == "Passed: criteria_0 (Success): 3 / 3 -> 100.00%"
    assert result.frame["FramesWithGt"] == {"criteria_0": {"Total": 0, "Passed": 0}}
