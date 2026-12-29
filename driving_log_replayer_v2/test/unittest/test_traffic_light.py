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

from perception_eval.common import DynamicObject2D
from perception_eval.common.dataset import FrameGroundTruth
from perception_eval.common.evaluation_task import EvaluationTask
from perception_eval.common.label import Label
from perception_eval.common.label import TrafficLightLabel
from perception_eval.common.schema import FrameID
from perception_eval.config import PerceptionEvaluationConfig
from perception_eval.evaluation.metrics import MetricsScoreConfig
from perception_eval.evaluation.result.object_result import DynamicObjectWithPerceptionResult
from perception_eval.evaluation.result.perception_frame_config import CriticalObjectFilterConfig
from perception_eval.evaluation.result.perception_frame_config import PerceptionPassFailConfig
from perception_eval.evaluation.result.perception_frame_result import PerceptionFrameResult
from pydantic import ValidationError
import pytest

from driving_log_replayer_v2.scenario import load_sample_scenario
from driving_log_replayer_v2.traffic_light.models import Criteria
from driving_log_replayer_v2.traffic_light.models import Filter
from driving_log_replayer_v2.traffic_light.models import Perception
from driving_log_replayer_v2.traffic_light.models import Region
from driving_log_replayer_v2.traffic_light.models import TrafficLightScenario


def test_scenario() -> None:
    scenario: TrafficLightScenario = load_sample_scenario(
        "traffic_light",
        scenario_class=TrafficLightScenario,
    )
    assert scenario.Evaluation.Conditions.Criterion[0].CriteriaMethod == "num_gt_tp"
    assert scenario.Evaluation.Conditions.Criterion[1].CriteriaLevel == "easy"


@pytest.fixture
def create_frame_result() -> PerceptionFrameResult:
    target_labels = ["green", "red", "yellow", "unknown"]
    evaluation_config_dict = {
        "evaluation_task": "classification2d",
        "target_labels": target_labels,
        "allow_matching_unknown": True,
        "merge_similar_labels": False,
        "min_distance": 0.0,
        "max_distance": 202.0,
        "label_prefix": "traffic_light",
    }
    m_params: dict = {
        "target_labels": target_labels,
        "center_distance_thresholds": evaluation_config_dict.get("center_distance_thresholds"),
        "plane_distance_thresholds": evaluation_config_dict.get("plane_distance_thresholds"),
        "iou_2d_thresholds": evaluation_config_dict.get("iou_2d_thresholds"),
        "iou_3d_thresholds": evaluation_config_dict.get("iou_3d_thresholds"),
    }
    evaluation_config: PerceptionEvaluationConfig = PerceptionEvaluationConfig(
        dataset_paths=["/tmp/dlr"],  # noqa
        frame_id="cam_traffic_light_near",
        result_root_directory="/tmp/dlr/result/{TIME}",  # noqa
        evaluation_config_dict=evaluation_config_dict,
        load_raw_data=False,
    )

    return PerceptionFrameResult(
        object_results=[],
        nuscene_object_results=None,
        frame_ground_truth=FrameGroundTruth(123, "12", []),
        metrics_config=MetricsScoreConfig(
            EvaluationTask.CLASSIFICATION2D,
            **m_params,
        ),
        critical_object_filter_config=CriticalObjectFilterConfig(
            evaluation_config,
            target_labels,
        ),
        frame_pass_fail_config=PerceptionPassFailConfig(evaluation_config, target_labels),
        unix_time=123,
        target_labels=[TrafficLightLabel.GREEN],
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
    dynamic_obj_2d = DynamicObject2D(
        123,
        FrameID.CAM_TRAFFIC_LIGHT_NEAR,
        0.5,
        Label(TrafficLightLabel.GREEN, "green"),
    )
    return DynamicObjectWithPerceptionResult(dynamic_obj_2d, None, True)  # noqa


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
    assert frame_dict == {
        "PassFail": {
            "Result": {"Total": "Success", "Frame": "Success"},
            "Info": {
                "TP": "5 [green, green, green, green, green]",
                "FP": "5 [green, green, green, green, green]",
                "FN": "0 []",
                "TN": "null",
            },
        },
        "Scores": {"num_tp": 50.0},
    }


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
            "TP": "5 [green, green, green, green, green]",
            "FP": "10 [green, green, green, green, green, green, green, green, green, green]",
            "FN": "0 []",
            "TN": "null",
        },
    }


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
    assert frame_dict == {
        "PassFail": {
            "Result": {"Total": "Fail", "Frame": "Fail"},
            "Info": {
                "TP": "5 [green, green, green, green, green]",
                "FP": "5 [green, green, green, green, green]",
                "FN": "0 []",
                "TN": "null",
            },
        },
        "Scores": {"num_tp": 50.0},
    }


def test_region_valid() -> None:
    region = Region(x_position="0,50", y_position="-10.5,10.5")
    assert region.x_position == (0.0, 50.0)
    assert region.y_position == (-10.5, 10.5)


def test_region_none() -> None:
    region = Region(x_position=None, y_position=None)
    assert region.x_position is None
    assert region.y_position is None


@pytest.mark.parametrize("value", [",10", "10,", ","])
def test_region_missing_bound(value: str) -> None:
    with pytest.raises(ValidationError, match=r"both min and max values must be specified\."):
        Region(x_position=value)


@pytest.mark.parametrize("value", ["50,10", "10,10"])
def test_region_invalid_order(value: str) -> None:
    with pytest.raises(
        ValidationError,
        match=r"is not valid region range, expected ordering min,max with min < max\.",
    ):
        Region(x_position=value)
