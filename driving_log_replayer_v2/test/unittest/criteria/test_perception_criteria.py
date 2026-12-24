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

from types import SimpleNamespace

from perception_eval.common import DynamicObject
from perception_eval.common.label import AutowareLabel
from perception_eval.common.label import Label
from perception_eval.common.schema import FrameID
from perception_eval.common.shape import Shape
from perception_eval.common.shape import ShapeType
from perception_eval.evaluation.result.object_result import DynamicObjectWithPerceptionResult
from pyquaternion import Quaternion
import pytest

from driving_log_replayer_v2.criteria.perception import CriteriaLevel
from driving_log_replayer_v2.criteria.perception import CriteriaMethodImpl
from driving_log_replayer_v2.criteria.perception import SuccessFail
from driving_log_replayer_v2.criteria.perception import VelocityXError
from driving_log_replayer_v2.criteria.perception import VelocityYError


@pytest.fixture(autouse=True)
def reset_custom() -> None:
    CriteriaLevel.CUSTOM._value_ = None
    yield
    CriteriaLevel.CUSTOM._value_ = None


def test_criteria_level_from_str_ok() -> None:
    criteria_level = CriteriaLevel.from_str("perfect")
    assert criteria_level == CriteriaLevel.PERFECT


def test_criteria_level_from_str_ng() -> None:
    with pytest.raises(AssertionError):
        CriteriaLevel.from_str("not_criteria_level_type")


def test_criteria_level_from_number_ok() -> None:
    allowed_value = 50.0
    criteria_level = CriteriaLevel.from_number(allowed_value)
    assert criteria_level == CriteriaLevel.CUSTOM
    assert criteria_level.value == allowed_value


def test_criteria_level_from_number_ng() -> None:
    with pytest.raises(AssertionError):
        CriteriaLevel.from_number(110.0)


def create_dynamic_object(velocity: tuple[float, float, float]) -> DynamicObject:
    return DynamicObject(
        123,
        FrameID.BASE_LINK,
        (1.0, 2.0, 3.0),
        Quaternion(),
        Shape(ShapeType.BOUNDING_BOX, (1.0, 1.0, 1.0)),
        velocity,
        0.5,
        Label(AutowareLabel.CAR, "car"),
    )


def create_frame_with_velocity_errors(
    estimated_minus_ground_truth: list[tuple[float, float]],
) -> SimpleNamespace:
    """Return the part of a frame result the velocity criteria read: one matched pair per error."""
    object_results = [
        DynamicObjectWithPerceptionResult(
            create_dynamic_object((10.0 + err_x, 1.0 + err_y, 0.0)),
            create_dynamic_object((10.0, 1.0, 0.0)),
            True,  # noqa
        )
        for err_x, err_y in estimated_minus_ground_truth
    ]
    num_pair = len(object_results)
    return SimpleNamespace(
        object_results=object_results,
        pass_fail_result=SimpleNamespace(
            get_num_success=lambda: num_pair,
            get_num_fail=lambda: 0,
        ),
    )


@pytest.mark.parametrize(
    ("method", "errors"),
    [
        (VelocityXError, [(5.0, 0.0), (-5.0, 0.0)]),
        (VelocityYError, [(0.0, 5.0), (0.0, -5.0)]),
    ],
)
def test_velocity_error_does_not_cancel_out(
    method: type[CriteriaMethodImpl], errors: list[tuple[float, float]]
) -> None:
    # one estimation is 5 m/s too fast and the other is 5 m/s too slow
    frame = create_frame_with_velocity_errors(errors)
    assert method.calculate_score(frame) == pytest.approx(5.0)
    result, score = method(CriteriaLevel.from_number(1.0)).get_result(frame)
    assert result == SuccessFail.FAIL
    assert score == pytest.approx(5.0)


@pytest.mark.parametrize(
    ("method", "errors"),
    [
        (VelocityXError, [(5.0, 0.0)]),
        (VelocityXError, [(-5.0, 0.0)]),
        (VelocityYError, [(0.0, 5.0)]),
        (VelocityYError, [(0.0, -5.0)]),
    ],
)
def test_velocity_error_fails_in_both_directions(
    method: type[CriteriaMethodImpl], errors: list[tuple[float, float]]
) -> None:
    # an estimation 5 m/s faster than the ground truth is as wrong as one 5 m/s slower
    frame = create_frame_with_velocity_errors(errors)
    result, score = method(CriteriaLevel.from_number(1.0)).get_result(frame)
    assert result == SuccessFail.FAIL
    assert score == pytest.approx(5.0)


@pytest.mark.parametrize("method", [VelocityXError, VelocityYError])
def test_velocity_error_within_level(method: type[CriteriaMethodImpl]) -> None:
    frame = create_frame_with_velocity_errors([(0.5, 0.5), (-0.5, -0.5)])
    result, score = method(CriteriaLevel.from_number(1.0)).get_result(frame)
    assert result == SuccessFail.SUCCESS
    assert score == pytest.approx(0.5)
