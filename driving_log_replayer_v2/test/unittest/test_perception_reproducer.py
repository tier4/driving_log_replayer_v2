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

import math
from types import SimpleNamespace

from driving_log_replayer_v2.perception_reproducer import EgoKinematic
from driving_log_replayer_v2.perception_reproducer import EgoKinematicCondition
from driving_log_replayer_v2.perception_reproducer import EgoKinematicTriggerCondition
from driving_log_replayer_v2.planning_control import Area
from driving_log_replayer_v2.planning_control import MinMax


def _make_odom(x: float, y: float, vx: float) -> SimpleNamespace:
    return SimpleNamespace(
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y))),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=vx))),
    )


def _make_accel(ax: float) -> SimpleNamespace:
    return SimpleNamespace(
        accel=SimpleNamespace(accel=SimpleNamespace(linear=SimpleNamespace(x=ax)))
    )


def test_ego_kinematic_condition_defaults_to_all_of() -> None:
    condition = EgoKinematicCondition(
        condition_class="ego_kinematic",
        condition_name="speed_check",
        velocity=MinMax(min=0.0, max=5.0),
    )
    assert condition.condition_type == "all_of"

    item = EgoKinematic(name="speed_check", condition=condition)
    frame_ok = item.set_frame(_make_odom(0.0, 0.0, 2.0), _make_accel(0.0))
    assert frame_ok["Result"] == {"Total": "Success", "Frame": "Success"}
    assert item.success is True

    frame_ng = item.set_frame(_make_odom(0.0, 0.0, 10.0), _make_accel(0.0))
    assert frame_ng["Result"] == {"Total": "Fail", "Frame": "Fail"}
    assert item.success is False


def test_ego_kinematic_condition_any_of() -> None:
    condition = EgoKinematicCondition(
        condition_class="ego_kinematic",
        condition_name="any_speed",
        condition_type="any_of",
        velocity=MinMax(min=0.0, max=5.0),
    )
    item = EgoKinematic(name="any_speed", condition=condition)
    item.set_frame(_make_odom(0.0, 0.0, 2.0), _make_accel(0.0))
    frame_ng = item.set_frame(_make_odom(0.0, 0.0, 10.0), _make_accel(0.0))
    assert frame_ng["Result"] == {"Total": "Success", "Frame": "Fail"}
    assert item.success is True


def test_ego_kinematic_without_acceleration_msg() -> None:
    condition = EgoKinematicTriggerCondition(
        condition_class="ego_kinematic_trigger",
        condition_name="arrive",
        area=Area(x=10.0, y=0.0, range=1.0),
    )
    item = EgoKinematic(name="arrive", condition=condition)
    frame = item.set_frame(_make_odom(10.0, 0.0, 1.0))
    assert math.isnan(frame["Info"]["Acceleration"])
    assert item.success is True
