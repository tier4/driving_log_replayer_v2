# Copyright (c) 2026 TIER IV.inc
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

from driving_log_replayer_v2.launch.use_case import STREAMPETR_CAMERAS
from driving_log_replayer_v2.launch.use_case import streampetr_input_topics

FULL_SIZE = {"input_image_topic": "image_raw", "input_camera_info_topic": "camera_info"}
RESIZED = {
    "input_image_topic": "image_resized",
    "input_camera_info_topic": "image_resized/camera_info",
}


def recorded(suffixes: tuple[str, ...], cameras: tuple[int, ...] = STREAMPETR_CAMERAS) -> set[str]:
    return {f"/sensing/camera/camera{k}/{suffix}" for k in cameras for suffix in suffixes}


def test_bag_without_resized_images_uses_the_full_size_topics() -> None:
    topics = recorded(("image_raw/compressed", "camera_info"))
    assert streampetr_input_topics(topics) == FULL_SIZE


def test_bag_with_resized_images_of_every_camera_uses_them() -> None:
    topics = recorded(
        ("image_raw/compressed", "camera_info", "image_resized", "image_resized/camera_info")
    )
    assert streampetr_input_topics(topics) == RESIZED


def test_resized_images_of_only_some_cameras_are_not_used() -> None:
    topics = recorded(("image_raw/compressed", "camera_info")) | recorded(
        ("image_resized", "image_resized/camera_info"), cameras=(6, 7)
    )
    assert streampetr_input_topics(topics) == FULL_SIZE


def test_resized_camera_info_without_the_image_is_not_used() -> None:
    topics = recorded(("image_raw/compressed", "camera_info", "image_resized/camera_info"))
    assert streampetr_input_topics(topics) == FULL_SIZE
