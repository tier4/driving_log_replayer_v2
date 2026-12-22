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

from driving_log_replayer_v2.launch.video_decoder import decoder_node_name
from driving_log_replayer_v2.launch.video_decoder import find_video_topics
from driving_log_replayer_v2.launch.video_decoder import VIDEO_MSG_TYPE

CAMERA0 = "/sensing/camera/camera0/image_raw/compressed"
CAMERA1 = "/sensing/camera/camera1/image_raw/compressed"
CAMERA8 = "/sensing/camera/camera8/image_raw/compressed"
TOPIC_TYPES = {
    CAMERA1: VIDEO_MSG_TYPE,
    CAMERA0: VIDEO_MSG_TYPE,
    CAMERA8: "sensor_msgs/msg/CompressedImage",
}


def test_find_video_topics() -> None:
    assert find_video_topics(TOPIC_TYPES, [], []) == [CAMERA0, CAMERA1]


def test_find_video_topics_only_published() -> None:
    assert find_video_topics(TOPIC_TYPES, [CAMERA1, CAMERA8], []) == [CAMERA1]


def test_find_video_topics_excludes_remapped() -> None:
    assert find_video_topics(TOPIC_TYPES, [], [f"{CAMERA0}:=/unused{CAMERA0}"]) == [CAMERA1]


def test_find_video_topics_excludes_camera_with_raw_image() -> None:
    topic_types = TOPIC_TYPES | {CAMERA0.removesuffix("/compressed"): "sensor_msgs/msg/Image"}
    assert find_video_topics(topic_types, [], []) == [CAMERA1]


def test_decoder_node_name() -> None:
    assert decoder_node_name(CAMERA0) == "video_decoder_sensing_camera_camera0_image_raw"
