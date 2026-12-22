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
"""
Decode the camera images recorded as video (FFMPEGPacket) while a rosbag is replayed.

Autoware's image_transport_decompressor only subscribes CompressedImage, so
accelerated_image_processor's DecompressNode is launched for each video topic.
The images before the first key frame that the decoder receives are not decoded.
"""

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch_ros.actions import Node

VIDEO_MSG_TYPE = "ffmpeg_image_transport_msgs/msg/FFMPEGPacket"
COMPRESSED_SUFFIX = "/compressed"
DECODER_PACKAGE = "accelerated_image_processor_ros"
# The decoder drops the oldest packet when its queue is full, which corrupts the video
# until the next key frame. So the queue is much larger than the package default (5).
DECODER_MAX_TASK_LENGTH = 100


def find_video_topics(
    topic_types: dict[str, str], publish_list: list[str], remap_list: list[str]
) -> list[str]:
    """
    Return the video topics of the bag that have to be decoded.

    Args:
        topic_types: topic name to message type of every topic in the bag.
        publish_list: topics given to `ros2 bag play --topics`. Empty means every topic.
        remap_list: rules given to `ros2 bag play --remap`.

    """
    remapped = {rule.split(":=")[0] for rule in remap_list}
    return sorted(
        topic
        for topic, msg_type in topic_types.items()
        if msg_type == VIDEO_MSG_TYPE
        and topic.endswith(COMPRESSED_SUFFIX)
        and (not publish_list or topic in publish_list)
        and topic not in remapped
        # the raw image of the bag is used as it is
        and topic.removesuffix(COMPRESSED_SUFFIX) not in topic_types
    )


def decoder_node_name(topic: str) -> str:
    return "video_decoder" + topic.removesuffix(COMPRESSED_SUFFIX).replace("/", "_")


def check_decoder_package() -> None:
    # not declared in package.xml because it can be built only with CUDA
    try:
        get_package_share_directory(DECODER_PACKAGE)
    except PackageNotFoundError as e:
        err_msg = (
            f"The rosbag has images of type {VIDEO_MSG_TYPE}. "
            f"{DECODER_PACKAGE} is required to decode them."
        )
        raise RuntimeError(err_msg) from e


def create_decoder_nodes(topics: list[str]) -> list[Node]:
    return [
        Node(
            package=DECODER_PACKAGE,
            executable=DECODER_PACKAGE + "_decompress_node",
            name=decoder_node_name(topic),
            output="screen",
            parameters=[
                {
                    "max_task_length": DECODER_MAX_TASK_LENGTH,
                    "use_sim_time": False,  # must work before /clock is published
                }
            ],
            remappings=[
                ("image_raw/compressed", topic),
                ("image_raw", topic.removesuffix(COMPRESSED_SUFFIX)),
            ],
        )
        for topic in topics
    ]
