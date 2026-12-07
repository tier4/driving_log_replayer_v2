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

from __future__ import annotations

import argparse
from dataclasses import dataclass
from functools import partial
import gc
import multiprocessing
from multiprocessing.reduction import ForkingPickler
import os
from pathlib import Path
import pickle
import sys
import time
from typing import Any
from typing import TYPE_CHECKING
from typing import TypeVar

from autoware_perception_msgs.msg import DetectedObjects
from autoware_perception_msgs.msg import PredictedObjects
from autoware_perception_msgs.msg import TrackedObjects
from perception_eval.common.object import DynamicObject
from rclpy.serialization import serialize_message
import simplejson
from std_msgs.msg import Header
from std_msgs.msg import String

from driving_log_replayer_v2.evaluator import DLREvaluatorV2
from driving_log_replayer_v2.perception import score_cache
from driving_log_replayer_v2.perception.analyze import analyze
from driving_log_replayer_v2.perception.evaluation_manager import PerceptionEvaluationManager
import driving_log_replayer_v2.perception.evaluator as perception_evaluator
from driving_log_replayer_v2.perception.evaluator import PendingFrame
from driving_log_replayer_v2.perception.evaluator import PendingGroundTruth
from driving_log_replayer_v2.perception.evaluator import PerceptionInvalidReason
from driving_log_replayer_v2.perception.models import PerceptionResult
from driving_log_replayer_v2.perception.models import PerceptionScenario
from driving_log_replayer_v2.perception.planning_factor import convert_to_planning_factor
from driving_log_replayer_v2.perception.planning_factor import PlanningFactorEvalData
from driving_log_replayer_v2.perception.planning_factor import PlanningFactorEvaluationManager
from driving_log_replayer_v2.perception.topics import load_evaluation_topics
import driving_log_replayer_v2.perception_eval_conversions as eval_conversions
from driving_log_replayer_v2.planning_control import PlanningFactorResult
from driving_log_replayer_v2.post_process.evaluation_manager import TailIgnoreBuffer
from driving_log_replayer_v2.post_process.ros2_utils import get_header
from driving_log_replayer_v2.post_process.ros2_utils import get_topic_metadata
from driving_log_replayer_v2.post_process.ros2_utils import LazyMessage
from driving_log_replayer_v2.post_process.ros2_utils import lookup_transform
from driving_log_replayer_v2.post_process.runner import ConvertedData
from driving_log_replayer_v2.post_process.runner import Runner
from driving_log_replayer_v2.post_process.runner import UseCaseInfo

if TYPE_CHECKING:
    from collections.abc import Callable

    from geometry_msgs.msg import TransformStamped
    from perception_eval.config import PerceptionEvaluationConfig
    from perception_eval.evaluation.result.perception_frame_result import PerceptionFrameResult
    from perception_eval.tool import PerceptionAnalyzer3D
    from rosbag2_py import TopicMetadata
    from visualization_msgs.msg import MarkerArray

    from driving_log_replayer_v2.post_process.evaluator import FrameResult
    from driving_log_replayer_v2.result import ResultWriter


PerceptionMsgType = TypeVar("PerceptionMsgType", DetectedObjects, TrackedObjects, PredictedObjects)


@dataclass(frozen=True, slots=True)
class PerceptionEvalData:
    interpolation: bool
    # str for error message, Callable for the conversion deferred until ground truth is found
    estimated_objects: list[DynamicObject] | str | Callable[[], list[DynamicObject] | str]


def convert_to_perception_eval(
    msg: PerceptionMsgType,
    subscribed_timestamp_nanosec: int,
    evaluation_config: PerceptionEvaluationConfig,
    *,
    defer_conversion: bool = False,
) -> ConvertedData:
    """
    Convert ROS message to PerceptionEvalData.

    Args:
        msg (PerceptionMsgType): The ROS message to be converted.
        subscribed_timestamp_nanosec (int): The timestamp when the message was subscribed, in nanoseconds.
        evaluation_config (PerceptionEvaluationConfig): The evaluation config of the topic.
        defer_conversion (bool): If True, the objects are not converted here. `estimated_objects` is the error message if the objects are known to be invalid, otherwise a callable which converts them. PerceptionEvaluator calls it only when ground truth is found.

    Returns:
        ConvertedData: The converted data.

    """
    if isinstance(msg, LazyMessage):
        # parallel scoring: the footprint check ran in the pre-pass, the workers deserialize
        lazy, msg_type = msg, msg.msg_type
        if not defer_conversion:
            msg = lazy.deserialize()
    else:
        lazy, msg_type = None, type(msg)
    header_timestamp_microsec: int = eval_conversions.unix_time_microsec_from_ros_msg(msg.header)
    subscribed_timestamp_microsec: int = eval_conversions.unix_time_microsec_from_ros_time_nanosec(
        subscribed_timestamp_nanosec
    )
    estimated_objects: list[DynamicObject] | str | Callable[[], list[DynamicObject] | str]
    if defer_conversion and lazy is not None:
        estimated_objects = (
            lazy.footprint_error
            if lazy.footprint_error is not None
            else partial(_convert_lazy, header_timestamp_microsec, lazy, evaluation_config)
        )
    elif defer_conversion:
        # NOTE: The only invalid case of the conversion is checked now, because
        #       INVALID_ESTIMATED_OBJECTS has priority over NO_GROUND_TRUTH in the evaluator.
        invalid_footprint = eval_conversions.find_invalid_footprint(msg.objects)
        estimated_objects = (
            invalid_footprint
            if invalid_footprint is not None
            else partial(
                eval_conversions.list_dynamic_object_from_ros_msg,
                header_timestamp_microsec,
                msg.objects,
                evaluation_config,
            )
        )
    else:
        estimated_objects = eval_conversions.list_dynamic_object_from_ros_msg(
            header_timestamp_microsec,
            msg.objects,
            evaluation_config,
        )
    if issubclass(msg_type, DetectedObjects):
        interpolation: bool = False
    elif issubclass(msg_type, TrackedObjects | PredictedObjects):
        interpolation: bool = True
    else:
        err_msg = f"Unknown message type: {msg_type}"
        raise TypeError(err_msg)

    return ConvertedData(
        header_timestamp=header_timestamp_microsec,
        subscribed_timestamp=subscribed_timestamp_microsec,
        data=PerceptionEvalData(interpolation, estimated_objects),
    )


def _convert_lazy(
    header_timestamp_microsec: int,
    lazy: LazyMessage,
    evaluation_config: PerceptionEvaluationConfig,
) -> list[DynamicObject] | str:
    """Deserialize a LazyMessage and convert its objects (runs in a scoring worker)."""
    return eval_conversions.list_dynamic_object_from_ros_msg(
        header_timestamp_microsec, lazy.deserialize().objects, evaluation_config
    )


#: object message types whose messages are read lazily in parallel scoring
_LAZY_TYPES = (
    "autoware_perception_msgs/msg/DetectedObjects",
    "autoware_perception_msgs/msg/TrackedObjects",
    "autoware_perception_msgs/msg/PredictedObjects",
)


#: (PerceptionResult, frames) set by the parent right before it forks the scoring workers;
#: the workers inherit it, so frames are never pickled on the way in.
_PARALLEL_STATE: tuple | None = None


#: [(PerceptionEvaluationManager, add_frame_result kwargs)] set right before the fork.
_PARALLEL_FRAMES: tuple | None = None
#: ("perception", frame_result, header, stamp, map_to_baselink); one more item = precomputed
_PLAIN_EVENT_LEN = 5


class PickledFrameResult:
    """
    Stand-in for a PerceptionFrameResult computed in a scoring worker.

    Carries what the parent reads (`frame_name`, `detection_frame`) and the worker's pickle of the
    whole frame; pickling the stand-in writes `pickle.loads(blob)`, so scene_result.pkl still loads
    as a list of PerceptionFrameResult objects (without importing this module).
    """

    __slots__ = ("_blob", "detection_frame", "frame_name")

    def __init__(self, frame_name: str, detection_frame: Any, blob: bytes) -> None:
        self.frame_name = frame_name
        self.detection_frame = detection_frame
        self._blob = blob

    def __reduce__(self) -> tuple:
        return (pickle.loads, (self._blob,))


_WORKER_PROFILE: list = []


def _rebuild_from_state(cls: type, state: dict) -> Any:
    obj = cls.__new__(cls)
    obj.__dict__.update(state)
    return obj


def _reduce_by_state(obj: Any) -> tuple:
    return _rebuild_from_state, (type(obj), obj.__dict__)


def _register_exact_transport() -> None:
    """
    Send perception_eval objects from the scoring workers as exact copies of their state.

    Many perception_eval classes pickle as "call the constructor again with the original
    arguments" (`__reduce__`). That loses changes made after construction: e.g. the interpolated
    ego pose set with `TransformDict.__setitem__` (FrameGroundTruth and TransformDict rebuild from
    the matrices they were created with), and Map recomputes its APs. The serial scorer works on
    the objects themselves, so the workers' frames must arrive unchanged. Only the pool transport
    (ForkingPickler) is affected; scene_result.pkl is still written with the classes' own pickling.
    """
    for module_name, module in list(sys.modules.items()):
        if module is None or not module_name.startswith("perception_eval."):
            continue
        for cls in vars(module).values():
            if (
                isinstance(cls, type)
                and cls.__module__ == module_name
                and getattr(cls, "__reduce__", None) is not object.__reduce__
                and "__slots__" not in vars(cls)
            ):
                ForkingPickler.register(cls, _reduce_by_state)


def _encode_objects(computed: tuple) -> tuple:
    """
    Worker: encode the objects description of one criterion result to JSON here.

    The descriptions are most of each result.jsonl line (~65 kB per criterion); as RawJSON the
    parent's `json.dumps(..., ignore_nan=True)` copies the text as it is, and the line is the
    same as encoding the list there.
    """
    result, scores, info, objects = computed
    if objects is None:
        return computed
    return result, scores, info, simplejson.RawJSON(simplejson.dumps(objects, ignore_nan=True))


def _compute_frame_all(index: int) -> tuple:
    """Worker: one deferred frame (matching, evaluation, and criteria/markers when written)."""
    profile_dir = os.environ.get("DLR2_SCORE_PROFILE_WORKERS")
    if not profile_dir:
        return _compute_frame_all_impl(index)
    import cProfile  # noqa: PLC0415 - optional profiling of the workers

    if not _WORKER_PROFILE:
        _WORKER_PROFILE.extend([cProfile.Profile(), 0])
    profiler = _WORKER_PROFILE[0]
    profiler.enable()
    try:
        return _compute_frame_all_impl(index)
    finally:
        profiler.disable()
        _WORKER_PROFILE[1] += 1
        if _WORKER_PROFILE[1] % 20 == 0:
            profiler.dump_stats(f"{profile_dir}/worker_{os.getpid()}.prof")


def _compute_frame_all_impl(index: int) -> tuple:
    pending, need, perc_result, compact = _PARALLEL_FRAMES
    manager, kwargs, _ = pending[index]
    return compute_frame(manager, kwargs, need.get(index), perc_result, compact=compact)


def compute_frame(
    manager: Any, kwargs: dict, header: Header | None, perc_result: Any, *, compact: bool
) -> tuple:
    """
    Compute one deferred frame: matching, evaluation, and criteria/markers when `header` is set.

    Depends only on its arguments (no tracking metrics): the parallel scoring workers and the
    speculative scorer (perception/speculative.py) compute the same result from the same message.
    """
    if callable(kwargs["estimated_objects"]):
        # deferred conversion of the estimated objects (see PerceptionEvaluator.evaluate_frame)
        objects = kwargs["estimated_objects"]()
        if not (isinstance(objects, list) and all(isinstance(o, DynamicObject) for o in objects)):
            msg = f"deferred conversion returned invalid objects: {objects!r:.200}"
            raise TypeError(msg)
        kwargs = {**kwargs, "estimated_objects": objects}
    if isinstance(kwargs["ground_truth_now_frame"], PendingGroundTruth):
        kwargs = {
            **kwargs,
            "ground_truth_now_frame": kwargs["ground_truth_now_frame"].resolve(manager),
        }
    manager.frame_results = []  # no tracking metrics: the frame does not use the previous one
    frame = manager.add_frame_result(**kwargs)
    extra = None
    if header is not None:
        marker_ground_truth, marker_results = convert_to_ros_msg(frame, header)
        extra = (
            [_encode_objects(computed) for computed in perc_result.compute(frame)],
            serialize_message(marker_ground_truth),
            serialize_message(marker_results),
        )
    if compact:
        blob = pickle.dumps(frame, protocol=pickle.HIGHEST_PROTOCOL)
        return frame.frame_name, getattr(frame, "detection_frame", None), blob, extra
    return frame, extra


def _compute_criteria(index: int) -> tuple:
    """
    Worker: per-criterion results and the serialized markers of one frame.

    Pure; the counters and the bag writer stay in the parent.
    """
    perc_result, frames, headers = _PARALLEL_STATE
    frame = frames[index]
    marker_ground_truth, marker_results = convert_to_ros_msg(frame, headers[index])
    return (
        [_encode_objects(computed) for computed in perc_result.compute(frame)],
        serialize_message(marker_ground_truth),
        serialize_message(marker_results),
    )


def convert_to_ros_msg(
    frame: PerceptionFrameResult,
    header: Header,
) -> tuple[MarkerArray, MarkerArray]:
    """Convert PerceptionFrameResult to ROS MarkerArray messages."""
    marker_ground_truth = eval_conversions.frame_ground_truth_to_ros_box_and_uuid(
        frame.frame_ground_truth, header
    )

    marker_results = eval_conversions.pass_fail_result_to_ros_points_array(
        frame.pass_fail_result,
        header,
    )
    return marker_ground_truth, marker_results


class PerceptionRunner(Runner):
    def __init__(
        self,
        scenario_path: str,
        rosbag_dir_path: str,
        t4_dataset_path: str,
        result_jsonl_path: str,
        result_archive_path: str,
        storage: str,
        evaluation_topics_with_task: dict[str, list[str]],
        degradation_topic: str,
        ignore_frames: str,
        ignore_target_uuids: str,
        enable_metrics_details: str,
        enable_analysis: str,
        analysis_max_distance: str,
        analysis_distance_interval: str,
        result_bag_mode: str = "full",
    ) -> None:
        # additional instance variables
        self._enable_metrics_details = enable_metrics_details
        self._analysis_max_distance = analysis_max_distance
        self._analysis_distance_interval = analysis_distance_interval
        self._ignore_target_uuids = ignore_target_uuids

        super().__init__(
            PerceptionScenario,
            scenario_path,
            rosbag_dir_path,
            t4_dataset_path,
            result_jsonl_path,
            result_archive_path,
            storage,
            evaluation_topics_with_task,
            degradation_topic,
            ignore_frames,
            enable_analysis,
            result_bag_mode,
        )

        # NOTE: the parsed setting is taken from the evaluation manager because the scenario is
        #       used as fallback when the launch argument is not set.
        self._tail_ignore_buffer = TailIgnoreBuffer(self.perc_eval_manager.get_ignore_frames().last)
        # Parallel scoring (DLR2_SCORE_WORKERS > 1): result writes are collected in order and
        # replayed after the criteria of all frames were computed in worker processes.
        self._deferred_writes: list[tuple] | None = None
        self._score_workers = max(1, int(os.environ.get("DLR2_SCORE_WORKERS", "1") or "1"))

    def evaluate(self) -> None:
        """Evaluate the rosbag; with DLR2_SCORE_WORKERS > 1 the criteria run in parallel."""
        if self._score_workers <= 1:
            super().evaluate()
            return
        self._deferred_writes = []
        perception_evaluator.DEFERRED_FRAMES = []
        t0 = time.perf_counter()
        if os.environ.get("DLR2_SCORE_LAZY", "on") != "off" and not self.is_planning_factor():
            self._rosbag_manager.check_lazy_topics(
                [
                    topic
                    for use_case in self._use_cases.values()
                    for topic in use_case.evaluation_manager.get_evaluation_topics()
                    if self._rosbag_manager.topic_type(topic) in _LAZY_TYPES
                ],
                eval_conversions.find_invalid_footprint,
                self._score_workers,
            )
        profile_path = os.environ.get("DLR2_SCORE_PROFILE")
        if profile_path:
            import cProfile  # noqa: PLC0415 - optional profiling of the serial read phase

            profiler = cProfile.Profile()
            profiler.enable()
        try:
            for (
                topic_name,
                msg,
                subscribed_timestamp_nanosec,
            ) in self._rosbag_manager.read_messages():
                frame_result = self._evaluate_frame(topic_name, msg, subscribed_timestamp_nanosec)
                if topic_name in self._degradation_topics:
                    self._write_result(frame_result, get_header(msg), subscribed_timestamp_nanosec)
            self._flush_tail_ignore_buffer()
            pending, perception_evaluator.DEFERRED_FRAMES = (
                perception_evaluator.DEFERRED_FRAMES,
                None,
            )
        finally:
            perception_evaluator.DEFERRED_FRAMES = None
        t1 = time.perf_counter()
        if profile_path:
            profiler.disable()
            profiler.dump_stats(profile_path)
        self._resolve_deferred_frames(pending)
        t2 = time.perf_counter()
        self._replay_deferred_writes()
        t3 = time.perf_counter()
        self._evaluate_on_post_process()
        self._close()
        self._merge_results()
        if self._enable_analysis == "true":
            self._analysis()
        t4 = time.perf_counter()
        print(  # noqa: T201 - one line of phase timings for the scoring log
            f"[score-timing] workers={self._score_workers} read={t1 - t0:.1f}s "
            f"frames={t2 - t1:.1f}s criteria+write={t3 - t2:.1f}s post={t4 - t3:.1f}s",
            flush=True,
        )

    def _resolve_deferred_frames(self, pending: list) -> None:  # noqa: C901, PLR0912
        """
        Compute the deferred frames in workers and put the results in place, in order.

        One worker call per frame: matching and frame evaluation, and for the frames that are
        written as valid also the criteria and the serialized markers. Without metrics details the
        parent only needs `frame_name` / `detection_frame` and the pickle of each frame, so the
        workers send a compact stand-in instead of the frame (unpickling ~200 MB of frame results
        in the parent took longer than computing them).
        """
        if not pending:
            return
        need = {
            event[1].data.index: event[2]
            for event in self._deferred_writes or []
            if event[0] == "perception"
            and event[1].is_valid
            and isinstance(event[1].data, PendingFrame)
        }
        compact = self._enable_metrics_details != "true"
        global _PARALLEL_FRAMES  # noqa: PLW0603 - read by forked workers, see _compute_frame_all
        _PARALLEL_FRAMES = (pending, need, self.perc_result, compact)
        if not compact:
            _register_exact_transport()  # the parent keeps the workers' frames themselves
        cached = score_cache.load_all(pending, need) if compact else {}
        todo = [index for index in range(len(pending)) if index not in cached]
        try:
            ctx = multiprocessing.get_context("fork")
            computed: list = []
            if todo:
                with ctx.Pool(min(self._score_workers, len(todo))) as pool:
                    chunk = max(1, len(todo) // (self._score_workers * 8))
                    computed = pool.map(_compute_frame_all, todo, chunksize=chunk)
        finally:
            _PARALLEL_FRAMES = None
        results = [cached.get(index) for index in range(len(pending))]
        for index, result in zip(todo, computed, strict=True):
            results[index] = result
        if cached:
            print(  # noqa: T201 - one line for the scoring log
                f"[score-timing] speculative cache: {len(cached)} of {len(pending)} frames",
                flush=True,
            )
        frames: list = []
        self._precomputed_by_index = {}
        for index, ((manager, _, _), result) in enumerate(zip(pending, results, strict=True)):
            if compact:
                frame_name, detection_frame, blob, extra = result
                frame = PickledFrameResult(frame_name, detection_frame, blob)
            else:
                frame, extra = result
            manager.frame_results.append(frame)
            frames.append(frame)
            if extra is not None:
                self._precomputed_by_index[index] = extra
        for i, event in enumerate(self._deferred_writes or []):
            if event[0] == "perception" and isinstance(event[1].data, PendingFrame):
                index = event[1].data.index
                event[1].data = frames[index]
                if index in self._precomputed_by_index:
                    self._deferred_writes[i] = (*event, self._precomputed_by_index[index])

    def _replay_deferred_writes(self) -> None:
        writes, self._deferred_writes = self._deferred_writes or [], None
        # valid frames not computed by _resolve_deferred_frames (e.g. with tracking metrics)
        rest = [
            w
            for w in writes
            if w[0] == "perception" and w[1].is_valid and len(w) == _PLAIN_EVENT_LEN
        ]
        frames = [w[1].data for w in rest]
        headers = [w[2] for w in rest]
        global _PARALLEL_STATE  # noqa: PLW0603 - read by forked workers, see _compute_criteria
        _PARALLEL_STATE = (self.perc_result, frames, headers)
        try:
            if frames:
                ctx = multiprocessing.get_context("fork")
                with ctx.Pool(self._score_workers) as pool:
                    chunk = max(1, len(frames) // (self._score_workers * 8))
                    computed = iter(
                        pool.map(_compute_criteria, range(len(frames)), chunksize=chunk)
                    )
            else:
                computed = iter(())
        finally:
            _PARALLEL_STATE = None
        for event in writes:
            if event[0] == "ignored":
                self._write_ignored_frame(*event[1:])
                continue
            frame_result, header, stamp, map_to_baselink_dict = event[1:5]
            if not frame_result.is_valid:
                precomputed = None
            elif len(event) == _PLAIN_EVENT_LEN + 1:
                precomputed = event[5]
            else:
                precomputed = next(computed)
            self._write_perception_result(
                frame_result,
                header,
                stamp,
                map_to_baselink_dict=map_to_baselink_dict,
                precomputed=precomputed,
            )

    def _modify_scenario(self, scenario: PerceptionScenario) -> PerceptionScenario:
        if self._ignore_target_uuids == "true":
            evaluation_config_dict = scenario.Evaluation.PerceptionEvaluationConfig[
                "evaluation_config_dict"
            ]
            if "target_uuids" in evaluation_config_dict:
                evaluation_config_dict["target_uuids"] = None
            critical_object_filter_config = scenario.Evaluation.CriticalObjectFilterConfig
            if "target_uuids" in critical_object_filter_config:
                critical_object_filter_config["target_uuids"] = None
        return scenario

    def _get_use_case_info_list(
        self,
        scenario: PerceptionScenario,
        evaluation_topics_with_task: dict[str, list[str]],
        degradation_topic: str,
        result_jsonl_path: str,
        result_archive_path: str,
        ignore_frames: str,
    ) -> list[UseCaseInfo]:
        use_case_info_list = [
            UseCaseInfo(
                evaluation_manager_class=PerceptionEvaluationManager,
                result_class=PerceptionResult,
                conditions=scenario.Evaluation.Conditions,
                name="perception",
                evaluation_topics_with_task=evaluation_topics_with_task,
                degradation_topic=degradation_topic,
                result_jsonl_path=result_jsonl_path,
                ignore_frames=ignore_frames,
            )
        ]

        # add planning_factor to UseCaseInfo if include_use_case is defined
        if scenario.include_use_case is not None:
            pf_conditions = scenario.include_use_case.Conditions.PlanningFactorConditions
            evaluation_topics = [pf_condition.topic for pf_condition in pf_conditions]
            planning_factor_result_jsonl_path = Path(result_archive_path) / "planning_factor.jsonl"
            use_case_info_list.append(
                UseCaseInfo(
                    evaluation_manager_class=PlanningFactorEvaluationManager,
                    result_class=PlanningFactorResult,
                    conditions=pf_conditions,
                    name="planning_factor",
                    evaluation_topics_with_task={"dummy_task": evaluation_topics},
                    degradation_topic="",
                    result_jsonl_path=planning_factor_result_jsonl_path,
                    ignore_frames=ignore_frames,
                )
            )

        return use_case_info_list

    def _get_external_record_topics(self) -> list[TopicMetadata]:
        return [
            get_topic_metadata(
                name="/driving_log_replayer_v2/marker/ground_truth",
                topic_type="visualization_msgs/msg/MarkerArray",
            ),
            get_topic_metadata(
                name="/driving_log_replayer_v2/marker/results",
                topic_type="visualization_msgs/msg/MarkerArray",
            ),
            get_topic_metadata(
                name="/driving_log_replayer_v2/perception/results",
                topic_type="std_msgs/String",
            ),
            get_topic_metadata(
                name="/driving_log_replayer_v2/planning_factor/results",
                topic_type="std_msgs/String",
            ),
        ]

    def is_planning_factor(self) -> bool:
        return "planning_factor" in self._use_cases

    @property
    def perc_eval_manager(self) -> PerceptionEvaluationManager:
        return self._use_cases["perception"].evaluation_manager

    @property
    def perc_result(self) -> PerceptionResult:
        return self._use_cases["perception"].result

    @property
    def perc_result_writer(self) -> ResultWriter:
        return self._use_cases["perception"].result_writer

    @property
    def planning_factor_eval_manager(self) -> PlanningFactorEvaluationManager:
        return self._use_cases["planning_factor"].evaluation_manager

    @property
    def planning_factor_result(self) -> PlanningFactorResult:
        return self._use_cases["planning_factor"].result

    @property
    def planning_factor_result_writer(self) -> ResultWriter:
        return self._use_cases["planning_factor"].result_writer

    def _convert_ros_msg_to_data(
        self, topic_name: str, msg: Any, subscribed_timestamp_nanosec: int
    ) -> ConvertedData:
        # evaluate planning_factor if defined
        if self.is_planning_factor() and topic_name.startswith("/planning/planning_factors/"):
            return convert_to_planning_factor(msg, subscribed_timestamp_nanosec, topic_name)

        # convert ros to perception_eval
        # NOTE: The objects are converted by the evaluator only when ground truth is found.
        return convert_to_perception_eval(
            msg,
            subscribed_timestamp_nanosec,
            self.perc_eval_manager.get_evaluation_config(topic_name),
            defer_conversion=True,
        )

    def _write_result(
        self, frame_result: FrameResult, header: Header, subscribed_timestamp_nanosec: int
    ) -> None:
        if isinstance(frame_result.data, PlanningFactorEvalData):
            # write planning factor result
            self.planning_factor_result.set_frame(
                frame_result.data.msg,
                frame_result.data.topic_name,
                self._rosbag_manager.get_localization_kinematic_state(),
            )
            if self.planning_factor_result.frame != {}:
                res_str = self.planning_factor_result_writer.write_result_with_time(
                    self.planning_factor_result, subscribed_timestamp_nanosec
                )
                self._rosbag_manager.write_results(
                    "/driving_log_replayer_v2/planning_factor/results",
                    String(data=res_str),
                    header.stamp,
                )
            return

        if self._tail_ignore_buffer.enabled:
            # delay the writing until it is known that the frame is not one of the last N frames
            for deferred in self._tail_ignore_buffer.push(
                (frame_result, header, subscribed_timestamp_nanosec),
                is_valid=frame_result.is_valid,
            ):
                self._write_perception_result(*deferred)
            return

        self._write_perception_result(frame_result, header, subscribed_timestamp_nanosec)

    def _flush_tail_ignore_buffer(self) -> None:
        """Write the last N valid frames as ignored frames (`last:N`)."""
        num_ignored = 0
        for (
            frame_result,
            header,
            subscribed_timestamp_nanosec,
        ), is_valid in self._tail_ignore_buffer.flush():
            if is_valid:
                num_ignored += 1
                # NOTE: PerceptionEvaluator increments its skip counter by the number of the
                #       ignored tail frames as well, so keep the counter consistent here.
                self._write_ignored_frame(
                    frame_result.skip_counter + num_ignored,
                    header,
                    subscribed_timestamp_nanosec,
                )
            else:
                # NOTE: is_valid is False for frames already invalid for a reason other than
                #       last:N (NO_GROUND_TRUTH, INVALID_ESTIMATED_OBJECTS, or already ignored by
                #       N/A-B/first:N). They are not part of the last:N tail-ignore decision, so
                #       write them as-is with their own invalid_reason/skip_counter; they were only
                #       buffered to keep result.jsonl in the original order.
                self._write_perception_result(frame_result, header, subscribed_timestamp_nanosec)

    def _write_ignored_frame(
        self, skip_counter: int, header: Header, subscribed_timestamp_nanosec: int
    ) -> None:
        """Write the result line of a frame ignored by the `last:N` setting."""
        if self._deferred_writes is not None:
            self._deferred_writes.append(
                ("ignored", skip_counter, header, subscribed_timestamp_nanosec)
            )
            return
        self.perc_result.set_info_frame(
            {"Reason": PerceptionInvalidReason.IGNORED_FRAME.name}, skip_counter
        )
        res_str = self.perc_result_writer.write_result_with_time(
            self.perc_result, subscribed_timestamp_nanosec
        )
        self._rosbag_manager.write_results(
            "/driving_log_replayer_v2/perception/results",
            String(data=res_str),
            header.stamp,
        )

    def _write_perception_result(
        self,
        frame_result: FrameResult,
        header: Header,
        subscribed_timestamp_nanosec: int,
        *,
        map_to_baselink_dict: dict | None = None,
        precomputed: tuple | None = None,
    ) -> None:
        if frame_result.is_valid and map_to_baselink_dict is None:
            # NOTE: In offline evaluation using rosbag with SequentialReader(), messages are processed one-by-one.
            #       So it is impossible to get transform of future unless explicitly set the tf of future in the buffer.
            map_to_baselink: TransformStamped = lookup_transform(
                self._rosbag_manager.get_tf_buffer(),
                header.stamp,
            )
            map_to_baselink_dict = DLREvaluatorV2.transform_stamped_with_euler_angle(
                map_to_baselink
            )
        if self._deferred_writes is not None:
            # parallel scoring: keep the order (valid and invalid frames alike) and the tf state
            # of this moment; the line is written after the criteria were computed in parallel
            self._deferred_writes.append(
                (
                    "perception",
                    frame_result,
                    header,
                    subscribed_timestamp_nanosec,
                    map_to_baselink_dict,
                )
            )
            return
        if frame_result.is_valid:
            # handle evaluate_frame is success
            self.perc_result.set_frame(
                frame_result.data,
                frame_result.skip_counter,
                map_to_baselink=map_to_baselink_dict,
                precomputed=None if precomputed is None else precomputed[0],
            )

            if precomputed is not None:
                # markers built and serialized by the scoring worker
                self._rosbag_manager.write_serialized_results(
                    "/driving_log_replayer_v2/marker/ground_truth", precomputed[1], header.stamp
                )
                self._rosbag_manager.write_serialized_results(
                    "/driving_log_replayer_v2/marker/results", precomputed[2], header.stamp
                )
            else:
                marker_ground_truth, marker_results = convert_to_ros_msg(
                    frame_result.data,
                    header,
                )

                # write ground truth as ROS message
                self._rosbag_manager.write_results(
                    "/driving_log_replayer_v2/marker/ground_truth",
                    marker_ground_truth,
                    header.stamp,
                )  # ground truth
                self._rosbag_manager.write_results(
                    "/driving_log_replayer_v2/marker/results", marker_results, header.stamp
                )  # results including evaluation topic and ground truth
        # handle when add_frame is fail caused by failed object conversion or no ground truth
        elif frame_result.invalid_reason in {
            PerceptionInvalidReason.NO_GROUND_TRUTH,
            PerceptionInvalidReason.IGNORED_FRAME,
        }:
            # NOTE: frame_result.data is None for an invalid frame, report the reason instead so
            #       that the skipped frames can be told apart in result.jsonl.
            self.perc_result.set_info_frame(
                {"Reason": frame_result.invalid_reason.name}, frame_result.skip_counter
            )
        elif frame_result.invalid_reason == PerceptionInvalidReason.INVALID_ESTIMATED_OBJECTS:
            self.perc_result.set_warn_frame(
                {"Reason": frame_result.invalid_reason.name}, frame_result.skip_counter
            )
        else:
            err_msg = f"Unknown invalid_reason: {frame_result.invalid_reason}"
            raise TypeError(err_msg)

        res_str = self.perc_result_writer.write_result_with_time(
            self.perc_result, subscribed_timestamp_nanosec
        )
        self._rosbag_manager.write_results(
            "/driving_log_replayer_v2/perception/results",
            String(data=res_str),
            header.stamp,
        )

    def _evaluate_on_post_process(self) -> None:
        # write the frames delayed by the last:N setting before the final result line
        self._flush_tail_ignore_buffer()

        if self._enable_metrics_details == "true":
            final_metrics: dict[str, tuple[dict, dict]] = (
                self.perc_eval_manager.get_evaluation_results()
            )

            perception_degradation_topic = self._degradation_topics[
                0
            ]  # head topic is perception degradation topic
            self.perc_result.set_final_metrics(
                *final_metrics[perception_degradation_topic],
            )
            res_str = self.perc_result_writer.write_result_with_time(
                self.perc_result,
                self._rosbag_manager.get_last_subscribed_timestamp(),
            )
            self._rosbag_manager.write_results(
                "/driving_log_replayer_v2/perception/results",
                String(data=res_str),
                self._rosbag_manager.get_last_subscribed_timestamp(),
            )
        else:
            self.perc_eval_manager.save_frame_results()
            # the driving-aware detection metrics are pooled over the scenes afterwards, so their
            # per-scene outputs are written next to scene_result.pkl even without metrics details
            self.perc_eval_manager.write_advanced_detection_outputs()

    def _analysis(self) -> None:
        if self.perc_eval_manager.get_degradation_evaluation_task() != "fp_validation":
            analyzers: dict[str, PerceptionAnalyzer3D] = self.perc_eval_manager.get_analyzer()

            # TODO: analysis other topic
            perception_degradation_topic = self._degradation_topics[
                0
            ]  # head topic is perception degradation topic
            analyzer = analyzers[perception_degradation_topic]
            save_path = self.perc_eval_manager.get_archive_path(perception_degradation_topic)
            analyze(
                analyzer,
                save_path,
                self._analysis_max_distance,
                self._analysis_distance_interval,
                perception_degradation_topic,
            )


def evaluate(*args: Any, **kwargs: Any) -> None:
    """Score a result bag (see `_evaluate`); DLR2_SCORE_PROFILE_ALL=<file> profiles all of it."""
    profile_path = os.environ.get("DLR2_SCORE_PROFILE_ALL")
    if not profile_path:
        _evaluate(*args, **kwargs)
        return
    import cProfile  # noqa: PLC0415 - optional profiling

    profiler = cProfile.Profile()
    profiler.enable()
    try:
        _evaluate(*args, **kwargs)
    finally:
        profiler.disable()
        profiler.dump_stats(profile_path)


def _evaluate(
    scenario_path: str,
    rosbag_dir_path: str,
    t4_dataset_path: str,
    result_jsonl_path: str,
    result_archive_path: str,
    storage: str,
    evaluation_detection_topic_regex: str,
    evaluation_tracking_topic_regex: str,
    evaluation_prediction_topic_regex: str,
    degradation_topic: str,
    ignore_frames: str,
    ignore_target_uuids: str,
    enable_metrics_details: str,
    enable_analysis: str,
    analysis_max_distance: str,
    analysis_distance_interval: str,
    result_bag_mode: str = "full",
) -> None:
    if score_cache.cache_dir() is not None:
        score_cache.configure(scenario_path, t4_dataset_path)  # frames scored during the replay
    evaluation_topics_with_task = load_evaluation_topics(
        evaluation_detection_topic_regex,
        evaluation_tracking_topic_regex,
        evaluation_prediction_topic_regex,
    )

    # Automatic GC walks the millions of loaded objects again and again (a 9 s pause right after
    # loading the dataset), and in forked scoring workers it touches inherited pages, which
    # forces copy-on-write copies of the whole heap per worker. Measured on 8a4df177 with 8
    # workers: 65 s / 5.9 GiB peak with GC, 53 s / 2.4 GiB without. DLR2_SCORE_GC: auto (off
    # in parallel mode), off, on.
    gc_mode = os.environ.get("DLR2_SCORE_GC", "auto")
    workers = int(os.environ.get("DLR2_SCORE_WORKERS", "1") or "1")
    gc_off = gc_mode == "off" or (gc_mode == "auto" and workers > 1)
    if gc_off:
        gc.disable()
    try:
        runner = PerceptionRunner(
            scenario_path,
            rosbag_dir_path,
            t4_dataset_path,
            result_jsonl_path,
            result_archive_path,
            storage,
            evaluation_topics_with_task,
            degradation_topic,
            ignore_frames,
            ignore_target_uuids,
            enable_metrics_details,
            enable_analysis,
            analysis_max_distance,
            analysis_distance_interval,
            result_bag_mode,
        )
        if gc_off:
            gc.freeze()  # the loaded dataset and configs are never collected anyway
        runner.evaluate()
    finally:
        if gc_off:
            gc.unfreeze()
            gc.enable()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Evaluate perception rosbag w/ t4dataset")
    parser.add_argument("--scenario-path", required=True, help="File path to scenario files")
    parser.add_argument(
        "--rosbag-dir-path",
        required=True,
        help="Directory path to rosbag which is outputted by Autoware",
    )
    parser.add_argument("--t4-dataset-path", required=True, help="Directory path to t4dataset")
    parser.add_argument(
        "--result-jsonl-path", required=True, help="Output file path for the result in JSONL format"
    )
    parser.add_argument(
        "--result-archive-path", required=True, help="Output directory path for the result"
    )
    parser.add_argument(
        "--storage",
        required=True,
        help="Output rosbag storage type mcap or sqlite3",
    )
    parser.add_argument(
        "--evaluation-detection-topic-regex",
        default="",
        help="Regex pattern for evaluation detection topic name. Must start with '^' and end with '$'. Wildcards (e.g. '.*', '+', '?', '[...]') are not allowed. If you do not want to use this feature, set it to '' or 'None'.",
    )
    parser.add_argument(
        "--evaluation-tracking-topic-regex",
        default="",
        help="Regex pattern for evaluation tracking topic name. Must start with '^' and end with '$'. Wildcards (e.g. '.*', '+', '?', '[...]') are not allowed. If you do not want to use this feature, set it to '' or 'None'.",
    )
    parser.add_argument(
        "--evaluation-prediction-topic-regex",
        default="",
        help="Regex pattern for evaluation prediction topic name. Must start with '^' and end with '$'. Wildcards (e.g. '.*', '+', '?', '[...]') are not allowed. If you do not want to use this feature, set it to '' or 'None'.",
    )
    parser.add_argument(
        "--degradation-topic",
        default="",
        help="Topic name for degradation information. If you do not want to override the scenario setting, set it to '' or 'None'.",
    )
    parser.add_argument(
        "--ignore-frames",
        default="",
        help="Comma-separated list of frame indices to ignore during evaluation.  If you do not want to ignore any frames, set it to '' or 'None'.",
    )
    parser.add_argument(
        "--ignore-target-uuids",
        default="false",
        help="Whether to ignore target UUIDs during evaluation. If you do not want to ignore target UUIDs, set it to 'false'. It is possible to override scenario setting by setting it to 'true'.",
    )
    parser.add_argument(
        "--enable-metrics-details",
        default="true",
        help="Enable to include metrics details in the evaluation result.",
    )
    parser.add_argument(
        "--enable-analysis",
        default="true",
        help="Enable analysis.",
    )
    parser.add_argument(
        "--analysis-max-distance",
        default="150",
        help="Maximum distance for analysis.",
    )
    parser.add_argument(
        "--analysis-distance-interval",
        default="150",
        help="Distance interval for analysis.",
    )
    parser.add_argument(
        "--result-bag-mode",
        default="full",
        choices=["full", "evaluation_only"],
        help="Topics written to the output rosbag. 'full' copies all topics of the input rosbag. 'evaluation_only' reads and copies only the topics used by the evaluation.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    evaluate(
        args.scenario_path,
        args.rosbag_dir_path,
        args.t4_dataset_path,
        args.result_jsonl_path,
        args.result_archive_path,
        args.storage,
        args.evaluation_detection_topic_regex,
        args.evaluation_tracking_topic_regex,
        args.evaluation_prediction_topic_regex,
        args.degradation_topic,
        args.ignore_frames,
        args.ignore_target_uuids,
        args.enable_metrics_details,
        args.enable_analysis,
        args.analysis_max_distance,
        args.analysis_distance_interval,
        args.result_bag_mode,
    )


if __name__ == "__main__":
    main()
