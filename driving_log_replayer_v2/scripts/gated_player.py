#!/usr/bin/env python3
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
Completion-gated playback: release the bag one camera cycle at a time.

The player is started paused. The controller indexes the (sqlite3) input bag in the player's
order and, per cycle of the gated cameras, bursts exactly the messages up to and including that
cycle's images. It then waits until every detector has finished the cycle:
  - YOLOX: /perception/object_recognition/detection/rois<k> with the image's own stamp (exact),
  - StreamPETR: its objects stamp at or after the cycle (short timeout: it skips some cycles),
  - PTv3: its objects stamp at or after the newest concatenated cloud.
  A timed-out input is not waited for again (PTv3 answers no cloud before its first output).
So no detector ever has to drop an input because the next one arrived while it was busy, and the
playback runs as fast as the slowest detector instead of at a fixed rate.

Usage: gated_player.py [options] -- ros2 bag play <bag> ... (the play command of the launch)
"""

from __future__ import annotations

import argparse
import glob
import os
import signal
import sqlite3
import struct
import subprocess
import sys
import threading
import time

CAMERA_TOPIC = "/sensing/camera/camera{}/image_raw/compressed"
ROIS_TOPIC = "/perception/object_recognition/detection/rois{}"
STREAMPETR_TOPIC = "/perception/object_recognition/detection/streampetr/objects"
PTV3_TOPIC = "/perception/object_recognition/detection/ptv3/objects"
CONCAT_TOPIC = "/sensing/lidar/concatenated/pointcloud"


def log(msg: str) -> None:
    print(f"[gated_player] {msg}", flush=True)


def header_stamp(data: bytes) -> int | None:
    if len(data) < 12 or data[0:2] != b"\x00\x01":
        return None
    sec, nanosec = struct.unpack_from("<iI", data, 4)
    return sec * 1_000_000_000 + nanosec


def build_plan(bag: str, cameras: list[int]) -> list[tuple[int, dict[int, int], int]]:
    """
    [(messages to burst, {camera: image stamp}, recording timestamp)]: one segment per group of messages with the same
    recording timestamp that contains gated camera images (the vehicle records a camera cycle in
    one go, and the normal player publishes such a group back to back). Bag order.
    """
    files = (
        sorted(glob.glob(os.path.join(bag, "*.db3"))) if os.path.isdir(bag) else [bag]
    )
    if len(files) != 1 or not files[0].endswith(".db3"):
        msg = f"gated playback needs a one-file sqlite3 bag: {bag}"
        raise ValueError(msg)
    c = sqlite3.connect(f"file:{files[0]}?mode=ro&immutable=1", uri=True)
    camera_ids = {
        topic_id: k
        for k in cameras
        for (topic_id,) in c.execute(
            "SELECT id FROM topics WHERE name = ?", (CAMERA_TOPIC.format(k),)
        )
    }
    plan: list[tuple[int, dict[int, int], int]] = []
    count, group, group_ts = 0, {}, None
    for topic_id, ts, prefix in c.execute(
        "SELECT topic_id, timestamp, substr(data, 1, 16) FROM messages ORDER BY timestamp, id"
    ):
        if (
            ts != group_ts and group
        ):  # the previous timestamp group had camera images: gate here
            plan.append((count, group, group_ts))
            count, group = 0, {}
        group_ts = ts
        count += 1
        k = camera_ids.get(topic_id)
        if k is not None:
            stamp = header_stamp(bytes(prefix))
            if stamp is not None:
                group[k] = stamp
    plan.append((count, group, group_ts or 0))
    return plan


def a_clock_all(args: argparse.Namespace) -> bool:
    return getattr(args, "clock_mode", "all") == "all"


class GatedPlayer:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.cv = threading.Condition()
        self.rois: dict[int, set[int]] = {k: set() for k in args.cameras}
        self.streampetr = self.ptv3 = self.concat = -1
        self.arrivals: dict[str, dict[int, float]] = {
            "ptv3": {},
            "concat": {},
        }  # stamp -> first wall time
        self.stop = False
        cmd = list(args.play_cmd)
        # Bursting with a fixed-rate /clock makes sim time jump a whole group at once, and timers
        # on sim time (e.g. the tracker's publisher) then fire once instead of once per period:
        # publish /clock before every replayed message instead, so sim time moves in small steps.
        if a_clock_all(args) and "--clock" in cmd:
            i = cmd.index("--clock")
            del cmd[
                i : i + 2
                if i + 1 < len(cmd) and cmd[i + 1].replace(".", "").isdigit()
                else i + 1
            ]
            cmd.append("--clock-topics-all")
        for flag in ("--start-paused", "--disable-keyboard-controls"):
            if flag not in cmd:
                cmd.append(flag)
        log("spawning: " + " ".join(cmd))
        self.child = subprocess.Popen(cmd, start_new_session=True)
        self.bag = cmd[cmd.index("play") + 1]
        self.play_rate = cmd[cmd.index("--rate") + 1] if "--rate" in cmd else "1.0"

    # callbacks (raw messages; only the header stamp is read)
    def _on_rois(self, k: int, data: bytes) -> None:
        stamp = header_stamp(bytes(data))
        with self.cv:
            if stamp is not None:
                self.rois[k].add(stamp)
            self.cv.notify_all()

    def _on_latest(self, attr: str, data: bytes) -> None:
        stamp = header_stamp(bytes(data))
        with self.cv:
            if stamp is not None and attr in self.arrivals:
                self.arrivals[attr].setdefault(stamp, time.monotonic())
            if stamp is not None and stamp > getattr(self, attr):
                setattr(self, attr, stamp)
            self.cv.notify_all()

    def detectors_started(self) -> bool:
        """Every gated detector has published at least once."""
        return (
            all(self.rois[k] for k in self.rois)
            and self.streampetr >= 0
            and self.ptv3 >= 0
        )

    def alive(self) -> bool:
        return not self.stop and self.child.poll() is None

    def wait(self, pred, timeout: float) -> bool:
        end = time.monotonic() + timeout
        with self.cv:
            while not pred():
                remaining = end - time.monotonic()
                if remaining <= 0 or not self.alive():
                    return False
                self.cv.wait(min(remaining, 0.02))
            return True

    def setup(self) -> str:
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from rosbag2_interfaces.srv import Burst
        from rosidl_runtime_py.utilities import get_message

        rclpy.init(args=[sys.argv[0]], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(
            "gated_player_controller",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, False)],
        )
        self.Burst = Burst
        self.cli_burst = self.node.create_client(
            Burst, self.args.player_node + "/burst"
        )
        objects = get_message("autoware_perception_msgs/msg/DetectedObjects")
        rois = get_message("tier4_perception_msgs/msg/DetectedObjectsWithFeature")
        cloud = get_message("sensor_msgs/msg/PointCloud2")
        for k in self.args.cameras:
            self.node.create_subscription(
                rois,
                ROIS_TOPIC.format(k),
                lambda d, k=k: self._on_rois(k, d),
                50,
                raw=True,
            )
        self.node.create_subscription(
            objects,
            STREAMPETR_TOPIC,
            lambda d: self._on_latest("streampetr", d),
            50,
            raw=True,
        )
        self.node.create_subscription(
            objects, PTV3_TOPIC, lambda d: self._on_latest("ptv3", d), 50, raw=True
        )
        self.node.create_subscription(
            cloud,
            CONCAT_TOPIC,
            lambda d: self._on_latest("concat", d),
            qos_profile_sensor_data,
            raw=True,
        )
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(self.node)
        threading.Thread(target=executor.spin, daemon=True).start()
        deadline = time.monotonic() + self.args.ready_timeout
        while not self.cli_burst.wait_for_service(timeout_sec=0.2):
            if not self.alive() or time.monotonic() > deadline:
                return "burst service not available"
        return ""

    def burst(self, n: int) -> int:
        done = 0
        while done < n and self.alive():
            future = self.cli_burst.call_async(
                self.Burst.Request(num_messages=n - done)
            )
            end = time.monotonic() + 60.0
            while not future.done():
                if not self.alive() or time.monotonic() > end:
                    return done
                time.sleep(0.001)
            got = future.result().actually_burst
            if got == 0:
                break
            done += got
        return done

    def run(self) -> None:
        """
        Burst the bag group by group (a group = messages with one recording timestamp that
        contain camera images, plus everything before it). Before a group goes out, wait only for
        the detectors it feeds that are still busy with their previous input:
          - YOLOX k must have published the previous image of camera k (exact stamp),
          - StreamPETR the previous anchor image, before any camera image (it drops updates
            that arrive during its inference),
          - PTv3 the newest concatenated cloud (short timeout: it skips some clouds by design).
        So no detector gets a new input while it is busy, but they keep working in parallel.
        """
        a = self.args
        plan = build_plan(self.bag, sorted(set(a.cameras) | set(a.petr_cameras)))
        log(
            f"plan: {len(plan)} camera groups over {sum(n for n, _, _ in plan)} messages"
        )
        t0 = time.monotonic()
        stats = {
            "groups": 0,
            "rois_waits": 0,
            "rois_timeouts": 0,
            "petr_waits": 0,
            "petr_timeouts": 0,
            "ptv3_waits": 0,
            "ptv3_timeouts": 0,
            "horizon_waits": 0,
            "horizon_timeouts": 0,
        }
        last_image: dict[int, int] = {}
        last_anchor = -1
        last_petr_release = 0.0
        # A detector that does not answer an input within its timeout (PTv3 before its first output,
        # a StreamPETR cycle it skipped) is not waited for again for the same input: otherwise
        # every following group waits the full timeout until the next input comes.
        petr_given_up = ptv3_given_up = None
        # Camera-lidar fusion waits a short sim time (msg3d_timeout_sec, 0.05 s) for the rois of a
        # cloud. Sim time follows the released messages, so it must not run more than
        # rois_horizon past an image whose rois YOLOX has not published yet.
        outstanding: list[
            tuple[int, int, int]
        ] = []  # (recording ts, camera, image stamp)
        horizon_ns = int(a.rois_horizon * 1e9)
        # Start-up: with the player held, sim time stands still, and the first inputs are not
        # answered until later messages move it on (the short timeouts used to break that tie,
        # at 3 s each). So until every detector has published once, or warmup seconds of the
        # recording have gone out, release the groups at the plain play rate without waiting,
        # exactly as the normal player does, and gate from there on.
        rate = float(self.play_rate)
        warm, first_ts, prev_ts, warm_groups = a.warmup > 0, None, None, 0
        for n, group, group_ts in plan:
            if not self.alive():
                break
            if warm:
                first_ts = group_ts if first_ts is None else first_ts
                if self.detectors_started() or group_ts - first_ts > a.warmup * 1e9:
                    warm = False
                    log(
                        f"warm-up over after {warm_groups} groups, {(group_ts - first_ts) / 1e9:.2f} s of the recording; "
                        f"all detectors started: {self.detectors_started()}"
                    )
            if warm:
                if prev_ts is not None:
                    time.sleep(min(max(group_ts - prev_ts, 0) / 1e9 / rate, 1.0))
                prev_ts = group_ts
                if self.burst(n) < n:
                    log(
                        "WARNING: the player burst fewer messages than planned; stop gating"
                    )
                    break
                warm_groups += 1
                stats["groups"] += 1
                last_image.update({k: v for k, v in group.items() if k in self.rois})
                anchors = [group[k] for k in a.petr_anchors if k in group]
                if anchors:
                    last_anchor = min(anchors)
                continue
            if horizon_ns > 0:
                due = [
                    (k, st)
                    for ts, k, st in outstanding
                    if ts <= group_ts - horizon_ns and st not in self.rois[k]
                ]
                for k, st in due:
                    stats["horizon_waits"] += 1
                    if not self.wait(
                        lambda k=k, st=st: st in self.rois[k], a.rois_timeout
                    ):
                        stats["horizon_timeouts"] += 1
                outstanding = [
                    o
                    for o in outstanding
                    if o[2] not in self.rois[o[1]] and o[0] > group_ts - horizon_ns
                ]
            for k in group:
                if k not in self.rois:
                    continue  # a StreamPETR-only camera
                prev = last_image.get(k)
                if prev is not None and prev not in self.rois[k]:
                    stats["rois_waits"] += 1
                    if not self.wait(
                        lambda k=k, prev=prev: prev in self.rois[k], a.rois_timeout
                    ):
                        stats["rois_timeouts"] += 1
            # StreamPETR loses image updates that arrive during its inference: no camera image at
            # all goes out until it has finished the last anchor image.
            feeds_petr = (
                any(k in group for k in a.petr_cameras)
                if a.petr_gate == "all"
                else any(k in group for k in a.petr_anchors)
            )
            if (
                a.petr_gate != "none"
                and last_anchor >= 0
                and feeds_petr
                and self.streampetr < last_anchor
                and last_anchor != petr_given_up
            ):
                stats["petr_waits"] += 1
                if not self.wait(
                    lambda f=last_anchor: self.streampetr >= f, a.petr_timeout
                ):
                    stats["petr_timeouts"] += 1
                    petr_given_up = last_anchor
            target = self.concat
            if self.ptv3 < target and target != ptv3_given_up:
                stats["ptv3_waits"] += 1
                if not self.wait(lambda t=target: self.ptv3 >= t, a.ptv3_timeout):
                    stats["ptv3_timeouts"] += 1
                    ptv3_given_up = target
            # StreamPETR stores the other cameras' images in callbacks of the same thread as the
            # anchor's inference: give it time to store them before the anchor arrives (normal
            # playback has the recorded spacing between them).
            if any(k in group for k in a.petr_anchors):
                gap = a.anchor_gap - (time.monotonic() - last_petr_release)
                if gap > 0:
                    time.sleep(gap)
            if self.burst(n) < n:
                log(
                    "WARNING: the player burst fewer messages than planned; stop gating"
                )
                break
            if any(k in group for k in a.petr_cameras):
                last_petr_release = time.monotonic()
            stats["groups"] += 1
            last_image.update({k: v for k, v in group.items() if k in self.rois})
            outstanding.extend(
                (group_ts, k, v) for k, v in group.items() if k in self.rois
            )
            anchors = [group[k] for k in a.petr_anchors if k in group]
            if anchors:
                last_anchor = min(anchors)
            if stats["groups"] % a.log_every == 0:
                log(f"{stats} wall={time.monotonic() - t0:.1f}s")
        log(f"done: {stats} wall={time.monotonic() - t0:.1f}s")
        self.trace_summary()
        self.burst(10**9)  # anything after the last image

    def trace_summary(self) -> None:
        """How PTv3 answers the concatenated clouds: same stamp or not, and how late (wall time)."""
        time.sleep(2.0)
        with self.cv:
            concat, ptv3 = dict(self.arrivals["concat"]), dict(self.arrivals["ptv3"])
        same = sorted(s for s in concat if s in ptv3)
        lat = sorted((ptv3[s] - concat[s]) * 1000 for s in same)

        def pct(q):
            return (
                lat[min(len(lat) - 1, int(q * (len(lat) - 1)))] if lat else float("nan")
            )

        missing = sorted(s for s in concat if s not in ptv3)
        log(
            f"ptv3 trace: concat={len(concat)} ptv3={len(ptv3)} same_stamp={len(same)} "
            f"ptv3_not_in_concat={len(set(ptv3) - set(concat))} missing={len(missing)} "
            f"latency_ms p10={pct(0.1):.0f} p50={pct(0.5):.0f} p90={pct(0.9):.0f} p99={pct(0.99):.0f} max={pct(1):.0f} "
            f"over_200ms={sum(x > 200 for x in lat)}"
        )
        if missing:
            log(
                "ptv3 trace: missing at concat index "
                + str([sorted(concat).index(s) for s in missing][:40])
            )

    def terminate_child(self) -> None:
        if self.child.poll() is None:
            os.killpg(self.child.pid, signal.SIGINT)
            try:
                self.child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid, signal.SIGKILL)


def main() -> None:
    argv = sys.argv[1:]
    if "--" not in argv:
        sys.exit("usage: gated_player.py [options] -- <play command>")
    split = argv.index("--")
    p = argparse.ArgumentParser()
    p.add_argument("--cameras", default="0,1,2,3,4,5")
    p.add_argument("--rois-timeout", type=float, default=3.0)
    p.add_argument("--petr-timeout", type=float, default=0.5)
    p.add_argument(
        "--clock-mode",
        choices=["all", "keep"],
        default=os.environ.get("GATED_CLOCK", "all"),
        help="all: /clock before every replayed message (default); keep: the launch's --clock",
    )
    p.add_argument(
        "--anchor-gap",
        type=float,
        default=float(os.environ.get("GATED_ANCHOR_GAP", "0.0")),
        help="wall seconds between the last other StreamPETR image and the anchor image",
    )
    p.add_argument(
        "--petr-cameras",
        default="8,6,10,7,9",
        help="StreamPETR input cameras (x2 launch order)",
    )
    p.add_argument(
        "--petr-anchors",
        default="8",
        help="StreamPETR anchor camera: it runs when this image arrives",
    )
    p.add_argument(
        "--spacing", type=float, default=0.004, help="wall seconds between images"
    )
    p.add_argument(
        "--petr-gate",
        choices=["all", "anchor", "none"],
        default=os.environ.get("GATED_PETR_GATE", "all"),
        help="hold every camera image (all) or only anchor images (anchor) until StreamPETR finished",
    )
    p.add_argument("--ptv3-timeout", type=float, default=0.2)
    p.add_argument(
        "--warmup",
        type=float,
        default=float(os.environ.get("GATED_WARMUP", "5.0")),
        help="recording seconds released at the plain play rate until every detector has published once (0 = off)",
    )
    p.add_argument(
        "--rois-horizon",
        type=float,
        default=float(os.environ.get("GATED_ROIS_HORIZON", "0.03")),
        help="sim seconds the playback may run ahead of an image without rois (0 = off)",
    )
    p.add_argument("--ready-timeout", type=float, default=60.0)
    p.add_argument("--player-node", default="/rosbag2_player")
    p.add_argument("--log-every", type=int, default=200)
    args = p.parse_args(argv[:split])
    args.play_cmd = argv[split + 1 :]
    args.cameras = [int(k) for k in args.cameras.split(",") if k.strip()]
    args.petr_anchors = [int(k) for k in args.petr_anchors.split(",") if k.strip()]
    args.petr_cameras = [int(k) for k in args.petr_cameras.split(",") if k.strip()]
    player = GatedPlayer(args)

    def on_signal(_signum: int, _frame: object) -> None:
        player.stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        error = player.setup()
        if error:
            log(f"ERROR: {error}; playing without gating")
            player.burst(10**9)
        else:
            player.run()
        # the player normally exits at the end of the bag; do not wait for ever if it stays paused
        end = time.monotonic() + 15.0
        while player.alive() and time.monotonic() < end:
            time.sleep(0.2)
    finally:
        player.terminate_child()
        os._exit(player.child.returncode or 0)


if __name__ == "__main__":
    main()
