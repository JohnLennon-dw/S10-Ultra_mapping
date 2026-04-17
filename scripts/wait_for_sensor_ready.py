#!/usr/bin/env python3

import argparse
import collections
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, PointCloud2


def stamp_to_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


class TopicMonitor:
    def __init__(self, name: str, min_samples: int, min_rate_hz: float, max_silence_sec: float, window_size: int):
        self.name = name
        self.min_samples = min_samples
        self.min_rate_hz = min_rate_hz
        self.max_silence_sec = max_silence_sec
        self.samples = collections.deque(maxlen=window_size)

    def add(self, stamp_ns: int, arrival_sec: float) -> None:
        self.samples.append((stamp_ns, arrival_sec))

    def status(self, now_sec: float):
        if len(self.samples) < self.min_samples:
            return False, f"samples={len(self.samples)}/{self.min_samples}"

        last_stamp_ns, last_arrival_sec = self.samples[-1]
        if now_sec - last_arrival_sec > self.max_silence_sec:
            return False, f"stale={now_sec - last_arrival_sec:.2f}s"

        for index in range(1, len(self.samples)):
            if self.samples[index][0] <= self.samples[index - 1][0]:
                return False, "header_stamp_non_monotonic"

        first_arrival_sec = self.samples[0][1]
        span_sec = last_arrival_sec - first_arrival_sec
        if span_sec <= 0.0:
            return False, "arrival_span_too_small"

        rate_hz = (len(self.samples) - 1) / span_sec
        if rate_hz < self.min_rate_hz:
            return False, f"rate={rate_hz:.1f}<{self.min_rate_hz:.1f}Hz"

        return True, f"rate={rate_hz:.1f}Hz"


class SensorReadyGate(Node):
    def __init__(self, args):
        super().__init__("sensor_ready_gate")
        self.args = args
        self.exit_code = None
        self.start_monotonic = time.monotonic()
        self.stable_since = None
        self.last_status_log_sec = 0.0

        self.monitors = {
            "lidar": TopicMonitor("lidar", min_samples=6, min_rate_hz=8.0, max_silence_sec=0.5, window_size=12),
            "imu": TopicMonitor("imu", min_samples=100, min_rate_hz=80.0, max_silence_sec=0.2, window_size=240),
        }

        if args.img_en:
            self.monitors["image"] = TopicMonitor("image", min_samples=6, min_rate_hz=5.0, max_silence_sec=0.6, window_size=12)

        self.create_subscription(PointCloud2, args.lidar_topic, self.on_lidar, qos_profile_sensor_data)
        self.create_subscription(Imu, args.imu_topic, self.on_imu, qos_profile_sensor_data)
        if args.img_en:
            self.create_subscription(Image, args.image_topic, self.on_image, qos_profile_sensor_data)

        self.timer = self.create_timer(0.2, self.on_timer)
        self.get_logger().info(
            "Waiting for sensor readiness: min_warmup=%.1fs hold=%.1fs timeout=%.1fs topics={lidar=%s imu=%s image=%s}"
            % (
                args.min_warmup_sec,
                args.hold_sec,
                args.timeout_sec,
                args.lidar_topic,
                args.imu_topic,
                args.image_topic if args.img_en else "disabled",
            )
        )

    def on_lidar(self, msg: PointCloud2) -> None:
        self.monitors["lidar"].add(stamp_to_ns(msg), time.monotonic())

    def on_imu(self, msg: Imu) -> None:
        self.monitors["imu"].add(stamp_to_ns(msg), time.monotonic())

    def on_image(self, msg: Image) -> None:
        self.monitors["image"].add(stamp_to_ns(msg), time.monotonic())

    def on_timer(self) -> None:
        now_sec = time.monotonic()
        elapsed_sec = now_sec - self.start_monotonic

        if elapsed_sec < self.args.min_warmup_sec:
            self.stable_since = None
            self.maybe_log(now_sec, f"warmup {elapsed_sec:.1f}/{self.args.min_warmup_sec:.1f}s")
            return

        unhealthy = []
        healthy_notes = []
        for name, monitor in self.monitors.items():
            healthy, note = monitor.status(now_sec)
            if healthy:
                healthy_notes.append(f"{name}:{note}")
            else:
                unhealthy.append(f"{name}:{note}")

        if unhealthy:
            self.stable_since = None
            self.maybe_log(now_sec, "not ready " + " | ".join(unhealthy))
        else:
            if self.stable_since is None:
                self.stable_since = now_sec
            held_sec = now_sec - self.stable_since
            self.maybe_log(now_sec, "ready " + " | ".join(healthy_notes) + f" | hold={held_sec:.1f}/{self.args.hold_sec:.1f}s")
            if held_sec >= self.args.hold_sec:
                self.get_logger().info("Sensor readiness gate passed. Starting mapping.")
                self.request_exit(0)

        if elapsed_sec >= self.args.timeout_sec:
            self.get_logger().warn("Sensor readiness gate timed out. Starting mapping with best-effort readiness.")
            self.request_exit(0)

    def maybe_log(self, now_sec: float, message: str) -> None:
        if now_sec - self.last_status_log_sec >= 1.0:
            self.last_status_log_sec = now_sec
            self.get_logger().info(message)

    def request_exit(self, code: int) -> None:
        self.exit_code = code
        self.timer.cancel()


def parse_args():
    parser = argparse.ArgumentParser(description="Wait until sensor topics are stable before starting FAST-LIVO2.")
    parser.add_argument("--lidar-topic", required=True)
    parser.add_argument("--imu-topic", required=True)
    parser.add_argument("--image-topic", required=True)
    parser.add_argument("--img-en", type=int, default=1)
    parser.add_argument("--min-warmup-sec", type=float, default=6.0)
    parser.add_argument("--hold-sec", type=float, default=2.0)
    parser.add_argument("--timeout-sec", type=float, default=30.0)
    args, _unknown = parser.parse_known_args()
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = SensorReadyGate(args)
    try:
        while rclpy.ok() and node.exit_code is None:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        node.get_logger().warn("Sensor readiness gate interrupted.")
        node.exit_code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if node.exit_code is None else node.exit_code)


if __name__ == "__main__":
    main()
