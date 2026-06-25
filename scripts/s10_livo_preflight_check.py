#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read-only S10 LIVO online preflight checks for FAST-LIVO2.

The script only inspects the ROS 2 graph, subscribes to sensor topics, queries tf2,
and reads local YAML files. It does not start, stop, publish to, or reconfigure any
S10 driver or FAST-LIVO process.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import sys
import time
import traceback
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple


DEFAULT_LIDAR_TOPIC = "/lx_camera_node/LxCamera_LidarCloud"
DEFAULT_IMU_TOPIC = "/lx_camera_node/LxCamera_Imu"
DEFAULT_RGB_TOPIC = "/lx_camera_node/LxCamera_Rgb"
DEFAULT_CAMERA_INFO_TOPIC = "/lx_camera_node/LxCamera_RgbInfo"
DEFAULT_TF_PARENT = "mrdvs_tof"
DEFAULT_TF_CHILD = "mrdvs_rgb"

POINTCLOUD_REQUIRED_FIELDS = [
    "x",
    "y",
    "z",
    "intensity",
    "timestamp",
    "roi_index",
    "row_pos",
    "col_pos",
]
POINTCLOUD_WARN_FIELDS = ["exposure_id"]

S10_POINTCLOUD_CONFIG_KEYS = [
    "img_topic",
    "lid_topic",
    "imu_topic",
    "img_en",
    "lidar_en",
    "sensor_qos_depth",
    "use_tf_camera_extrinsic",
    "camera_tf_parent",
    "camera_tf_child",
    "camera_tf_timeout_sec",
    "imu_time_offset",
    "img_time_offset",
    "lidar_time_offset",
    "dual_exposure_input_mode",
    "lidar_type",
    "scan_line",
    "blind",
    "max_range",
    "point_filter_num",
    "filter_size_surf",
    "x_field",
    "y_field",
    "z_field",
    "intensity_field",
    "timestamp_field",
    "roi_field",
    "row_field",
    "col_field",
    "exposure_field",
    "timestamp_unit",
    "timestamp_scale_to_ms",
    "timestamp_is_relative",
    "sort_mode",
    "normalization_mode",
    "frame_duration_sec",
]

CAMERA_CONFIG_KEYS = [
    "cam_model",
    "cam_width",
    "cam_height",
    "scale",
    "cam_fx",
    "cam_fy",
    "cam_cx",
    "cam_cy",
    "cam_d0",
    "cam_d1",
    "cam_d2",
    "cam_d3",
    "cam_d4",
]


class CheckResults:
    """Collects PASS/WARN/FAIL events and metrics for text/JSON output."""

    def __init__(self) -> None:
        self.events: List[Dict[str, str]] = []
        self.metrics: Dict[str, Any] = {}

    def add(self, level: str, section: str, detail: str) -> None:
        level = level.upper()
        if level not in {"PASS", "WARN", "FAIL"}:
            raise ValueError(f"invalid result level: {level}")
        self.events.append({"level": level, "section": section, "detail": detail})

    def pass_(self, section: str, detail: str) -> None:
        self.add("PASS", section, detail)

    def warn(self, section: str, detail: str) -> None:
        self.add("WARN", section, detail)

    def fail(self, section: str, detail: str) -> None:
        self.add("FAIL", section, detail)

    def counts(self) -> Dict[str, int]:
        return {
            level: sum(1 for event in self.events if event["level"] == level)
            for level in ("PASS", "WARN", "FAIL")
        }

    def has_failures(self) -> bool:
        return self.counts()["FAIL"] > 0


def positive_float(value: str) -> float:
    try:
        parsed = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"not a float: {value}") from exc
    if not math.isfinite(parsed) or parsed < 0.0:
        raise argparse.ArgumentTypeError("must be a finite value >= 0")
    return parsed


def build_arg_parser() -> argparse.ArgumentParser:
    default_config_dir = Path(__file__).absolute().parents[1] / "config"
    parser = argparse.ArgumentParser(
        description=(
            "Read-only S10 LIVO preflight checker: ROS graph, sensor rates, "
            "PointCloud2 fields, RGB/CameraInfo metadata, tf2, and FAST-LIVO2 YAML."
        ),
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument(
        "--duration-sec",
        type=positive_float,
        default=3.0,
        help="Sensor sampling duration. Skipped when the graph has no sensor topics.",
    )
    parser.add_argument("--lidar-topic", default=DEFAULT_LIDAR_TOPIC)
    parser.add_argument("--imu-topic", default=DEFAULT_IMU_TOPIC)
    parser.add_argument("--rgb-topic", default=DEFAULT_RGB_TOPIC)
    parser.add_argument("--camera-info-topic", default=DEFAULT_CAMERA_INFO_TOPIC)
    parser.add_argument(
        "--tf-parent",
        default=DEFAULT_TF_PARENT,
        help="tf2 target/parent frame for the S10 ToF/LiDAR frame.",
    )
    parser.add_argument(
        "--tf-child",
        default=DEFAULT_TF_CHILD,
        help="tf2 source/child frame for the S10 RGB frame.",
    )
    parser.add_argument(
        "--tf-timeout-sec",
        type=positive_float,
        default=0.5,
        help="Maximum time to wait for the tf2 transform.",
    )
    parser.add_argument(
        "--config-dir",
        default=str(default_config_dir),
        help="Directory containing s10u_pointcloud2_ros2.yaml and camera_s10u.yaml.",
    )
    parser.add_argument("--json-out", default="", help="Optional path for a machine-readable JSON report.")
    return parser


def import_ros_modules(results: CheckResults) -> Optional[Dict[str, Any]]:
    """Import ROS modules after argparse so --help works without ROS sourced."""
    modules: Dict[str, Any] = {}
    try:
        import rclpy  # type: ignore
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # type: ignore
        from rclpy.time import Time  # type: ignore
        from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2  # type: ignore
    except ImportError as exc:
        results.fail(
            "ROS 2 Python modules",
            f"Required ROS 2 Python import failed: {exc}. Source the ROS 2/workspace setup before running.",
        )
        return None

    modules.update(
        {
            "rclpy": rclpy,
            "Time": Time,
            "DurabilityPolicy": DurabilityPolicy,
            "HistoryPolicy": HistoryPolicy,
            "QoSProfile": QoSProfile,
            "ReliabilityPolicy": ReliabilityPolicy,
            "CameraInfo": CameraInfo,
            "Image": Image,
            "Imu": Imu,
            "PointCloud2": PointCloud2,
        }
    )
    results.pass_("ROS 2 Python modules", "rclpy and sensor_msgs imports are available.")

    try:
        import tf2_ros  # type: ignore
        from tf2_ros import TransformException  # type: ignore

        modules["tf2_ros"] = tf2_ros
        modules["TransformException"] = TransformException
        results.pass_("ROS 2 Python modules", "tf2_ros import is available.")
    except ImportError as exc:
        modules["tf2_ros"] = None
        modules["TransformException"] = Exception
        results.warn("ROS 2 Python modules", f"tf2_ros import failed; tf lookup will be skipped: {exc}")

    return modules


def make_sensor_qos(modules: Dict[str, Any], depth: int = 100) -> Any:
    return modules["QoSProfile"](
        history=modules["HistoryPolicy"].KEEP_LAST,
        depth=depth,
        reliability=modules["ReliabilityPolicy"].BEST_EFFORT,
        durability=modules["DurabilityPolicy"].VOLATILE,
    )


def stamp_to_float(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


class TopicMonitor:
    """Tracks arrivals and header stamp monotonicity for one subscribed topic."""

    def __init__(self, label: str, topic: str) -> None:
        self.label = label
        self.topic = topic
        self.count = 0
        self.arrival_times: List[float] = []
        self.header_stamps: List[float] = []
        self.first_msg: Any = None
        self.last_header_stamp: Optional[float] = None
        self.non_monotonic: List[Tuple[int, float, float]] = []
        self.callback_errors: List[str] = []

    def callback(self, msg: Any) -> None:
        try:
            now = time.monotonic()
            self.count += 1
            self.arrival_times.append(now)
            if self.first_msg is None:
                self.first_msg = msg
            if hasattr(msg, "header") and hasattr(msg.header, "stamp"):
                current = stamp_to_float(msg.header.stamp)
                self.header_stamps.append(current)
                if self.last_header_stamp is not None and current < self.last_header_stamp:
                    self.non_monotonic.append((self.count, self.last_header_stamp, current))
                self.last_header_stamp = current
        except Exception as exc:  # Defensive: do not let one bad message kill the check.
            self.callback_errors.append(f"{type(exc).__name__}: {exc}")

    def frequency_hz(self, fallback_duration: float) -> float:
        if self.count <= 0:
            return 0.0
        if len(self.arrival_times) >= 2:
            span = self.arrival_times[-1] - self.arrival_times[0]
            if span > 0.0:
                return float(len(self.arrival_times) - 1) / span
        if fallback_duration > 0.0:
            return float(self.count) / fallback_duration
        return 0.0


def spin_graph_discovery(rclpy: Any, node: Any, timeout_sec: float = 0.3) -> Dict[str, List[str]]:
    deadline = time.monotonic() + max(0.0, timeout_sec)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    topics: Dict[str, List[str]] = {}
    for name, types in node.get_topic_names_and_types():
        topics[name] = sorted(types)
    return topics


def format_types(types: Sequence[str]) -> str:
    if not types:
        return "(no type information)"
    return ", ".join(types)


def graph_has_only_core_topics(topics: Dict[str, List[str]]) -> bool:
    core = {"/rosout", "/parameter_events"}
    visible = set(topics.keys())
    return bool(visible) and visible.issubset(core)


def add_topic_presence_checks(
    results: CheckResults,
    topics: Dict[str, List[str]],
    args: argparse.Namespace,
) -> Dict[str, bool]:
    expected = {
        "lidar": ("LiDAR PointCloud2 topic", args.lidar_topic, "sensor_msgs/msg/PointCloud2", True),
        "imu": ("IMU topic", args.imu_topic, "sensor_msgs/msg/Imu", True),
        "rgb": ("RGB Image topic", args.rgb_topic, "sensor_msgs/msg/Image", True),
        "camera_info": ("CameraInfo topic", args.camera_info_topic, "sensor_msgs/msg/CameraInfo", False),
    }
    usable: Dict[str, bool] = {}
    for key, (label, topic, expected_type, required) in expected.items():
        actual_types = topics.get(topic)
        if actual_types is None:
            usable[key] = False
            if required:
                results.fail("ROS graph topics", f"{label} is missing: {topic}")
            else:
                results.warn("ROS graph topics", f"{label} is missing: {topic}; CameraInfo metadata will be unavailable.")
            continue
        if expected_type not in actual_types:
            usable[key] = False
            message = (
                f"{label} exists at {topic}, but expected {expected_type}; "
                f"actual types: {format_types(actual_types)}"
            )
            if required:
                results.fail("ROS graph topics", message)
            else:
                results.warn("ROS graph topics", message)
            continue
        usable[key] = True
        results.pass_("ROS graph topics", f"{label} exists: {topic} [{expected_type}]")
    return usable


def point_field_type_name(datatype: int) -> str:
    # Numeric values are part of sensor_msgs/msg/PointField. Importing PointField is
    # not needed here because PointCloud2.fields already carries numeric datatypes.
    names = {
        1: "INT8",
        2: "UINT8",
        3: "INT16",
        4: "UINT16",
        5: "INT32",
        6: "UINT32",
        7: "FLOAT32",
        8: "FLOAT64",
    }
    return names.get(int(datatype), f"UNKNOWN({datatype})")


def evaluate_pointcloud_fields(results: CheckResults, msg: Any) -> Dict[str, Any]:
    fields = list(getattr(msg, "fields", []))
    field_names = [field.name for field in fields]
    field_details = [
        {
            "name": field.name,
            "offset": int(field.offset),
            "datatype": int(field.datatype),
            "datatype_name": point_field_type_name(field.datatype),
            "count": int(field.count),
        }
        for field in sorted(fields, key=lambda item: item.offset)
    ]
    missing = [name for name in POINTCLOUD_REQUIRED_FIELDS if name not in field_names]
    missing_warn = [name for name in POINTCLOUD_WARN_FIELDS if name not in field_names]

    dimensions = f"width={getattr(msg, 'width', '?')}, height={getattr(msg, 'height', '?')}"
    layout = (
        f"point_step={getattr(msg, 'point_step', '?')}, row_step={getattr(msg, 'row_step', '?')}, "
        f"is_bigendian={getattr(msg, 'is_bigendian', '?')}, is_dense={getattr(msg, 'is_dense', '?')}"
    )
    if missing:
        results.fail(
            "PointCloud2 fields",
            f"Missing required fields {missing} on first LiDAR frame ({dimensions}; {layout}). "
            f"Observed fields: {field_names}",
        )
    else:
        results.pass_(
            "PointCloud2 fields",
            f"First LiDAR frame has all required fields {POINTCLOUD_REQUIRED_FIELDS} ({dimensions}; {layout}).",
        )
    if missing_warn:
        results.warn(
            "PointCloud2 fields",
            f"Optional field(s) missing on first LiDAR frame: {missing_warn}; exposure_id absence is allowed but dual-exposure checks are weaker.",
        )
    else:
        results.pass_("PointCloud2 fields", "Optional exposure_id field is present on first LiDAR frame.")
    return {
        "names": field_names,
        "details": field_details,
        "missing_required": missing,
        "missing_optional": missing_warn,
        "width": int(getattr(msg, "width", 0)),
        "height": int(getattr(msg, "height", 0)),
        "point_step": int(getattr(msg, "point_step", 0)),
        "row_step": int(getattr(msg, "row_step", 0)),
        "is_dense": bool(getattr(msg, "is_dense", False)),
    }


def evaluate_rgb_frame(results: CheckResults, msg: Any) -> Dict[str, Any]:
    encoding = getattr(msg, "encoding", "")
    width = int(getattr(msg, "width", 0))
    height = int(getattr(msg, "height", 0))
    step = int(getattr(msg, "step", 0))
    results.pass_(
        "RGB Image frame",
        f"First RGB frame received: encoding={encoding!r}, width={width}, height={height}, step={step}.",
    )
    return {"encoding": encoding, "width": width, "height": height, "step": step}


def evaluate_camera_info(results: CheckResults, msg: Any) -> Dict[str, Any]:
    width = int(getattr(msg, "width", 0))
    height = int(getattr(msg, "height", 0))
    model = getattr(msg, "distortion_model", "")
    k = [float(value) for value in getattr(msg, "k", [])]
    d = [float(value) for value in getattr(msg, "d", [])]
    results.pass_(
        "CameraInfo",
        f"CameraInfo received: model={model!r}, resolution={width}x{height}, K={k}, D={d}.",
    )
    return {"distortion_model": model, "width": width, "height": height, "K": k, "D": d}


def evaluate_monitor(
    results: CheckResults,
    monitor: TopicMonitor,
    duration_sec: float,
    monotonic_required: bool = True,
    no_message_level: str = "FAIL",
) -> Dict[str, Any]:
    hz = monitor.frequency_hz(duration_sec)
    metric: Dict[str, Any] = {
        "topic": monitor.topic,
        "count": monitor.count,
        "arrival_hz": hz,
        "header_stamp_count": len(monitor.header_stamps),
        "non_monotonic": monitor.non_monotonic,
        "callback_errors": monitor.callback_errors,
    }
    if monitor.callback_errors:
        results.fail(
            "Sensor sampling",
            f"{monitor.label} callback saw {len(monitor.callback_errors)} error(s): {monitor.callback_errors[:3]}",
        )
    if monitor.count <= 0:
        detail = f"{monitor.label} received 0 messages during {duration_sec:.3f}s on {monitor.topic}."
        if no_message_level.upper() == "WARN":
            results.warn("Sensor sampling", detail)
        else:
            results.fail("Sensor sampling", detail)
    else:
        results.pass_(
            "Sensor sampling",
            f"{monitor.label} received {monitor.count} message(s) in {duration_sec:.3f}s; arrival rate ~= {hz:.3f} Hz.",
        )

    if monotonic_required and monitor.count > 0:
        if monitor.non_monotonic:
            first = monitor.non_monotonic[0]
            results.fail(
                "Header stamp monotonicity",
                f"{monitor.label} header stamps are not monotonic; first violation at message #{first[0]}: {first[1]:.9f} -> {first[2]:.9f}.",
            )
        elif len(monitor.header_stamps) >= 2:
            results.pass_(
                "Header stamp monotonicity",
                f"{monitor.label} header stamps are monotonic over {len(monitor.header_stamps)} sample(s).",
            )
        else:
            results.warn(
                "Header stamp monotonicity",
                f"{monitor.label} had only {len(monitor.header_stamps)} header stamp sample(s); monotonicity is inconclusive.",
            )
    return metric


def sample_sensor_topics(
    results: CheckResults,
    modules: Dict[str, Any],
    node: Any,
    args: argparse.Namespace,
    usable: Dict[str, bool],
) -> Dict[str, Any]:
    rclpy = modules["rclpy"]
    qos = make_sensor_qos(modules)
    subscriptions: List[Any] = []
    monitors: Dict[str, TopicMonitor] = {}

    subscription_specs = [
        ("lidar", "LiDAR", args.lidar_topic, modules["PointCloud2"]),
        ("imu", "IMU", args.imu_topic, modules["Imu"]),
        ("rgb", "RGB", args.rgb_topic, modules["Image"]),
        ("camera_info", "CameraInfo", args.camera_info_topic, modules["CameraInfo"]),
    ]

    for key, label, topic, msg_type in subscription_specs:
        if not usable.get(key, False):
            continue
        monitor = TopicMonitor(label=label, topic=topic)
        monitors[key] = monitor
        subscriptions.append(node.create_subscription(msg_type, topic, monitor.callback, qos))

    _ = subscriptions  # Keep subscription references alive for the sampling window.
    if not monitors:
        results.warn("Sensor sampling", "No usable sensor topics were available for subscription; skipping the sampling window.")
        return {"skipped": True, "monitors": {}}

    deadline = time.monotonic() + args.duration_sec
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
    # One extra non-blocking spin helps deliver messages that arrived just before the deadline.
    rclpy.spin_once(node, timeout_sec=0.0)

    metrics: Dict[str, Any] = {"skipped": False, "monitors": {}}
    for key in ("lidar", "imu", "rgb"):
        if key in monitors:
            metrics["monitors"][key] = evaluate_monitor(results, monitors[key], args.duration_sec)
    if "camera_info" in monitors:
        camera_metric = evaluate_monitor(
            results,
            monitors["camera_info"],
            args.duration_sec,
            monotonic_required=False,
            no_message_level="WARN",
        )
        if monitors["camera_info"].count <= 0:
            results.warn(
                "CameraInfo",
                f"CameraInfo topic exists but no message was received during {args.duration_sec:.3f}s on {args.camera_info_topic}.",
            )
        metrics["monitors"]["camera_info"] = camera_metric

    if "lidar" in monitors and monitors["lidar"].first_msg is not None:
        metrics["pointcloud2"] = evaluate_pointcloud_fields(results, monitors["lidar"].first_msg)
    elif usable.get("lidar", False):
        results.fail("PointCloud2 fields", "Cannot inspect PointCloud2 fields because no LiDAR frame was received.")

    if "rgb" in monitors and monitors["rgb"].first_msg is not None:
        metrics["rgb_image"] = evaluate_rgb_frame(results, monitors["rgb"].first_msg)
    elif usable.get("rgb", False):
        results.fail("RGB Image frame", "Cannot report RGB encoding/size because no RGB frame was received.")

    if "camera_info" in monitors and monitors["camera_info"].first_msg is not None:
        metrics["camera_info"] = evaluate_camera_info(results, monitors["camera_info"].first_msg)
    elif not usable.get("camera_info", False):
        # Presence/type check already emitted WARN. Keep this explicit in the metadata section.
        results.warn("CameraInfo", "CameraInfo metadata was not read because the topic was missing or unusable.")

    return metrics


def query_tf_transform(
    results: CheckResults,
    modules: Dict[str, Any],
    node: Any,
    args: argparse.Namespace,
) -> Dict[str, Any]:
    tf2_ros = modules.get("tf2_ros")
    if tf2_ros is None:
        results.warn("tf2", "Skipped tf2 lookup because tf2_ros is unavailable.")
        return {"available": False, "skipped": True, "reason": "tf2_ros unavailable"}

    rclpy = modules["rclpy"]
    transform_exception = modules.get("TransformException", Exception)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    _ = listener  # Keep listener alive.

    deadline = time.monotonic() + args.tf_timeout_sec
    last_error = "transform not available"
    while True:
        try:
            transform = buffer.lookup_transform(args.tf_parent, args.tf_child, modules["Time"]())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            metric = {
                "available": True,
                "parent": args.tf_parent,
                "child": args.tf_child,
                "translation": {"x": translation.x, "y": translation.y, "z": translation.z},
                "rotation_xyzw": {"x": rotation.x, "y": rotation.y, "z": rotation.z, "w": rotation.w},
            }
            results.pass_(
                "tf2",
                f"Found transform {args.tf_parent} -> {args.tf_child}: "
                f"t=({translation.x:.6f}, {translation.y:.6f}, {translation.z:.6f}), "
                f"q=({rotation.x:.6f}, {rotation.y:.6f}, {rotation.z:.6f}, {rotation.w:.6f}).",
            )
            return metric
        except transform_exception as exc:  # type: ignore[misc]
            last_error = str(exc)
        except Exception as exc:
            # Treat unexpected tf2 lookup failures as WARN because the rest of the preflight is still valid.
            last_error = f"{type(exc).__name__}: {exc}"
        now = time.monotonic()
        if now >= deadline:
            break
        rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - now)))

    results.warn(
        "tf2",
        f"Transform {args.tf_parent} -> {args.tf_child} was not available within {args.tf_timeout_sec:.3f}s: {last_error}",
    )
    return {
        "available": False,
        "skipped": False,
        "parent": args.tf_parent,
        "child": args.tf_child,
        "timeout_sec": args.tf_timeout_sec,
        "last_error": last_error,
    }


def strip_inline_comment(value: str) -> str:
    in_single = False
    in_double = False
    escaped = False
    for index, char in enumerate(value):
        if escaped:
            escaped = False
            continue
        if char == "\\":
            escaped = True
            continue
        if char == "'" and not in_double:
            in_single = not in_single
            continue
        if char == '"' and not in_single:
            in_double = not in_double
            continue
        if char == "#" and not in_single and not in_double:
            return value[:index].rstrip()
    return value.rstrip()


def scan_yaml_text(path: Path, keys: Iterable[str]) -> Dict[str, List[Dict[str, Any]]]:
    key_set = set(keys)
    key_pattern = "|".join(re.escape(key) for key in sorted(key_set, key=len, reverse=True))
    pattern = re.compile(rf"^\s*[\"']?(?P<key>{key_pattern})[\"']?\s*:\s*(?P<value>.*?)\s*$")
    hits: Dict[str, List[Dict[str, Any]]] = {key: [] for key in key_set}
    text = path.read_text(encoding="utf-8", errors="replace")
    for line_number, line in enumerate(text.splitlines(), start=1):
        match = pattern.match(line)
        if not match:
            continue
        key = match.group("key")
        raw_value = strip_inline_comment(match.group("value")).strip()
        hits[key].append({"line": line_number, "value": raw_value})
    return {key: value for key, value in hits.items() if value}


def summarize_yaml_hits(hits: Dict[str, List[Dict[str, Any]]], keys: Sequence[str]) -> str:
    parts: List[str] = []
    for key in keys:
        values = hits.get(key, [])
        if not values:
            continue
        # If duplicated, show all distinct occurrences with line numbers; otherwise show one concise value.
        rendered_values = []
        for entry in values:
            value = entry["value"] if entry["value"] != "" else "<empty>"
            rendered_values.append(f"L{entry['line']}={value}")
        parts.append(f"{key}({'; '.join(rendered_values)})")
    if not parts:
        return "no requested key parameters found by text scan"
    return "; ".join(parts)


def read_config_files(results: CheckResults, args: argparse.Namespace) -> Dict[str, Any]:
    config_dir = Path(args.config_dir).expanduser()
    if not config_dir.is_absolute():
        config_dir = Path.cwd() / config_dir
    config_dir = config_dir.resolve()
    metrics: Dict[str, Any] = {"config_dir": str(config_dir), "files": {}}

    specs = [
        ("s10u_pointcloud2_ros2.yaml", S10_POINTCLOUD_CONFIG_KEYS),
        ("camera_s10u.yaml", CAMERA_CONFIG_KEYS),
    ]
    for filename, keys in specs:
        path = config_dir / filename
        file_metric: Dict[str, Any] = {"path": str(path), "exists": path.exists()}
        if not path.exists():
            results.warn("YAML config", f"Optional config file not found: {path}")
            metrics["files"][filename] = file_metric
            continue
        try:
            hits = scan_yaml_text(path, keys)
            file_metric["keys"] = hits
            file_metric["scan_mode"] = "text"
            results.pass_("YAML config", f"{filename}: {summarize_yaml_hits(hits, keys)}")
        except Exception as exc:
            file_metric["error"] = f"{type(exc).__name__}: {exc}"
            results.warn("YAML config", f"Could not read optional config file {path}: {type(exc).__name__}: {exc}")
        metrics["files"][filename] = file_metric
    return metrics


def print_report(results: CheckResults, args: argparse.Namespace, exit_code: int) -> None:
    print("S10 LIVO Preflight Check (read-only)")
    print("=" * 38)
    print(f"duration_sec={args.duration_sec:.3f}")
    print(f"lidar_topic={args.lidar_topic}")
    print(f"imu_topic={args.imu_topic}")
    print(f"rgb_topic={args.rgb_topic}")
    print(f"camera_info_topic={args.camera_info_topic}")
    print(f"tf_query={args.tf_parent} -> {args.tf_child} (timeout {args.tf_timeout_sec:.3f}s)")
    print(f"config_dir={args.config_dir}")
    print()

    current_section: Optional[str] = None
    for event in results.events:
        section = event["section"]
        if section != current_section:
            if current_section is not None:
                print()
            print(f"[{section}]")
            current_section = section
        print(f"{event['level']:>4}  {event['detail']}")

    counts = results.counts()
    print()
    print("Summary")
    print("-------")
    print(f"PASS={counts['PASS']} WARN={counts['WARN']} FAIL={counts['FAIL']}")
    if exit_code == 0:
        exit_text = "no FAIL"
    elif exit_code == 1:
        exit_text = "FAIL present"
    else:
        exit_text = "script error"
    print(f"Exit code: {exit_code} ({exit_text})")


def write_json_report(results: CheckResults, args: argparse.Namespace, exit_code: int) -> None:
    if not args.json_out:
        return
    json_path = Path(args.json_out).expanduser()
    if not json_path.is_absolute():
        json_path = Path.cwd() / json_path
    json_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "summary": results.counts(),
        "ok": not results.has_failures(),
        "exit_code": exit_code,
        "arguments": {
            "duration_sec": args.duration_sec,
            "lidar_topic": args.lidar_topic,
            "imu_topic": args.imu_topic,
            "rgb_topic": args.rgb_topic,
            "camera_info_topic": args.camera_info_topic,
            "tf_parent": args.tf_parent,
            "tf_child": args.tf_child,
            "tf_timeout_sec": args.tf_timeout_sec,
            "config_dir": args.config_dir,
        },
        "events": results.events,
        "metrics": results.metrics,
    }
    json_path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    print(f"\nJSON report written: {json_path}")


def run_preflight(args: argparse.Namespace, results: CheckResults) -> int:
    modules = import_ros_modules(results)
    if modules is None:
        results.metrics["config"] = read_config_files(results, args)
        return 1

    rclpy = modules["rclpy"]
    node = None
    try:
        rclpy.init(args=None)
        node = rclpy.create_node("s10_livo_preflight_check")
        topics = spin_graph_discovery(rclpy, node)
        results.metrics["topics_seen"] = topics
        if topics:
            topic_list = ", ".join(sorted(topics.keys()))
            results.pass_("ROS graph topics", f"Discovered {len(topics)} topic(s): {topic_list}")
        else:
            results.warn("ROS graph topics", "No ROS topics were discovered from the current graph.")

        usable = add_topic_presence_checks(results, topics, args)
        only_core = graph_has_only_core_topics(topics)
        usable_data_count = sum(1 for key in ("lidar", "imu", "rgb", "camera_info") if usable.get(key, False))
        if only_core and usable_data_count == 0:
            results.warn(
                "Sensor sampling",
                "ROS graph contains only /rosout and /parameter_events; skipping duration wait so missing topics fail quickly.",
            )
            results.metrics["sampling"] = {"skipped": True, "reason": "core graph only"}
        else:
            results.metrics["sampling"] = sample_sensor_topics(results, modules, node, args, usable)

        results.metrics["tf2"] = query_tf_transform(results, modules, node, args)
        results.metrics["config"] = read_config_files(results, args)
        return 1 if results.has_failures() else 0
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    results = CheckResults()
    try:
        exit_code = run_preflight(args, results)
        print_report(results, args, exit_code)
        write_json_report(results, args, exit_code)
        return exit_code
    except KeyboardInterrupt:
        results.fail("Script", "Interrupted by user.")
        print_report(results, args, 2)
        return 2
    except Exception as exc:
        results.fail("Script", f"Unexpected script error: {type(exc).__name__}: {exc}")
        results.metrics["script_error_traceback"] = traceback.format_exc()
        print_report(results, args, 2)
        if os.environ.get("S10_LIVO_PREFLIGHT_DEBUG"):
            traceback.print_exc()
        return 2


if __name__ == "__main__":
    sys.exit(main())
