#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read-only S10 camera calibration consistency checker for FAST-LIVO2.

This tool inspects the visual projection chain used by the S10 FAST-LIVO2 setup:
local camera intrinsics YAML, FAST-LIVO LiDAR/ToF->RGB extrinsics YAML, live
CameraInfo/Image metadata, and the tf2 transform between the ToF and RGB frames.
It never starts/stops/reconfigures the S10 driver or FAST-LIVO; it only reads
files, subscribes to topics, and queries tf2.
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


DEFAULT_CAMERA_INFO_TOPIC = "/lx_camera_node/LxCamera_RgbInfo"
DEFAULT_RGB_TOPIC = "/lx_camera_node/LxCamera_Rgb"
DEFAULT_TF_PARENT = "mrdvs_tof"
DEFAULT_TF_CHILD = "mrdvs_rgb"

CAMERA_KEYS = [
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
CAMERA_REQUIRED_KEYS = [key for key in CAMERA_KEYS if key not in {"cam_width", "cam_height"}]
CAMERA_DIMENSION_KEYS = ["cam_width", "cam_height"]

LIVO_REQUIRED_PATHS = [
    "extrin_calib.use_tf_camera_extrinsic",
    "extrin_calib.camera_tf_parent",
    "extrin_calib.camera_tf_child",
    "extrin_calib.Rcl",
    "extrin_calib.Pcl",
    "extrin_calib.extrinsic_T",
    "extrin_calib.extrinsic_R",
    "time_offset.img_time_offset",
]

EPS = 1.0e-12


class CheckResults:
    """Collect PASS/WARN/FAIL events and metrics for text/JSON output."""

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
        return {level: sum(1 for event in self.events if event["level"] == level) for level in ("PASS", "WARN", "FAIL")}

    def has_failures(self) -> bool:
        return self.counts()["FAIL"] > 0


class TopicMonitor:
    """Stores the first live message and arrival count for one subscription."""

    def __init__(self, label: str, topic: str) -> None:
        self.label = label
        self.topic = topic
        self.count = 0
        self.first_msg: Any = None
        self.arrival_times: List[float] = []
        self.callback_errors: List[str] = []

    def callback(self, msg: Any) -> None:
        try:
            self.count += 1
            self.arrival_times.append(time.monotonic())
            if self.first_msg is None:
                self.first_msg = msg
        except Exception as exc:  # Defensive: a malformed message should not kill the checker.
            self.callback_errors.append(f"{type(exc).__name__}: {exc}")

    def frequency_hz(self, sample_sec: float) -> float:
        if self.count <= 0:
            return 0.0
        if len(self.arrival_times) >= 2:
            span = self.arrival_times[-1] - self.arrival_times[0]
            if span > 0.0:
                return float(len(self.arrival_times) - 1) / span
        if sample_sec > 0.0:
            return float(self.count) / sample_sec
        return 0.0


def nonnegative_float(value: str) -> float:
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
            "Read-only S10 camera calibration checker: compares camera YAML, "
            "FAST-LIVO YAML Rcl/Pcl, live CameraInfo/RGB metadata, and tf2."
        ),
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--config-dir", default=str(default_config_dir), help="Directory containing the S10 YAML files.")
    parser.add_argument("--camera-yaml", default="camera_s10u.yaml", help="Camera intrinsic YAML filename or absolute path.")
    parser.add_argument("--livo-yaml", default="s10u_pointcloud2_ros2.yaml", help="FAST-LIVO/S10 YAML filename or absolute path.")
    parser.add_argument("--camera-info-topic", default=DEFAULT_CAMERA_INFO_TOPIC, help="Live sensor_msgs/CameraInfo topic to sample.")
    parser.add_argument("--rgb-topic", default=DEFAULT_RGB_TOPIC, help="Live sensor_msgs/Image topic to sample.")
    parser.add_argument("--tf-parent", default=DEFAULT_TF_PARENT, help="tf2 parent/target frame used by FAST-LIVO startup lookup.")
    parser.add_argument("--tf-child", default=DEFAULT_TF_CHILD, help="tf2 child/source frame used by FAST-LIVO startup lookup.")
    parser.add_argument("--sample-sec", type=nonnegative_float, default=2.0, help="Live topic sampling window. Use 0 for YAML/tf-only quick checks.")
    parser.add_argument("--tf-timeout-sec", type=nonnegative_float, default=1.0, help="Maximum wall time to wait for the tf2 transform.")
    parser.add_argument("--rot-warn-deg", type=nonnegative_float, default=1.0, help="YAML-vs-tf rotation warning threshold in degrees.")
    parser.add_argument("--trans-warn-mm", type=nonnegative_float, default=5.0, help="YAML-vs-tf translation warning threshold in millimetres.")
    parser.add_argument("--json-out", default="", help="Optional path for a machine-readable JSON report.")
    return parser


# ---------------------------------------------------------------------------
# YAML loading: prefer PyYAML, fall back to a small parser sufficient for the
# S10 ROS-parameter YAML style used by this repository.
# ---------------------------------------------------------------------------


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


def strip_quotes(value: str) -> str:
    value = value.strip()
    if len(value) >= 2 and value[0] == value[-1] and value[0] in {"'", '"'}:
        return value[1:-1]
    return value


def split_yaml_list_items(inner: str) -> List[str]:
    items: List[str] = []
    current: List[str] = []
    in_single = False
    in_double = False
    escaped = False
    for char in inner:
        if escaped:
            current.append(char)
            escaped = False
            continue
        if char == "\\":
            current.append(char)
            escaped = True
            continue
        if char == "'" and not in_double:
            in_single = not in_single
            current.append(char)
            continue
        if char == '"' and not in_single:
            in_double = not in_double
            current.append(char)
            continue
        if char == "," and not in_single and not in_double:
            item = "".join(current).strip()
            if item:
                items.append(item)
            current = []
        else:
            current.append(char)
    item = "".join(current).strip()
    if item:
        items.append(item)
    return items


def parse_scalar(value: str) -> Any:
    value = strip_inline_comment(value).strip()
    if value == "":
        return ""
    low = value.lower()
    if low in {"true", "false"}:
        return low == "true"
    if low in {"null", "none", "~"}:
        return None
    if value.startswith("[") and value.endswith("]"):
        inner = value[1:-1].strip()
        if not inner:
            return []
        return [parse_scalar(item) for item in split_yaml_list_items(inner)]
    if len(value) >= 2 and value[0] == value[-1] and value[0] in {"'", '"'}:
        return value[1:-1]
    try:
        if re.fullmatch(r"[-+]?0[xX][0-9a-fA-F]+", value):
            return int(value, 16)
        if re.fullmatch(r"[-+]?\d+", value):
            return int(value)
        # Accept normal/scientific floating-point values, including .5 and 1.
        if re.fullmatch(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?", value):
            return float(value)
    except ValueError:
        pass
    return strip_quotes(value)


def bracket_delta(text: str) -> int:
    in_single = False
    in_double = False
    escaped = False
    delta = 0
    for char in text:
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
        if in_single or in_double:
            continue
        if char == "[":
            delta += 1
        elif char == "]":
            delta -= 1
    return delta


def parse_yaml_light(path: Path) -> Dict[str, Any]:
    """Parse the subset of YAML used by ROS parameter files in this repo.

    The fallback supports indentation-based dictionaries and inline lists, including
    multi-line flow lists such as Rcl/extrinsic_R. It intentionally does not try to
    implement the full YAML spec; it exists only so missing PyYAML does not crash the
    checker.
    """

    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    root: Dict[str, Any] = {}
    # Stack entries are (indent, dictionary). The synthetic root has indent -1.
    stack: List[Tuple[int, Dict[str, Any]]] = [(-1, root)]
    index = 0
    key_pattern = re.compile(r"^(?P<indent>\s*)(?P<key>[^:#][^:]*?)\s*:\s*(?P<value>.*)$")

    while index < len(lines):
        raw_line = lines[index]
        index += 1
        if not raw_line.strip() or raw_line.lstrip().startswith("#"):
            continue
        match = key_pattern.match(raw_line)
        if not match:
            continue

        indent = len(match.group("indent").replace("\t", "    "))
        key = strip_quotes(match.group("key").strip())
        value_text = strip_inline_comment(match.group("value")).strip()

        balance = bracket_delta(value_text)
        while balance > 0 and index < len(lines):
            continuation = strip_inline_comment(lines[index]).strip()
            index += 1
            if continuation:
                value_text += " " + continuation
                balance += bracket_delta(continuation)

        while len(stack) > 1 and indent <= stack[-1][0]:
            stack.pop()
        parent = stack[-1][1]

        if value_text == "":
            new_dict: Dict[str, Any] = {}
            parent[key] = new_dict
            stack.append((indent, new_dict))
        else:
            parent[key] = parse_scalar(value_text)

    return root


def deep_merge_dict(dst: Dict[str, Any], src: Dict[str, Any]) -> Dict[str, Any]:
    for key, value in src.items():
        if isinstance(value, dict) and isinstance(dst.get(key), dict):
            deep_merge_dict(dst[key], value)  # type: ignore[index]
        else:
            dst[key] = value
    return dst


def collect_ros_parameter_dicts(value: Any) -> List[Dict[str, Any]]:
    found: List[Dict[str, Any]] = []
    if isinstance(value, dict):
        ros_params = value.get("ros__parameters")
        if isinstance(ros_params, dict):
            found.append(ros_params)
        for child_value in value.values():
            found.extend(collect_ros_parameter_dicts(child_value))
    return found


def extract_ros_parameters(loaded: Any) -> Dict[str, Any]:
    if not isinstance(loaded, dict):
        return {}
    param_dicts = collect_ros_parameter_dicts(loaded)
    if not param_dicts:
        # Some calibration files may already be flat key/value YAML.
        return loaded
    merged: Dict[str, Any] = {}
    for params in param_dicts:
        deep_merge_dict(merged, params)
    return merged


def load_yaml_file(path: Path, results: CheckResults) -> Tuple[Optional[Dict[str, Any]], Dict[str, Any]]:
    metric: Dict[str, Any] = {"path": str(path), "exists": path.exists(), "parser": None}
    if not path.exists():
        metric["error"] = "file not found"
        results.fail("YAML files", f"Required YAML file not found: {path}")
        return None, metric
    if not path.is_file():
        metric["error"] = "not a regular file"
        results.fail("YAML files", f"YAML path is not a regular file: {path}")
        return None, metric

    try:
        try:
            import yaml  # type: ignore

            loaded = yaml.safe_load(path.read_text(encoding="utf-8", errors="replace"))
            metric["parser"] = "PyYAML"
            params = extract_ros_parameters(loaded)
            results.pass_("YAML files", f"Loaded {path.name} with PyYAML.")
            return params, metric
        except ImportError as exc:
            metric["pyyaml_unavailable"] = str(exc)
            loaded = parse_yaml_light(path)
            metric["parser"] = "lightweight"
            params = extract_ros_parameters(loaded)
            results.warn("YAML files", f"PyYAML is unavailable; loaded {path.name} with lightweight fallback parser.")
            return params, metric
    except Exception as exc:
        metric["error"] = f"{type(exc).__name__}: {exc}"
        results.fail("YAML files", f"Failed to parse required YAML file {path}: {type(exc).__name__}: {exc}")
        return None, metric


def resolve_yaml_path(config_dir: str, yaml_arg: str) -> Path:
    path = Path(yaml_arg).expanduser()
    if path.is_absolute():
        return path.resolve()
    base = Path(config_dir).expanduser()
    if not base.is_absolute():
        base = Path.cwd() / base
    return (base / path).resolve()


def get_path(data: Optional[Dict[str, Any]], dotted_path: str) -> Any:
    if data is None:
        return None
    current: Any = data
    for part in dotted_path.split("."):
        if not isinstance(current, dict) or part not in current:
            return None
        current = current[part]
    return current


def has_path(data: Optional[Dict[str, Any]], dotted_path: str) -> bool:
    if data is None:
        return False
    current: Any = data
    for part in dotted_path.split("."):
        if not isinstance(current, dict) or part not in current:
            return False
        current = current[part]
    return True


def to_float(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(parsed):
        return None
    return parsed


def to_int(value: Any) -> Optional[int]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        parsed = int(value)
    except (TypeError, ValueError):
        return None
    return parsed


def to_bool(value: Any) -> Optional[bool]:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        low = value.strip().lower()
        if low in {"true", "1", "yes", "on"}:
            return True
        if low in {"false", "0", "no", "off"}:
            return False
    if isinstance(value, (int, float)) and value in (0, 1):
        return bool(value)
    return None


def to_float_list(value: Any, expected_len: Optional[int] = None) -> Optional[List[float]]:
    if not isinstance(value, (list, tuple)):
        return None
    parsed: List[float] = []
    for item in value:
        number = to_float(item)
        if number is None:
            return None
        parsed.append(number)
    if expected_len is not None and len(parsed) != expected_len:
        return None
    return parsed


def fmt_float(value: Optional[float], digits: int = 9) -> str:
    if value is None:
        return "missing"
    return f"{value:.{digits}g}"


def fmt_list(values: Optional[Sequence[float]], digits: int = 9) -> str:
    if values is None:
        return "missing"
    return "[" + ", ".join(f"{float(value):.{digits}g}" for value in values) + "]"


# ---------------------------------------------------------------------------
# Numeric transform helpers.
# ---------------------------------------------------------------------------


def matrix_from_row_major(values: Sequence[float]) -> List[List[float]]:
    return [list(values[0:3]), list(values[3:6]), list(values[6:9])]


def mat_transpose(matrix: Sequence[Sequence[float]]) -> List[List[float]]:
    return [[float(matrix[row][col]) for row in range(3)] for col in range(3)]


def mat_mul(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> List[List[float]]:
    return [[sum(float(a[row][k]) * float(b[k][col]) for k in range(3)) for col in range(3)] for row in range(3)]


def mat_vec_mul(matrix: Sequence[Sequence[float]], vector: Sequence[float]) -> List[float]:
    return [sum(float(matrix[row][col]) * float(vector[col]) for col in range(3)) for row in range(3)]


def vec_sub(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [float(a[index]) - float(b[index]) for index in range(len(a))]


def vec_norm(vector: Sequence[float]) -> float:
    return math.sqrt(sum(float(value) * float(value) for value in vector))


def mat_det_3(matrix: Sequence[Sequence[float]]) -> float:
    a = matrix
    return (
        float(a[0][0]) * (float(a[1][1]) * float(a[2][2]) - float(a[1][2]) * float(a[2][1]))
        - float(a[0][1]) * (float(a[1][0]) * float(a[2][2]) - float(a[1][2]) * float(a[2][0]))
        + float(a[0][2]) * (float(a[1][0]) * float(a[2][1]) - float(a[1][1]) * float(a[2][0]))
    )


def frobenius_norm(matrix: Sequence[Sequence[float]]) -> float:
    return math.sqrt(sum(float(matrix[row][col]) ** 2 for row in range(3) for col in range(3)))


def identity_matrix() -> List[List[float]]:
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def mat_sub(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> List[List[float]]:
    return [[float(a[row][col]) - float(b[row][col]) for col in range(3)] for row in range(3)]


def rotation_quality(matrix: Sequence[Sequence[float]]) -> Dict[str, float]:
    rt_r = mat_mul(mat_transpose(matrix), matrix)
    return {"det": mat_det_3(matrix), "orthonormal_error": frobenius_norm(mat_sub(rt_r, identity_matrix()))}


def rotation_angle_deg(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> float:
    delta = mat_mul(mat_transpose(a), b)
    trace = float(delta[0][0]) + float(delta[1][1]) + float(delta[2][2])
    cos_angle = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
    return math.degrees(math.acos(cos_angle))


def quat_xyzw_to_matrix(x: float, y: float, z: float, w: float) -> Optional[List[List[float]]]:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm <= EPS:
        return None
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z
    return [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]


def inverse_transform(rotation: Sequence[Sequence[float]], translation: Sequence[float]) -> Tuple[List[List[float]], List[float]]:
    inv_r = mat_transpose(rotation)
    inv_t = [-value for value in mat_vec_mul(inv_r, translation)]
    return inv_r, inv_t


def matrix_lines(matrix: Sequence[Sequence[float]]) -> str:
    return "[" + "; ".join("[" + ", ".join(f"{float(value):.9f}" for value in row) + "]" for row in matrix) + "]"


# ---------------------------------------------------------------------------
# YAML semantic checks.
# ---------------------------------------------------------------------------


def evaluate_camera_yaml(results: CheckResults, data: Optional[Dict[str, Any]], path: Path) -> Dict[str, Any]:
    metric: Dict[str, Any] = {"path": str(path), "available": data is not None, "values": {}}
    if data is None:
        return metric

    missing_required = [key for key in CAMERA_REQUIRED_KEYS if key not in data]
    missing_dimensions = [key for key in CAMERA_DIMENSION_KEYS if key not in data]
    if missing_required:
        results.fail("camera_s10u.yaml", f"Missing required camera intrinsic key(s): {missing_required}")
    else:
        results.pass_("camera_s10u.yaml", "All required intrinsic keys are present (cam_model, scale, fx/fy/cx/cy, d0..d4).")
    if missing_dimensions:
        results.warn("camera_s10u.yaml", f"Missing optional image dimension key(s): {missing_dimensions}; live image-size comparison will be weaker, but this is not a FAIL.")
    else:
        results.pass_("camera_s10u.yaml", "cam_width/cam_height are present, so live image sizes can be compared.")

    values: Dict[str, Any] = {}
    for key in CAMERA_KEYS:
        if key in data:
            values[key] = data[key]
    metric["values"] = values

    cam_model = str(data.get("cam_model", "")) if "cam_model" in data else None
    scale = to_float(data.get("scale"))
    width = to_int(data.get("cam_width")) if "cam_width" in data else None
    height = to_int(data.get("cam_height")) if "cam_height" in data else None
    fx = to_float(data.get("cam_fx"))
    fy = to_float(data.get("cam_fy"))
    cx = to_float(data.get("cam_cx"))
    cy = to_float(data.get("cam_cy"))
    d = [to_float(data.get(f"cam_d{index}")) for index in range(5)]

    numeric_errors: List[str] = []
    for name, value in [("scale", scale), ("cam_fx", fx), ("cam_fy", fy), ("cam_cx", cx), ("cam_cy", cy)]:
        if name in data and value is None:
            numeric_errors.append(name)
    for index, value in enumerate(d):
        if f"cam_d{index}" in data and value is None:
            numeric_errors.append(f"cam_d{index}")
    if "cam_width" in data and width is None:
        numeric_errors.append("cam_width")
    if "cam_height" in data and height is None:
        numeric_errors.append("cam_height")
    if numeric_errors:
        results.fail("camera_s10u.yaml", f"Camera YAML key(s) have non-numeric or invalid values: {numeric_errors}")

    if scale is not None and scale <= 0.0:
        results.warn("camera_s10u.yaml", f"scale={scale:g} is non-positive; FAST-LIVO image scaling should normally be > 0.")
    if fx is not None and fy is not None and (fx <= 0.0 or fy <= 0.0):
        results.fail("camera_s10u.yaml", f"Invalid focal length(s): fx={fx}, fy={fy}; projection cannot be valid with non-positive focal length.")

    d_float = [value for value in d if value is not None]
    metric.update(
        {
            "cam_model": cam_model,
            "cam_width": width,
            "cam_height": height,
            "scale": scale,
            "intrinsics": {"fx": fx, "fy": fy, "cx": cx, "cy": cy},
            "distortion": d_float,
        }
    )
    results.pass_(
        "camera_s10u.yaml",
        "Reported camera YAML: "
        f"cam_model={cam_model!r}, size={width if width is not None else 'missing'}x{height if height is not None else 'missing'}, "
        f"scale={fmt_float(scale)}, fx/fy/cx/cy=({fmt_float(fx)}, {fmt_float(fy)}, {fmt_float(cx)}, {fmt_float(cy)}), "
        f"D={fmt_list(d_float) if len(d_float) == 5 else d_float}.",
    )
    return metric


def evaluate_livo_yaml(results: CheckResults, data: Optional[Dict[str, Any]], path: Path) -> Dict[str, Any]:
    metric: Dict[str, Any] = {"path": str(path), "available": data is not None, "values": {}}
    if data is None:
        return metric

    missing = [dotted for dotted in LIVO_REQUIRED_PATHS if not has_path(data, dotted)]
    if missing:
        results.fail("s10u_pointcloud2_ros2.yaml", f"Missing required FAST-LIVO calibration/time key(s): {missing}")
    else:
        results.pass_("s10u_pointcloud2_ros2.yaml", "All required extrinsic/time keys are present.")

    use_tf_raw = get_path(data, "extrin_calib.use_tf_camera_extrinsic")
    use_tf = to_bool(use_tf_raw)
    parent = get_path(data, "extrin_calib.camera_tf_parent")
    child = get_path(data, "extrin_calib.camera_tf_child")
    rcl = to_float_list(get_path(data, "extrin_calib.Rcl"), expected_len=9)
    pcl = to_float_list(get_path(data, "extrin_calib.Pcl"), expected_len=3)
    extrinsic_t = to_float_list(get_path(data, "extrin_calib.extrinsic_T"), expected_len=3)
    extrinsic_r = to_float_list(get_path(data, "extrin_calib.extrinsic_R"), expected_len=9)
    img_time_offset = to_float(get_path(data, "time_offset.img_time_offset"))

    malformed: List[str] = []
    if has_path(data, "extrin_calib.use_tf_camera_extrinsic") and use_tf is None:
        malformed.append("extrin_calib.use_tf_camera_extrinsic(bool)")
    if has_path(data, "extrin_calib.Rcl") and rcl is None:
        malformed.append("extrin_calib.Rcl(9 floats)")
    if has_path(data, "extrin_calib.Pcl") and pcl is None:
        malformed.append("extrin_calib.Pcl(3 floats)")
    if has_path(data, "extrin_calib.extrinsic_T") and extrinsic_t is None:
        malformed.append("extrin_calib.extrinsic_T(3 floats)")
    if has_path(data, "extrin_calib.extrinsic_R") and extrinsic_r is None:
        malformed.append("extrin_calib.extrinsic_R(9 floats)")
    if has_path(data, "time_offset.img_time_offset") and img_time_offset is None:
        malformed.append("time_offset.img_time_offset(float seconds)")
    if malformed:
        results.fail("s10u_pointcloud2_ros2.yaml", f"Malformed FAST-LIVO YAML value(s): {malformed}")

    if use_tf is False:
        results.pass_(
            "Engineering meaning",
            "extrin_calib.use_tf_camera_extrinsic=false: current default FAST-LIVO startup uses fixed YAML Rcl/Pcl for VIO, not live tf2. Live tf is only a consistency reference for this checker.",
        )
    elif use_tf is True:
        results.warn(
            "Engineering meaning",
            "extrin_calib.use_tf_camera_extrinsic=true: FAST-LIVO will try to read tf2 once at startup and latch that transform; YAML Rcl/Pcl are fallback if lookup fails.",
        )
    elif has_path(data, "extrin_calib.use_tf_camera_extrinsic"):
        results.fail("Engineering meaning", f"Cannot interpret use_tf_camera_extrinsic={use_tf_raw!r}; FAST-LIVO source of camera extrinsic is ambiguous.")

    rcl_quality: Optional[Dict[str, float]] = None
    if rcl is not None:
        rcl_matrix = matrix_from_row_major(rcl)
        rcl_quality = rotation_quality(rcl_matrix)
        if abs(rcl_quality["det"] - 1.0) > 1.0e-2 or rcl_quality["orthonormal_error"] > 1.0e-2:
            results.warn(
                "s10u_pointcloud2_ros2.yaml",
                f"Rcl does not look like a clean rotation: det={rcl_quality['det']:.9f}, orthonormal_error={rcl_quality['orthonormal_error']:.3e}.",
            )
        else:
            results.pass_(
                "s10u_pointcloud2_ros2.yaml",
                f"Rcl rotation sanity looks good: det={rcl_quality['det']:.9f}, orthonormal_error={rcl_quality['orthonormal_error']:.3e}.",
            )
    extrinsic_r_quality: Optional[Dict[str, float]] = None
    if extrinsic_r is not None:
        extrinsic_r_matrix = matrix_from_row_major(extrinsic_r)
        extrinsic_r_quality = rotation_quality(extrinsic_r_matrix)
        if abs(extrinsic_r_quality["det"] - 1.0) > 1.0e-2 or extrinsic_r_quality["orthonormal_error"] > 1.0e-2:
            results.warn(
                "s10u_pointcloud2_ros2.yaml",
                f"extrinsic_R (LiDAR->IMU) does not look like a clean rotation: det={extrinsic_r_quality['det']:.9f}, orthonormal_error={extrinsic_r_quality['orthonormal_error']:.3e}.",
            )
        else:
            results.pass_(
                "s10u_pointcloud2_ros2.yaml",
                f"extrinsic_R (LiDAR->IMU) sanity looks good: det={extrinsic_r_quality['det']:.9f}, orthonormal_error={extrinsic_r_quality['orthonormal_error']:.3e}.",
            )

    metric.update(
        {
            "use_tf_camera_extrinsic": use_tf,
            "camera_tf_parent": str(parent) if parent is not None else None,
            "camera_tf_child": str(child) if child is not None else None,
            "Rcl": rcl,
            "Pcl": pcl,
            "extrinsic_T": extrinsic_t,
            "extrinsic_R": extrinsic_r,
            "img_time_offset": img_time_offset,
            "Rcl_quality": rcl_quality,
            "extrinsic_R_quality": extrinsic_r_quality,
        }
    )
    results.pass_(
        "s10u_pointcloud2_ros2.yaml",
        "Reported FAST-LIVO YAML: "
        f"use_tf_camera_extrinsic={use_tf}, camera_tf={parent!r}->{child!r}, "
        f"Pcl={fmt_list(pcl)}, "
        f"Rcl={fmt_list(rcl)}, "
        f"extrinsic_T={fmt_list(extrinsic_t)}, "
        f"extrinsic_R={fmt_list(extrinsic_r)}, "
        f"img_time_offset={fmt_float(img_time_offset)} s.",
    )
    return metric


# ---------------------------------------------------------------------------
# ROS 2 live sampling and tf2 lookup.
# ---------------------------------------------------------------------------


def import_ros_modules(results: CheckResults) -> Optional[Dict[str, Any]]:
    """Import ROS modules after argparse so --help works without ROS sourced."""

    modules: Dict[str, Any] = {}
    try:
        import rclpy  # type: ignore
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # type: ignore
        from rclpy.time import Time  # type: ignore
        from sensor_msgs.msg import CameraInfo, Image  # type: ignore
    except ImportError as exc:
        results.warn(
            "ROS 2 Python modules",
            f"ROS 2 Python import failed ({exc}); live CameraInfo/RGB/tf2 checks are skipped. YAML checks still ran.",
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


def make_sensor_qos(modules: Dict[str, Any], depth: int = 10) -> Any:
    return modules["QoSProfile"](
        history=modules["HistoryPolicy"].KEEP_LAST,
        depth=depth,
        reliability=modules["ReliabilityPolicy"].BEST_EFFORT,
        durability=modules["DurabilityPolicy"].VOLATILE,
    )


def spin_graph_discovery(rclpy: Any, node: Any, timeout_sec: float = 0.25) -> Dict[str, List[str]]:
    deadline = time.monotonic() + max(0.0, timeout_sec)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
    topics: Dict[str, List[str]] = {}
    for name, types in node.get_topic_names_and_types():
        topics[name] = sorted(types)
    return topics


def format_types(types: Sequence[str]) -> str:
    return ", ".join(types) if types else "(no type information)"


def topic_has_type(topics: Dict[str, List[str]], topic: str, expected_type: str) -> Tuple[bool, bool, List[str]]:
    actual_types = topics.get(topic, [])
    if not actual_types:
        return False, False, []
    return True, expected_type in actual_types, actual_types


def evaluate_camera_info_msg(results: CheckResults, msg: Any) -> Dict[str, Any]:
    width = int(getattr(msg, "width", 0))
    height = int(getattr(msg, "height", 0))
    model = str(getattr(msg, "distortion_model", ""))
    k = [float(value) for value in getattr(msg, "k", [])]
    d = [float(value) for value in getattr(msg, "d", [])]
    metric = {"width": width, "height": height, "distortion_model": model, "K": k, "D": d}
    results.pass_("Live CameraInfo", f"Received CameraInfo: resolution={width}x{height}, distortion_model={model!r}, K={fmt_list(k)}, D={fmt_list(d)}.")
    return metric


def evaluate_rgb_msg(results: CheckResults, msg: Any) -> Dict[str, Any]:
    width = int(getattr(msg, "width", 0))
    height = int(getattr(msg, "height", 0))
    encoding = str(getattr(msg, "encoding", ""))
    step = int(getattr(msg, "step", 0))
    metric = {"width": width, "height": height, "encoding": encoding, "step": step}
    results.pass_("Live RGB", f"Received first RGB frame: resolution={width}x{height}, encoding={encoding!r}, step={step}.")
    return metric


def sample_live_topics(results: CheckResults, modules: Dict[str, Any], node: Any, args: argparse.Namespace) -> Dict[str, Any]:
    rclpy = modules["rclpy"]
    topics = spin_graph_discovery(rclpy, node)
    metric: Dict[str, Any] = {"topics_seen": topics, "camera_info": None, "rgb": None, "monitors": {}}
    if topics:
        results.pass_("ROS graph", f"Discovered {len(topics)} topic(s) before sampling.")
    else:
        results.warn("ROS graph", "No ROS topics were discovered. Live CameraInfo/RGB checks will WARN, not FAIL.")

    specs = [
        ("camera_info", "CameraInfo", args.camera_info_topic, "sensor_msgs/msg/CameraInfo", modules["CameraInfo"], "Live CameraInfo"),
        ("rgb", "RGB Image", args.rgb_topic, "sensor_msgs/msg/Image", modules["Image"], "Live RGB"),
    ]
    qos = make_sensor_qos(modules)
    subscriptions: List[Any] = []
    monitors: Dict[str, TopicMonitor] = {}
    for key, label, topic, expected_type, msg_type, section in specs:
        exists, type_ok, actual_types = topic_has_type(topics, topic, expected_type)
        if not exists:
            results.warn(section, f"Topic is not present in the ROS graph: {topic}; live {label} metadata unavailable.")
            metric["monitors"][key] = {"topic": topic, "subscribed": False, "reason": "topic missing"}
            continue
        if not type_ok:
            results.warn(section, f"Topic {topic} exists but expected {expected_type}; actual types: {format_types(actual_types)}. Skipping subscription.")
            metric["monitors"][key] = {"topic": topic, "subscribed": False, "reason": "type mismatch", "actual_types": actual_types}
            continue
        results.pass_(section, f"Topic exists with expected type: {topic} [{expected_type}].")
        monitor = TopicMonitor(label=label, topic=topic)
        monitors[key] = monitor
        subscriptions.append(node.create_subscription(msg_type, topic, monitor.callback, qos))
        metric["monitors"][key] = {"topic": topic, "subscribed": True, "actual_types": actual_types}

    _ = subscriptions  # Keep subscription handles alive.
    if monitors and args.sample_sec > 0.0:
        deadline = time.monotonic() + args.sample_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
        rclpy.spin_once(node, timeout_sec=0.0)
    elif monitors:
        # sample-sec=0 is an explicit quick mode. Do one non-blocking spin so latched
        # CameraInfo has a chance, but do not wait.
        rclpy.spin_once(node, timeout_sec=0.0)

    for key, monitor in monitors.items():
        mon_metric = metric["monitors"].setdefault(key, {})
        mon_metric.update(
            {
                "count": monitor.count,
                "arrival_hz": monitor.frequency_hz(args.sample_sec),
                "callback_errors": monitor.callback_errors,
            }
        )
        section = "Live CameraInfo" if key == "camera_info" else "Live RGB"
        if monitor.callback_errors:
            results.warn(section, f"{monitor.label} callback saw error(s): {monitor.callback_errors[:3]}")
        if monitor.first_msg is None:
            results.warn(section, f"Topic exists but no {monitor.label} message was received during sample_sec={args.sample_sec:.3f}: {monitor.topic}")
            continue
        results.pass_(section, f"{monitor.label} received {monitor.count} message(s) during sample_sec={args.sample_sec:.3f}.")
        if key == "camera_info":
            metric["camera_info"] = evaluate_camera_info_msg(results, monitor.first_msg)
        elif key == "rgb":
            metric["rgb"] = evaluate_rgb_msg(results, monitor.first_msg)

    return metric


def query_tf_transform(results: CheckResults, modules: Dict[str, Any], node: Any, args: argparse.Namespace) -> Dict[str, Any]:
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
            # Match FAST-LIVO's startup path: target/parent first, source/child second.
            transform = buffer.lookup_transform(args.tf_parent, args.tf_child, modules["Time"]())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            r_matrix = quat_xyzw_to_matrix(float(rotation.x), float(rotation.y), float(rotation.z), float(rotation.w))
            if r_matrix is None:
                results.warn("tf2", f"Transform {args.tf_parent} -> {args.tf_child} has an invalid zero-norm quaternion.")
                return {"available": False, "skipped": False, "reason": "invalid quaternion"}
            t = [float(translation.x), float(translation.y), float(translation.z)]
            q = [float(rotation.x), float(rotation.y), float(rotation.z), float(rotation.w)]
            metric = {
                "available": True,
                "parent": args.tf_parent,
                "child": args.tf_child,
                "translation": t,
                "quaternion_xyzw": q,
                "rotation_matrix": r_matrix,
            }
            results.pass_(
                "tf2",
                f"Found transform {args.tf_parent} -> {args.tf_child} using lookup_transform(target=parent, source=child): "
                f"t={fmt_list(t)}, q_xyzw={fmt_list(q)}, R={matrix_lines(r_matrix)}.",
            )
            return metric
        except transform_exception as exc:  # type: ignore[misc]
            last_error = str(exc)
        except Exception as exc:
            last_error = f"{type(exc).__name__}: {exc}"
        now = time.monotonic()
        if now >= deadline:
            break
        rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - now)))

    results.warn(
        "tf2",
        f"Transform {args.tf_parent} -> {args.tf_child} was not available within tf_timeout_sec={args.tf_timeout_sec:.3f}: {last_error}",
    )
    return {
        "available": False,
        "skipped": False,
        "parent": args.tf_parent,
        "child": args.tf_child,
        "timeout_sec": args.tf_timeout_sec,
        "last_error": last_error,
    }


# ---------------------------------------------------------------------------
# Cross-checks.
# ---------------------------------------------------------------------------


def compare_yaml_to_tf(results: CheckResults, livo_metric: Dict[str, Any], tf_metric: Dict[str, Any], args: argparse.Namespace) -> Dict[str, Any]:
    metric: Dict[str, Any] = {"compared": False}
    rcl = livo_metric.get("Rcl")
    pcl = livo_metric.get("Pcl")
    if not rcl or not pcl:
        results.warn("YAML Rcl/Pcl vs live TF", "Cannot compare YAML Rcl/Pcl to live tf2 because YAML Rcl/Pcl are missing or malformed.")
        metric["reason"] = "yaml missing"
        return metric
    if not tf_metric.get("available"):
        results.warn("YAML Rcl/Pcl vs live TF", "Cannot compare YAML Rcl/Pcl to live tf2 because the transform was not available.")
        metric["reason"] = "tf unavailable"
        return metric

    yaml_r = matrix_from_row_major(rcl)
    yaml_t = [float(value) for value in pcl]
    tf_r = tf_metric["rotation_matrix"]
    tf_t = tf_metric["translation"]
    inv_tf_r, inv_tf_t = inverse_transform(tf_r, tf_t)

    direct_rot_deg = rotation_angle_deg(yaml_r, tf_r)
    direct_trans_mm = vec_norm(vec_sub(yaml_t, tf_t)) * 1000.0
    inverse_rot_deg = rotation_angle_deg(yaml_r, inv_tf_r)
    inverse_trans_mm = vec_norm(vec_sub(yaml_t, inv_tf_t)) * 1000.0
    direct_score = direct_rot_deg / max(args.rot_warn_deg, 1.0e-9) + direct_trans_mm / max(args.trans_warn_mm, 1.0e-9)
    inverse_score = inverse_rot_deg / max(args.rot_warn_deg, 1.0e-9) + inverse_trans_mm / max(args.trans_warn_mm, 1.0e-9)
    metric.update(
        {
            "compared": True,
            "direct": {"rotation_angle_deg": direct_rot_deg, "translation_norm_mm": direct_trans_mm, "score": direct_score},
            "inverse": {"rotation_angle_deg": inverse_rot_deg, "translation_norm_mm": inverse_trans_mm, "score": inverse_score},
            "thresholds": {"rotation_deg": args.rot_warn_deg, "translation_mm": args.trans_warn_mm},
        }
    )

    direct_ok = direct_rot_deg <= args.rot_warn_deg and direct_trans_mm <= args.trans_warn_mm
    if direct_ok:
        results.pass_(
            "YAML Rcl/Pcl vs live TF",
            f"YAML Rcl/Pcl agrees with live tf2 within thresholds: rotation_diff={direct_rot_deg:.6f} deg <= {args.rot_warn_deg:.3f}, "
            f"translation_diff={direct_trans_mm:.3f} mm <= {args.trans_warn_mm:.3f}.",
        )
    else:
        results.warn(
            "YAML Rcl/Pcl vs live TF",
            f"YAML Rcl/Pcl differs from live tf2: rotation_diff={direct_rot_deg:.6f} deg (threshold {args.rot_warn_deg:.3f}), "
            f"translation_diff={direct_trans_mm:.3f} mm (threshold {args.trans_warn_mm:.3f}). If use_tf_camera_extrinsic=false, FAST-LIVO will still use YAML, so this mismatch can corrupt visual projection.",
        )

    inverse_better_by_rotation = inverse_rot_deg + 1.0e-6 < direct_rot_deg
    inverse_better_by_translation = inverse_trans_mm + 1.0e-3 < direct_trans_mm
    inverse_within_threshold = inverse_rot_deg <= args.rot_warn_deg and inverse_trans_mm <= args.trans_warn_mm
    direct_clearly_bad = direct_rot_deg > args.rot_warn_deg or direct_trans_mm > args.trans_warn_mm
    # Direction-risk criterion: inverse is within normal tolerance while direct is not, or
    # inverse has a much smaller normalized combined score. This catches the common case
    # where SDK/hand-calibration output was copied in the opposite direction.
    if (inverse_within_threshold and direct_clearly_bad) or (inverse_score + 0.25 < direct_score and inverse_better_by_rotation and inverse_better_by_translation):
        results.fail(
            "Direction reversed risk",
            f"YAML Rcl/Pcl is closer to inverse(live TF) than to live TF: direct=({direct_rot_deg:.6f} deg, {direct_trans_mm:.3f} mm), "
            f"inverse=({inverse_rot_deg:.6f} deg, {inverse_trans_mm:.3f} mm). This strongly suggests the LiDAR/ToF<->RGB extrinsic direction may be reversed.",
        )
    else:
        results.pass_(
            "Direction reversed risk",
            f"No inverse-direction signature detected: direct=({direct_rot_deg:.6f} deg, {direct_trans_mm:.3f} mm), "
            f"inverse=({inverse_rot_deg:.6f} deg, {inverse_trans_mm:.3f} mm).",
        )

    return metric


def intrinsic_threshold(yaml_value: float) -> float:
    return max(2.0, 0.01 * abs(yaml_value))


def compare_camera_info_to_yaml(results: CheckResults, camera_metric: Dict[str, Any], live_metric: Dict[str, Any]) -> Dict[str, Any]:
    metric: Dict[str, Any] = {"compared": False}
    camera_info = live_metric.get("camera_info") if live_metric else None
    if not camera_metric.get("available"):
        results.warn("CameraInfo vs YAML intrinsics", "Cannot compare live CameraInfo to YAML because camera YAML was unavailable.")
        metric["reason"] = "camera yaml unavailable"
        return metric
    if not camera_info:
        results.warn("CameraInfo vs YAML intrinsics", "Cannot compare live CameraInfo to YAML because no CameraInfo message was received.")
        metric["reason"] = "camera info unavailable"
        return metric

    yaml_intr = camera_metric.get("intrinsics", {})
    k = camera_info.get("K", [])
    if len(k) < 9:
        results.warn("CameraInfo vs YAML intrinsics", f"CameraInfo K has length {len(k)}, expected 9; intrinsic comparison skipped.")
        metric["reason"] = "bad K length"
        return metric
    live_intr = {"fx": float(k[0]), "fy": float(k[4]), "cx": float(k[2]), "cy": float(k[5])}
    diffs: Dict[str, Dict[str, float]] = {}
    warnings: List[str] = []
    for name in ("fx", "fy", "cx", "cy"):
        yaml_value = yaml_intr.get(name)
        if yaml_value is None:
            warnings.append(f"{name}: YAML missing")
            continue
        diff = abs(float(live_intr[name]) - float(yaml_value))
        threshold = intrinsic_threshold(float(yaml_value))
        diffs[name] = {"yaml": float(yaml_value), "live": live_intr[name], "abs_diff_px": diff, "threshold_px": threshold}
        if diff > threshold:
            warnings.append(f"{name}: yaml={float(yaml_value):.6f}, live={live_intr[name]:.6f}, diff={diff:.3f}px > {threshold:.3f}px")

    yaml_d = camera_metric.get("distortion", [])
    live_d = [float(value) for value in camera_info.get("D", [])]
    d_metric: Dict[str, Any] = {"yaml": yaml_d, "live": live_d, "value_diffs": []}
    d_warnings: List[str] = []
    if len(yaml_d) != len(live_d):
        extra_live = live_d[len(yaml_d) :] if len(live_d) > len(yaml_d) else []
        extra_yaml = yaml_d[len(live_d) :] if len(yaml_d) > len(live_d) else []
        extras_significant = any(abs(value) > 1.0e-4 for value in extra_live + extra_yaml)
        if extras_significant or not yaml_d or not live_d:
            d_warnings.append(f"D length differs: YAML has {len(yaml_d)}, CameraInfo has {len(live_d)}")
    for index in range(min(len(yaml_d), len(live_d))):
        yaml_value = float(yaml_d[index])
        live_value = float(live_d[index])
        diff = abs(yaml_value - live_value)
        threshold = max(1.0e-4, 0.01 * abs(yaml_value))
        d_metric["value_diffs"].append({"index": index, "yaml": yaml_value, "live": live_value, "abs_diff": diff, "threshold": threshold})
        if diff > threshold:
            d_warnings.append(f"D[{index}]: yaml={yaml_value:.9g}, live={live_value:.9g}, diff={diff:.3g} > {threshold:.3g}")

    metric.update({"compared": True, "intrinsics": diffs, "distortion": d_metric})
    if warnings or d_warnings:
        details = warnings + d_warnings
        results.warn(
            "CameraInfo vs YAML intrinsics",
            "Live CameraInfo differs from camera_s10u.yaml: " + "; ".join(details) + ". This can make projected LiDAR/visual features land in the wrong pixels.",
        )
    else:
        results.pass_(
            "CameraInfo vs YAML intrinsics",
            "Live CameraInfo K/D agrees with YAML within thresholds (fx/fy/cx/cy threshold=max(1%,2px); D threshold=max(1%,1e-4), zero extra coefficients tolerated).",
        )
    return metric


def dimension_candidates(width: Optional[int], height: Optional[int], scale: Optional[float]) -> Dict[str, Optional[Tuple[int, int]]]:
    candidates: Dict[str, Optional[Tuple[int, int]]] = {"raw": None, "scaled": None}
    if width is not None and height is not None:
        candidates["raw"] = (int(width), int(height))
        if scale is not None and scale > 0.0:
            candidates["scaled"] = (int(round(width * scale)), int(round(height * scale)))
    return candidates


def compare_one_dimension(
    results: CheckResults,
    label: str,
    live_width: int,
    live_height: int,
    yaml_width: Optional[int],
    yaml_height: Optional[int],
    scale: Optional[float],
) -> Dict[str, Any]:
    metric: Dict[str, Any] = {
        "label": label,
        "live": [live_width, live_height],
        "yaml_raw": [yaml_width, yaml_height] if yaml_width is not None and yaml_height is not None else None,
        "scale": scale,
        "match": None,
    }
    if yaml_width is None or yaml_height is None:
        results.warn("Image dimensions vs YAML", f"Cannot compare {label} size {live_width}x{live_height}: YAML cam_width/cam_height is missing.")
        metric["reason"] = "yaml dimensions missing"
        return metric
    candidates = dimension_candidates(yaml_width, yaml_height, scale)
    raw = candidates["raw"]
    scaled = candidates["scaled"]
    metric["yaml_scaled"] = list(scaled) if scaled else None
    live = (live_width, live_height)
    if raw == live:
        metric["match"] = "raw"
        results.pass_("Image dimensions vs YAML", f"{label} size {live_width}x{live_height} matches YAML raw cam_width/cam_height. FAST-LIVO scale={fmt_float(scale)} is an internal processing scale, not necessarily the ROS image topic size.")
    elif scaled == live:
        metric["match"] = "scaled"
        results.pass_("Image dimensions vs YAML", f"{label} size {live_width}x{live_height} matches YAML raw size multiplied by scale={fmt_float(scale)}. This may be intentional if the driver publishes scaled images; verify FAST-LIVO intrinsics are scaled consistently.")
    else:
        metric["match"] = "none"
        results.warn("Image dimensions vs YAML", f"{label} size {live_width}x{live_height} matches neither YAML raw {yaml_width}x{yaml_height} nor scaled {scaled}. Check whether camera_s10u.yaml corresponds to the actual RGB stream.")
    return metric


def compare_image_dimensions(results: CheckResults, camera_metric: Dict[str, Any], live_metric: Dict[str, Any]) -> Dict[str, Any]:
    metric: Dict[str, Any] = {"checks": []}
    if not camera_metric.get("available"):
        results.warn("Image dimensions vs YAML", "Cannot compare image dimensions because camera YAML was unavailable.")
        metric["reason"] = "camera yaml unavailable"
        return metric
    yaml_width = camera_metric.get("cam_width")
    yaml_height = camera_metric.get("cam_height")
    scale = camera_metric.get("scale")

    camera_info = live_metric.get("camera_info") if live_metric else None
    rgb = live_metric.get("rgb") if live_metric else None
    if camera_info:
        metric["checks"].append(compare_one_dimension(results, "CameraInfo", int(camera_info["width"]), int(camera_info["height"]), yaml_width, yaml_height, scale))
    else:
        results.warn("Image dimensions vs YAML", "No live CameraInfo size was available for comparison.")
    if rgb:
        metric["checks"].append(compare_one_dimension(results, "RGB image", int(rgb["width"]), int(rgb["height"]), yaml_width, yaml_height, scale))
    else:
        results.warn("Image dimensions vs YAML", "No live RGB image size was available for comparison.")
    if camera_info and rgb:
        if int(camera_info["width"]) == int(rgb["width"]) and int(camera_info["height"]) == int(rgb["height"]):
            results.pass_("Image dimensions vs YAML", f"Live CameraInfo and RGB image sizes agree: {rgb['width']}x{rgb['height']}.")
        else:
            results.warn("Image dimensions vs YAML", f"Live CameraInfo size {camera_info['width']}x{camera_info['height']} differs from RGB image size {rgb['width']}x{rgb['height']}.")
    return metric


# ---------------------------------------------------------------------------
# Reporting and orchestration.
# ---------------------------------------------------------------------------


def print_report(results: CheckResults, args: argparse.Namespace, exit_code: int) -> None:
    print("S10 Camera Calibration Consistency Check (read-only)")
    print("=" * 56)
    print(f"config_dir={args.config_dir}")
    print(f"camera_yaml={args.camera_yaml}")
    print(f"livo_yaml={args.livo_yaml}")
    print(f"camera_info_topic={args.camera_info_topic}")
    print(f"rgb_topic={args.rgb_topic}")
    print(f"tf_query={args.tf_parent} -> {args.tf_child} (timeout {args.tf_timeout_sec:.3f}s)")
    print(f"sample_sec={args.sample_sec:.3f}")
    print(f"warn_thresholds: rotation={args.rot_warn_deg:.3f} deg, translation={args.trans_warn_mm:.3f} mm")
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
    print(
        "Engineering note: fast pose-change drift can be caused by wrong LiDAR/ToF->RGB extrinsic direction, "
        "incorrect intrinsics/CameraInfo, or time offset/synchronization errors. This tool checks projection-chain "
        "consistency only; it does not prove time synchronization or modify the SLAM algorithm."
    )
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
        "ok": exit_code == 0,
        "exit_code": exit_code,
        "arguments": {
            "config_dir": args.config_dir,
            "camera_yaml": args.camera_yaml,
            "livo_yaml": args.livo_yaml,
            "camera_info_topic": args.camera_info_topic,
            "rgb_topic": args.rgb_topic,
            "tf_parent": args.tf_parent,
            "tf_child": args.tf_child,
            "sample_sec": args.sample_sec,
            "tf_timeout_sec": args.tf_timeout_sec,
            "rot_warn_deg": args.rot_warn_deg,
            "trans_warn_mm": args.trans_warn_mm,
        },
        "events": results.events,
        "metrics": results.metrics,
    }
    json_path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    print(f"\nJSON report written: {json_path}")


def run_check(args: argparse.Namespace, results: CheckResults) -> int:
    camera_path = resolve_yaml_path(args.config_dir, args.camera_yaml)
    livo_path = resolve_yaml_path(args.config_dir, args.livo_yaml)
    results.metrics["paths"] = {"camera_yaml": str(camera_path), "livo_yaml": str(livo_path)}

    camera_data, camera_file_metric = load_yaml_file(camera_path, results)
    livo_data, livo_file_metric = load_yaml_file(livo_path, results)
    results.metrics["yaml_files"] = {"camera": camera_file_metric, "livo": livo_file_metric}
    camera_metric = evaluate_camera_yaml(results, camera_data, camera_path)
    livo_metric = evaluate_livo_yaml(results, livo_data, livo_path)
    results.metrics["camera_yaml"] = camera_metric
    results.metrics["livo_yaml"] = livo_metric

    live_metric: Dict[str, Any] = {"skipped": True}
    tf_metric: Dict[str, Any] = {"available": False, "skipped": True}
    modules = import_ros_modules(results)
    if modules is not None:
        rclpy = modules["rclpy"]
        node = None
        try:
            rclpy.init(args=None)
            node = rclpy.create_node("s10_check_camera_calibration")
            live_metric = sample_live_topics(results, modules, node, args)
            tf_metric = query_tf_transform(results, modules, node, args)
        except Exception as exc:
            # ROS graph issues should not prevent local YAML checks. They are warnings unless
            # the exception escapes the script-level guard below.
            results.warn("ROS live checks", f"Live ROS checks were skipped after ROS error: {type(exc).__name__}: {exc}")
            live_metric = {"skipped": True, "error": f"{type(exc).__name__}: {exc}"}
            tf_metric = {"available": False, "skipped": True, "error": f"{type(exc).__name__}: {exc}"}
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
    else:
        live_metric = {"skipped": True, "reason": "ROS modules unavailable"}
        tf_metric = {"available": False, "skipped": True, "reason": "ROS modules unavailable"}

    results.metrics["live"] = live_metric
    results.metrics["tf2"] = tf_metric
    results.metrics["comparisons"] = {
        "yaml_vs_tf": compare_yaml_to_tf(results, livo_metric, tf_metric, args),
        "camera_info_vs_yaml": compare_camera_info_to_yaml(results, camera_metric, live_metric),
        "image_dimensions_vs_yaml": compare_image_dimensions(results, camera_metric, live_metric),
    }

    return 1 if results.has_failures() else 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    results = CheckResults()
    try:
        exit_code = run_check(args, results)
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
        if os.environ.get("S10_CAMERA_CALIBRATION_CHECK_DEBUG"):
            traceback.print_exc()
        return 2


if __name__ == "__main__":
    sys.exit(main())
