#!/usr/bin/env python3
"""Validate track JSON files before build.

构建期赛道校验（hps build 在生成 YAML 之前调用，任一错误即终止构建）：

1. 结构校验：优先使用 jsonschema + hps_core/schemas/track.schema.json；
   未安装 jsonschema 时退化为内置的关键结构检查（并提示安装以获得完整校验）。
2. 语义校验（schema 表达不了的规则）：
   - track_name 必须与文件名一致（去掉 .track.json 后缀）
   - 锥桶 name 非空且全局唯一（碰撞检测按名单绑定实体，重名会静默吞事件）
   - 坐标合理性：z < 0 仅告警
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from path_sampler import flatten_path  # noqa: E402  Python 参考采样实现（规格见 track_path_spec.md）

WS_ROOT = Path(__file__).resolve().parents[3]
TRACKS_DIR = WS_ROOT / "src" / "hps" / "hps_description" / "tracks"
SCHEMA_PATH = WS_ROOT / "src" / "hps" / "hps_core" / "schemas" / "track.schema.json"

VALID_COLORS = {"blue", "red", "yellow"}
VALID_SIZES = {"big", "small"}
POSE_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")
SEGMENT_POINT_COUNTS = {"line": (2, 2), "arc": (3, 3), "bezier": (2, None)}
# path 总弧长低于该值且锥桶较多时，视为占位 stub（中线缺失的显式状态）
STUB_PATH_LENGTH_M = 10.0


def load_schema_validator():
    """尝试构建 jsonschema 校验器；库缺失时返回 None。"""
    try:
        import jsonschema
    except ImportError:
        return None

    with open(SCHEMA_PATH, "r", encoding="utf-8") as f:
        schema = json.load(f)
    return jsonschema.Draft202012Validator(schema)


def builtin_structural_check(data: dict, errors: list[str]) -> None:
    """jsonschema 缺失时的内置结构检查（覆盖 schema 的关键约束）。"""
    for key in ("track_name", "start_pose", "cones"):
        if key not in data:
            errors.append(f"missing required key: {key}")
    if errors:
        return

    if not isinstance(data["cones"], list) or not data["cones"]:
        errors.append("cones must be a non-empty array")
        return

    start_pose = data["start_pose"]
    if not isinstance(start_pose, dict):
        errors.append("start_pose must be an object")
    else:
        for key in POSE_KEYS:
            if not isinstance(start_pose.get(key), (int, float)):
                errors.append(f"start_pose.{key} must be a number")

    for i, cone in enumerate(data["cones"]):
        if not isinstance(cone, dict):
            errors.append(f"cones[{i}] must be an object")
            continue
        if cone.get("color") not in VALID_COLORS:
            errors.append(f"cones[{i}].color invalid: {cone.get('color')!r}")
        if cone.get("size") not in VALID_SIZES:
            errors.append(f"cones[{i}].size invalid: {cone.get('size')!r}")
        for key in ("x", "y", "z"):
            if not isinstance(cone.get(key), (int, float)):
                errors.append(f"cones[{i}].{key} must be a number")


def semantic_check(data: dict, json_path: Path, errors: list[str], warnings: list[str]) -> None:
    """schema 表达不了的语义规则。"""
    expected_name = json_path.name[: -len(".track.json")]
    track_name = data.get("track_name")
    if track_name != expected_name:
        errors.append(
            f"track_name ({track_name!r}) must match file name ({expected_name!r})")

    seen_names: dict[str, int] = {}
    for i, cone in enumerate(data.get("cones", [])):
        if not isinstance(cone, dict):
            continue
        name = cone.get("name")
        if not isinstance(name, str) or not name:
            errors.append(f"cones[{i}].name must be a non-empty string")
            continue
        if name in seen_names:
            errors.append(
                f"cones[{i}].name duplicated: {name!r} (first at index {seen_names[name]}); "
                "碰撞检测按名单绑定实体，重名会静默吞事件")
        else:
            seen_names[name] = i

        z = cone.get("z")
        if isinstance(z, (int, float)) and z < 0:
            warnings.append(f"cones[{i}] ({name}) has z < 0: {z}")


def path_structure_check(data: dict, errors: list[str], warnings: list[str]) -> None:
    """path 曲线结构校验（契约见 track_path_spec.md）。"""
    path = data.get("path")
    if not isinstance(path, dict):
        errors.append("missing required key: path (authored centerline, see track_path_spec.md)")
        return

    if "closed" in path:
        errors.append("path.closed must not be stored; closure is derived from endpoint ids")

    points = path.get("points")
    segments = path.get("segments")
    order = path.get("order")
    if not isinstance(points, dict) or not isinstance(segments, dict) or not isinstance(order, list) or not order:
        errors.append("path must contain points (object), segments (object) and non-empty order (array)")
        return

    # 逐段检查：类型、点数、点 id 可解析
    for seg_id, seg in segments.items():
        if not isinstance(seg, dict):
            errors.append(f"path.segments[{seg_id}] must be an object")
            continue
        seg_type = seg.get("type")
        bounds = SEGMENT_POINT_COUNTS.get(seg_type)
        point_ids = seg.get("point_ids")
        if bounds is None:
            errors.append(f"path.segments[{seg_id}].type invalid: {seg_type!r}")
            continue
        if not isinstance(point_ids, list) or not all(isinstance(p, str) and p for p in point_ids):
            errors.append(f"path.segments[{seg_id}].point_ids must be an array of point ids")
            continue
        lo, hi = bounds
        if len(point_ids) < lo or (hi is not None and len(point_ids) > hi):
            expected = f"{lo}" if hi == lo else f"{lo}+"
            errors.append(f"path.segments[{seg_id}]: {seg_type} expects {expected} points, got {len(point_ids)}")
        for pid in point_ids:
            if pid not in points:
                errors.append(f"path.segments[{seg_id}] references missing point: {pid}")

    # order 检查：引用存在、不重复、相邻连通
    seen_seg_ids: set[str] = set()
    for i, seg_id in enumerate(order):
        if seg_id in seen_seg_ids:
            errors.append(f"path.order[{i}] duplicated segment reference: {seg_id}")
        seen_seg_ids.add(seg_id)
        if seg_id not in segments:
            errors.append(f"path.order[{i}] references missing segment: {seg_id}")

    if errors:
        return

    for i in range(len(order) - 1):
        cur = segments[order[i]]["point_ids"]
        nxt = segments[order[i + 1]]["point_ids"]
        if cur[-1] != nxt[0]:
            errors.append(
                f"path.order adjacent segments not connected: {order[i]} ends at {cur[-1]!r}, "
                f"{order[i + 1]} starts at {nxt[0]!r}")

    if errors:
        return

    # stub 判定：可打平且总弧长过短 → 中线缺失的显式状态（警告，不断构建）
    try:
        polyline, _closed = flatten_path(path)
        total = sum(
            ((q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2 + (q[2] - p[2]) ** 2) ** 0.5
            for p, q in zip(polyline[:-1], polyline[1:]))
        if total < STUB_PATH_LENGTH_M and len(data.get("cones", [])) > 10:
            warnings.append(
                f"path total length {total:.1f} m looks like a placeholder stub; "
                "centerline is effectively missing (author it in track-editor)")
    except Exception as exc:
        errors.append(f"path flattening failed: {exc}")

    # 遗留 mid_points 提示
    if data.get("mid_points"):
        warnings.append(
            f"legacy mid_points present ({len(data['mid_points'])} points); "
            "consumers prefer path — consider re-authoring and removing them")


def validate_file(json_path: Path, schema_validator) -> tuple[list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []

    try:
        with open(json_path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, json.JSONDecodeError) as exc:
        return [f"failed to parse: {exc}"], warnings

    if not isinstance(data, dict):
        return ["top-level value must be an object"], warnings

    if schema_validator is not None:
        for error in schema_validator.iter_errors(data):
            path = "/".join(str(p) for p in error.absolute_path) or "<root>"
            errors.append(f"schema violation at {path}: {error.message}")
    else:
        builtin_structural_check(data, errors)

    semantic_check(data, json_path, errors, warnings)
    path_structure_check(data, errors, warnings)
    return errors, warnings


def main() -> int:
    if not TRACKS_DIR.is_dir():
        print(f"[ERROR] tracks directory not found: {TRACKS_DIR}")
        return 1

    schema_validator = load_schema_validator()
    if schema_validator is None:
        print("[WARN] python3-jsonschema not installed, falling back to builtin checks. "
              "Install for full schema validation: pip install jsonschema")

    json_files = sorted(TRACKS_DIR.rglob("*.track.json"))
    if not json_files:
        print(f"[WARN] no *.track.json found under {TRACKS_DIR}")
        return 0

    total_errors = 0
    for json_path in json_files:
        errors, warnings = validate_file(json_path, schema_validator)
        rel = json_path.relative_to(TRACKS_DIR)
        for warning in warnings:
            print(f"[WARN] {rel}: {warning}")
        for error in errors:
            print(f"[ERROR] {rel}: {error}")
        total_errors += len(errors)

    if total_errors > 0:
        print(f"[ERROR] track validation failed: {total_errors} error(s) "
              f"in {len(json_files)} file(s)")
        return 1

    print(f"[OK] {len(json_files)} track file(s) validated")
    return 0


if __name__ == "__main__":
    sys.exit(main())
