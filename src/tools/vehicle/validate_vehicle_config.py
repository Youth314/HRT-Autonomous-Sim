#!/usr/bin/env python3
"""Validate the vehicle coordinate config before build.

构建期车辆配置校验（has build 全量构建时调用，任一错误即终止构建）：

1. 结构校验：racecar.yaml 的 geometry / sensors 段字段齐全、取值合理，
   防止新字段拼错或缺失导致 xacro / has_core 消费端静默回退到兜底值。
2. 唯一真源约束：感知层（has_core/config/*_pub.yaml）不得再保留 lidar.mount
   副本——雷达挂载唯一真源是 racecar.yaml 的 sensors.lidar
   （见 .agents/docs/design/coordinate-system.md）。
"""

from __future__ import annotations

import sys
from pathlib import Path

try:
    import yaml
except ImportError:
    print("[ERROR] PyYAML 未安装，无法校验 racecar.yaml", file=sys.stderr)
    sys.exit(1)

WS_ROOT = Path(__file__).resolve().parents[3]
RACECAR_CONFIG = WS_ROOT / "src" / "has" / "has_description" / "config" / "racecar.yaml"
# 感知层 yaml：雷达挂载唯一真源为 racecar.yaml，此处禁止出现 mount 副本
PERCEPTION_CONFIGS = [
    WS_ROOT / "src" / "has" / "has_core" / "config" / "lidar_output_pub.yaml",
    WS_ROOT / "src" / "has" / "has_core" / "config" / "sense_cone_bbox_pub.yaml",
]

GEOMETRY_KEYS = (
    "cog_to_front_axle",
    "cog_to_rear_axle",
    "track_width",
    "wheel_radius",
    "wheel_length",
    "wheel_center_z",
)
SENSOR_POSE_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")

errors: list[str] = []


def err(msg: str) -> None:
    errors.append(msg)


def load_yaml(path: Path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return yaml.safe_load(f)
    except Exception as e:
        err(f"{path.relative_to(WS_ROOT)} 解析失败: {e}")
        return None


def require_section(cfg: dict, section: str, parent: str = "") -> bool:
    if not isinstance(cfg, dict) or section not in cfg or not isinstance(cfg[section], dict):
        prefix = f"{parent}." if parent else ""
        err(f"缺少配置段 {prefix}{section}")
        return False
    return True


def require_numbers(node: dict, keys, label: str) -> None:
    for key in keys:
        if key not in node:
            err(f"{label}.{key} 缺失")
        elif not isinstance(node[key], (int, float)):
            err(f"{label}.{key} 应为数值，当前为 {type(node[key]).__name__}")


def main() -> int:
    if not RACECAR_CONFIG.exists():
        err(f"未找到 {RACECAR_CONFIG.relative_to(WS_ROOT)}")
    cfg = load_yaml(RACECAR_CONFIG)
    if cfg is None:
        return 1

    # ---- 1. 结构校验 ----
    if require_section(cfg, "geometry"):
        require_numbers(cfg["geometry"], GEOMETRY_KEYS, "geometry")
        for key in ("cog_to_front_axle", "cog_to_rear_axle", "track_width",
                    "wheel_radius", "wheel_length"):
            if key in cfg["geometry"] and cfg["geometry"][key] <= 0:
                err(f"geometry.{key} 应为正数，当前 {cfg['geometry'][key]}")
        pose = cfg["geometry"].get("body_collision_pose")
        if pose is None:
            err("geometry.body_collision_pose 缺失")
        else:
            try:
                vals = [float(v) for v in str(pose).split()]
                if len(vals) != 6:
                    err(f"geometry.body_collision_pose 应为 6 个数值，当前 {pose!r}")
            except ValueError:
                err(f"geometry.body_collision_pose 非数值，当前 {pose!r}")

    if require_section(cfg, "sensors") and require_section(cfg["sensors"], "lidar", "sensors"):
        require_numbers(cfg["sensors"]["lidar"], SENSOR_POSE_KEYS, "sensors.lidar")

    require_section(cfg, "racecar")
    require_section(cfg, "core_plugin")
    require_section(cfg, "odom_pub")
    require_section(cfg, "lidar")

    # ---- 2. 唯一真源约束：感知层不得残留 lidar.mount 副本 ----
    for path in PERCEPTION_CONFIGS:
        if not path.exists():
            err(f"感知层配置缺失 {path.relative_to(WS_ROOT)}")
            continue
        pcfg = load_yaml(path)
        if isinstance(pcfg, dict) and isinstance(pcfg.get("lidar"), dict) \
                and "mount" in pcfg["lidar"]:
            err(f"{path.relative_to(WS_ROOT)} 仍含 lidar.mount，雷达挂载唯一真源是 "
                f"racecar.yaml 的 sensors.lidar（坐标系统一要求）")

    if errors:
        print("[ERROR] racecar.yaml 校验失败：", file=sys.stderr)
        for msg in errors:
            print(f"  - {msg}", file=sys.stderr)
        return 1

    print("[OK] racecar.yaml 结构合法，感知层无挂载副本")
    return 0


if __name__ == "__main__":
    sys.exit(main())
