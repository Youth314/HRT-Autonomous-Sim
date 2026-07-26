#!/usr/bin/env python3
"""track.json path 的等弧长采样——Python 参考实现。

权威数学规格见 src/hps/hps_core/schemas/track_path_spec.md（三端契约）。
本实现用途：
1. 生成/校验黄金测试向量（testdata/path_golden.json）
2. validate_tracks.py 的平滑性检查（yaw 连续性）

运行时权威实现在 C++（TrackProvider），本文件为非权威复刻，
两者以黄金向量互相锁定。
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass

# 权威打平密度（见规格 §3；editor 预览用 32，属允许偏差）
FLATTEN_SAMPLES = 64
CIRCUMCIRCLE_EPSILON = 1e-9
TWO_PI = 2.0 * math.pi


@dataclass
class SamplePoint:
    x: float
    y: float
    z: float
    yaw: float
    s: float


def _point(path: dict, point_id: str) -> tuple[float, float, float]:
    p = path["points"][point_id]
    return (float(p["x"]), float(p["y"]), float(p.get("z", 0.0)))


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _positive_delta(from_angle: float, to_angle: float) -> float:
    delta = (to_angle - from_angle) % TWO_PI
    return delta


def _circumcircle(a, b, c):
    d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]))
    if abs(d) < CIRCUMCIRCLE_EPSILON:
        return None
    a2 = a[0] * a[0] + a[1] * a[1]
    b2 = b[0] * b[0] + b[1] * b[1]
    c2 = c[0] * c[0] + c[1] * c[1]
    x = (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d
    y = (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d
    radius = math.hypot(a[0] - x, a[1] - y)
    return (x, y, radius)


def _de_casteljau(points, t: float):
    working = [list(p) for p in points]
    while len(working) > 1:
        working = [
            [_lerp(p[i], q[i], t) for i in range(3)]
            for p, q in zip(working[:-1], working[1:])
        ]
    return tuple(working[0])


def _flatten_segment(path: dict, segment: dict, warnings: list[str], segment_id: str):
    """将单段打平为折线点列（含两端点）。"""
    pts = [_point(path, pid) for pid in segment["point_ids"]]
    seg_type = segment["type"]

    if seg_type == "line":
        return [pts[0], pts[1]]

    if seg_type == "arc":
        start, mid, end = pts
        circle = _circumcircle(start, mid, end)
        if circle is None:
            warnings.append(f"arc-collinear: {segment_id}")
            return [start, end]
        cx, cy, radius = circle
        start_angle = math.atan2(start[1] - cy, start[0] - cx)
        mid_angle = math.atan2(mid[1] - cy, mid[0] - cx)
        end_angle = math.atan2(end[1] - cy, end[0] - cx)
        ccw = _positive_delta(start_angle, end_angle)
        mid_on_ccw = _positive_delta(start_angle, mid_angle) <= ccw + CIRCUMCIRCLE_EPSILON
        sweep = ccw if mid_on_ccw else -(TWO_PI - ccw)
        out = []
        for i in range(FLATTEN_SAMPLES + 1):
            t = i / FLATTEN_SAMPLES
            angle = start_angle + sweep * t
            out.append((cx + math.cos(angle) * radius,
                        cy + math.sin(angle) * radius,
                        _lerp(start[2], end[2], t)))  # z：起终点线性插值，中点 z 忽略
        return out

    if seg_type == "bezier":
        return [_de_casteljau(pts, i / FLATTEN_SAMPLES) for i in range(FLATTEN_SAMPLES + 1)]

    raise ValueError(f"unsupported segment type: {seg_type}")


def flatten_path(path: dict, warnings: list[str] | None = None):
    """按 order 打平整条 path。返回 (折线点列, closed)。"""
    if warnings is None:
        warnings = []
    segments = path["segments"]
    order = path["order"]

    first_seg = segments[order[0]]
    last_seg = segments[order[-1]]
    closed = last_seg["point_ids"][-1] == first_seg["point_ids"][0]

    polyline = []
    for segment_id in order:
        seg_points = _flatten_segment(path, segments[segment_id], warnings, segment_id)
        if polyline:
            seg_points = seg_points[1:]  # 去除与上一段共享的端点
        polyline.extend(seg_points)
    if closed and len(polyline) > 1:
        polyline = polyline[:-1]  # 闭环：末点即首点，去重
    return polyline, closed


def sample_path(path: dict, spacing: float, warnings: list[str] | None = None) -> tuple[list[SamplePoint], bool]:
    """等弧长采样。规格 §3。"""
    if spacing <= 0.0:
        raise ValueError("spacing must be positive")

    polyline, closed = flatten_path(path, warnings)
    if closed:
        vertices = polyline + [polyline[0]]
    else:
        vertices = polyline

    # 弧长表
    cumulative = [0.0]
    for p, q in zip(vertices[:-1], vertices[1:]):
        cumulative.append(cumulative[-1] + math.dist(p, q))
    total = cumulative[-1]
    if total <= 0.0:
        raise ValueError("path has zero length")

    # 等距行走目标弧长
    targets = []
    s = 0.0
    while s < total - 1e-12:
        targets.append(s)
        s += spacing
    if not closed:
        targets.append(total)  # 开环必补终点

    samples = []
    seg_index = 0
    for target in targets:
        while seg_index < len(cumulative) - 2 and cumulative[seg_index + 1] < target:
            seg_index += 1
        p = vertices[seg_index]
        q = vertices[seg_index + 1]
        seg_len = cumulative[seg_index + 1] - cumulative[seg_index]
        t = 0.0 if seg_len <= 0.0 else (target - cumulative[seg_index]) / seg_len
        yaw = math.atan2(q[1] - p[1], q[0] - p[0])
        samples.append(SamplePoint(
            x=_lerp(p[0], q[0], t),
            y=_lerp(p[1], q[1], t),
            z=_lerp(p[2], q[2], t),
            yaw=yaw,
            s=target))
    return samples, closed


def main() -> int:
    if len(sys.argv) < 3:
        print("usage: path_sampler.py <track.json> <spacing_m>")
        return 1
    data = json.load(open(sys.argv[1], encoding="utf-8"))
    warnings: list[str] = []
    samples, closed = sample_path(data["path"], float(sys.argv[2]), warnings)
    for w in warnings:
        print(f"[WARN] {w}", file=sys.stderr)
    json.dump({
        "closed": closed,
        "samples": [vars(p) for p in samples],
    }, sys.stdout, indent=2)
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
