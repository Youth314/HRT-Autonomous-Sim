#pragma once

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "has_core/common/MapTypes.hpp"

namespace has
{
namespace common
{

// track.json path 曲线的等弧长采样——C++ 权威实现。
// 数学规格（跨语言硬契约）：has_core/schemas/track_path_spec.md；
// 与 TS（editor 预览）/ Python（validate_tracks）以 schemas/testdata/path_golden.json 互锁。

// 权威打平密度（规格 §3；黄金向量按此生成，不得擅改）。
inline constexpr int kPathFlattenSamples = 64;
inline constexpr double kCircumcircleEpsilon = 1e-9;

// 段类型与解析后的 path 结构（点 id 已解析为 points 下标，order 已展开）。
enum class PathSegmentType : uint8_t
{
    Line,
    Arc,
    Bezier
};

struct PathSegmentSpec
{
    PathSegmentType type = PathSegmentType::Line;
    std::vector<size_t> point_indices; // 按 point_ids 顺序解析出的下标
};

struct TrackPathSpec
{
    std::vector<Vec3> points;                    // z 缺省已补 0
    std::vector<PathSegmentSpec> segments;       // 已按 order 排列
    bool closed = false;                         // 末段终点 id == 首段起点 id（结构性推导）
};

// 采样输出：位置 + 切向 yaw + 累计弧长。
struct CenterLinePoint
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    double s = 0.0;
};

struct CenterLine
{
    std::vector<CenterLinePoint> points;
    bool closed = false;
};

namespace path_detail
{

inline double Lerp(double a, double b, double t)
{
    return a + (b - a) * t;
}

inline Vec3 LerpVec(const Vec3& a, const Vec3& b, double t)
{
    return {Lerp(a.x, b.x, t), Lerp(a.y, b.y, t), Lerp(a.z, b.z, t)};
}

// [0, 2π) 范围内的正向角差。
inline double PositiveDelta(double from_angle, double to_angle)
{
    double delta = std::fmod(to_angle - from_angle, 2.0 * M_PI);
    if (delta < 0.0)
    {
        delta += 2.0 * M_PI;
    }
    return delta;
}

// 三点外接圆；共线（|d| < ε）返回 false。
inline bool Circumcircle(const Vec3& a, const Vec3& b, const Vec3& c,
                         double& cx, double& cy, double& radius)
{
    const double d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (std::abs(d) < kCircumcircleEpsilon)
    {
        return false;
    }
    const double a2 = a.x * a.x + a.y * a.y;
    const double b2 = b.x * b.x + b.y * b.y;
    const double c2 = c.x * c.x + c.y * c.y;
    cx = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    cy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    radius = std::hypot(a.x - cx, a.y - cy);
    return true;
}

// De Casteljau 求值（任意阶，x/y/z 三维同权）。
inline Vec3 DeCasteljau(std::vector<Vec3> working, double t)
{
    while (working.size() > 1)
    {
        for (size_t i = 0; i + 1 < working.size(); ++i)
        {
            working[i] = LerpVec(working[i], working[i + 1], t);
        }
        working.pop_back();
    }
    return working.front();
}

inline void FlattenSegment(const TrackPathSpec& spec, const PathSegmentSpec& segment,
                           std::vector<Vec3>& out, std::vector<std::string>* warnings)
{
    const auto point_at = [&spec](size_t index) -> const Vec3& { return spec.points[index]; };

    switch (segment.type)
    {
        case PathSegmentType::Line:
        {
            out.push_back(point_at(segment.point_indices.front()));
            out.push_back(point_at(segment.point_indices.back()));
            return;
        }
        case PathSegmentType::Arc:
        {
            const Vec3& start = point_at(segment.point_indices[0]);
            const Vec3& mid = point_at(segment.point_indices[1]);
            const Vec3& end = point_at(segment.point_indices[2]);

            double cx = 0.0;
            double cy = 0.0;
            double radius = 0.0;
            if (!Circumcircle(start, mid, end, cx, cy, radius))
            {
                // 共线退化：按直线处理（规格 §2）。
                if (warnings != nullptr)
                {
                    warnings->push_back("arc-collinear");
                }
                out.push_back(start);
                out.push_back(end);
                return;
            }

            const double start_angle = std::atan2(start.y - cy, start.x - cx);
            const double mid_angle = std::atan2(mid.y - cy, mid.x - cx);
            const double end_angle = std::atan2(end.y - cy, end.x - cx);
            const double ccw = PositiveDelta(start_angle, end_angle);
            const bool mid_on_ccw = PositiveDelta(start_angle, mid_angle) <= ccw + kCircumcircleEpsilon;
            const double sweep = mid_on_ccw ? ccw : -(2.0 * M_PI - ccw);

            for (int i = 0; i <= kPathFlattenSamples; ++i)
            {
                const double t = static_cast<double>(i) / kPathFlattenSamples;
                const double angle = start_angle + sweep * t;
                // z：起终点线性插值，中点 z 忽略（规格 §2）。
                out.push_back({cx + std::cos(angle) * radius,
                               cy + std::sin(angle) * radius,
                               Lerp(start.z, end.z, t)});
            }
            return;
        }
        case PathSegmentType::Bezier:
        {
            std::vector<Vec3> control;
            control.reserve(segment.point_indices.size());
            for (const size_t index : segment.point_indices)
            {
                control.push_back(point_at(index));
            }
            for (int i = 0; i <= kPathFlattenSamples; ++i)
            {
                out.push_back(DeCasteljau(control, static_cast<double>(i) / kPathFlattenSamples));
            }
            return;
        }
    }
}

} // namespace path_detail

// 按 order 打平整条 path 为折线（相邻段共享端点去重；闭环去掉与首点重复的末点）。
inline std::vector<Vec3> FlattenPath(const TrackPathSpec& spec,
                                     std::vector<std::string>* warnings = nullptr)
{
    std::vector<Vec3> polyline;
    for (const auto& segment : spec.segments)
    {
        std::vector<Vec3> seg_points;
        path_detail::FlattenSegment(spec, segment, seg_points, warnings);
        const size_t skip = polyline.empty() ? 0 : 1; // 去除与上一段共享的端点
        polyline.insert(polyline.end(), seg_points.begin() + skip, seg_points.end());
    }
    if (spec.closed && polyline.size() > 1)
    {
        polyline.pop_back(); // 闭环：末点即首点，去重
    }
    return polyline;
}

// 折线的等弧长采样（规格 §3）。开环必含终点；闭环不重复起点。
inline CenterLine SamplePolyline(const std::vector<Vec3>& polyline, bool closed, double spacing)
{
    CenterLine result;
    result.closed = closed;
    if (polyline.size() < 2 || spacing <= 0.0)
    {
        return result;
    }

    std::vector<Vec3> vertices = polyline;
    if (closed)
    {
        vertices.push_back(polyline.front());
    }

    // 弧长表
    std::vector<double> cumulative(vertices.size(), 0.0);
    for (size_t i = 0; i + 1 < vertices.size(); ++i)
    {
        const Vec3& p = vertices[i];
        const Vec3& q = vertices[i + 1];
        cumulative[i + 1] = cumulative[i] +
            std::sqrt((q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y) + (q.z - p.z) * (q.z - p.z));
    }
    const double total = cumulative.back();
    if (total <= 0.0)
    {
        return result;
    }

    // 等距行走目标
    std::vector<double> targets;
    for (double s = 0.0; s < total - 1e-12; s += spacing)
    {
        targets.push_back(s);
    }
    if (!closed)
    {
        targets.push_back(total); // 开环必补终点
    }

    size_t seg_index = 0;
    for (const double target : targets)
    {
        while (seg_index + 2 < cumulative.size() && cumulative[seg_index + 1] < target)
        {
            ++seg_index;
        }
        const Vec3& p = vertices[seg_index];
        const Vec3& q = vertices[seg_index + 1];
        const double seg_len = cumulative[seg_index + 1] - cumulative[seg_index];
        const double t = seg_len <= 0.0 ? 0.0 : (target - cumulative[seg_index]) / seg_len;

        CenterLinePoint sample;
        sample.x = path_detail::Lerp(p.x, q.x, t);
        sample.y = path_detail::Lerp(p.y, q.y, t);
        sample.z = path_detail::Lerp(p.z, q.z, t);
        sample.yaw = std::atan2(q.y - p.y, q.x - p.x);
        sample.s = target;
        result.points.push_back(sample);
    }
    return result;
}

// path 的等弧长采样入口。
inline CenterLine SamplePath(const TrackPathSpec& spec, double spacing,
                             std::vector<std::string>* warnings = nullptr)
{
    return SamplePolyline(FlattenPath(spec, warnings), spec.closed, spacing);
}

} // namespace common
} // namespace has
