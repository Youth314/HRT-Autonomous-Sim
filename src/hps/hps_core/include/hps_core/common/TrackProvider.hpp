#pragma once

#include <array>
#include <cctype>
#include <cstdint>
#include <fstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

#include "hps_core/common/LaunchConfig.hpp"
#include "hps_core/common/MapTypes.hpp"
#include "hps_core/common/PathSampler.hpp"

namespace hps
{
namespace common
{

// 坐标系标识（详细定义见同目录 README.md）：
//   Track — 蓝图系：track.json 内的坐标，与摆放无关
//   World — Gazebo 物理世界系
//   Map   — 算法系：锚定在车辆发车位姿（SLAM 惯例）
enum class Frame : uint8_t
{
    Track = 0,
    World = 1,
    Map = 2
};

// 建图/定位双模式（launch.yaml track.track_mode）：
//   TrackA（建图）——map 原点锚定本次实际发车位姿（有效 start_pose），
//                   车随机化后仍在 map 原点 (0,0)；
//   TrackB（定位）——map 原点锚定 track.json 蓝图 start_pose（真实起点），
//                   车随机化偏移量显现在 map 系，用于测试定位（TrackB）。
enum class TrackMode : uint8_t
{
    TrackA = 0,
    TrackB = 1
};

// 赛道信息统一门面：track.json（唯一信源）+ launch.yaml（track.name / start_pose 覆盖）
// 一次加载，按需提供任意坐标系下的锥桶 / 发车位姿 / 中线数据与坐标系变换。
// 所有 C++ 运行时代码获取赛道信息必须经由本类，不得自行解析文件。
//
// 错误策略（fail-fast）：Load 失败即返回错误，调用方应终止节点启动，
// 不要带着空地图静默运行。
class TrackProvider
{
public:
    // 完整加载流程：
    // 1) LaunchConfig 读取 track.name（与可选的 track.start_pose 覆盖，world 系）
    // 2) 解析 hps_description/tracks/<scope>/<trackId>.track.json（蓝图）
    // 3) 建立坐标系变换并缓存各坐标系数据
    //    （摆放变换 T_world<-track 当前恒等，为未来"赛道整体偏移/旋转"预留）
    std::pair<bool, std::string> Load()
    {
        Clear();

        LaunchConfig launch;
        {
            const auto [ok, error] = launch.Load();
            if (!ok)
            {
                return {false, error};
            }
        }

        const std::string track_name = launch.ValueOr<std::string>({"track", "name"}, "");
        if (track_name.empty())
        {
            return {false, "launch.yaml missing key: track.name"};
        }

        // 建图/定位模式：缺省 track_a；track_b 要求 track.json 提供蓝图 start_pose。
        // 未知值静默回退 track_a（本类无日志设施，且取值来自 GUI 二选一单选按钮）。
        track_mode_ = (launch.ValueOr<std::string>({"track", "track_mode"}, "track_a") == "track_b")
                          ? TrackMode::TrackB
                          : TrackMode::TrackA;

        std::string track_scope = "default";
        std::string track_id = track_name;
        if (!TryParseTrackLocator(track_name, track_scope, track_id))
        {
            return {false, "invalid track.name format, expected /{scope}/{trackId} or plain trackId: " + track_name};
        }

        const std::string package_share = ament_index_cpp::get_package_share_directory("hps_description");
        const std::string track_json_path = package_share + "/tracks/" + track_scope + "/" + track_id + ".track.json";
        {
            const auto [ok, error] = ParseTrackJson(track_json_path);
            if (!ok)
            {
                return {false, error};
            }
        }

        // 摆放变换：第 2 期恒等；未来从 launch.yaml 的 track.placement 读取。
        t_world_track_ = Transform{};

        // start_pose 优先级：launch.yaml 显式覆盖（world 系）> 蓝图 start_pose 经摆放变换。
        if (launch.Has({"track", "start_pose"}))
        {
            Pose override_pose;
            override_pose.position.x = launch.ValueOr<double>({"track", "start_pose", "x"}, 0.0);
            override_pose.position.y = launch.ValueOr<double>({"track", "start_pose", "y"}, 0.0);
            override_pose.position.z = launch.ValueOr<double>({"track", "start_pose", "z"}, 0.0);
            override_pose.orientation = QuatFromRPY(
                launch.ValueOr<double>({"track", "start_pose", "roll"}, 0.0),
                launch.ValueOr<double>({"track", "start_pose", "pitch"}, 0.0),
                launch.ValueOr<double>({"track", "start_pose", "yaw"}, 0.0));
            start_pose_world_ = override_pose;
        }
        else if (has_json_start_pose_)
        {
            start_pose_world_ = Apply(t_world_track_, start_pose_track_);
        }
        else
        {
            return {false, "start_pose missing in both launch.yaml (track.start_pose) and " + track_json_path};
        }

        // map 约定为 x 右、y 前、z 上；track/world 仍沿用 Gazebo 的 x 前、y 左、z 上。
        // 因此 map 原点仍在锚点位姿，但 map 轴相对旧的起点车体视角旋转 +90°；
        // world<-map 需要右乘 -90°，使 track 的 +x 前方向在 map 中落到 +y。
        // 锚点（map 原点）按模式分流：
        //   TrackA 用有效 start_pose（launch.yaml 覆盖 > 蓝图，车随机化后 map 原点跟随）；
        //   TrackB 用蓝图 start_pose（track.json 真实起点，map 原点固定，车偏移量显现在 map 系）。
        Pose map_anchor_pose;
        if (track_mode_ == TrackMode::TrackB)
        {
            if (!has_json_start_pose_)
            {
                return {false, "track.track_mode=track_b requires track.json start_pose (blueprint)"};
            }
            map_anchor_pose = Apply(t_world_track_, start_pose_track_);
        }
        else
        {
            map_anchor_pose = start_pose_world_;
        }

        constexpr double kHalfPi = 1.57079632679489661923;
        t_world_map_ = Compose(
            TransformFromPose(map_anchor_pose),
            Transform{QuatFromRPY(0.0, 0.0, -kHalfPi), {}});

        BuildFrameCaches();
        loaded_ = true;
        return {true, ""};
    }

    bool IsLoaded() const
    {
        return loaded_;
    }

    // 指定坐标系下的锥桶列表（Load 时已缓存，返回引用零拷贝）。
    const std::vector<ConeRecord>& GetCones(Frame frame) const
    {
        return cones_by_frame_[static_cast<size_t>(frame)];
    }

    // 指定坐标系下的发车位姿。
    Pose GetStartPose(Frame frame) const
    {
        return Apply(GetTransform(Frame::World, frame), start_pose_world_);
    }

    // 蓝图 start_pose（track.json 原始值，未经 launch.yaml 覆盖解析）。
    // 供"随机发车"等需要稳定基准（而非每次解析后的有效值）的调用方使用，
    // 避免把上一次随机结果当作下一次的基准造成漂移。
    bool HasBlueprintStartPose() const
    {
        return has_json_start_pose_;
    }

    // 指定坐标系下的蓝图 start_pose；蓝图缺失时返回零位姿（先查 HasBlueprintStartPose）。
    Pose GetBlueprintStartPose(Frame frame) const
    {
        return Apply(GetTransform(Frame::Track, frame), start_pose_track_);
    }

    // 建图/定位模式（launch.yaml track.track_mode）。
    TrackMode GetTrackMode() const
    {
        return track_mode_;
    }

    // 指定坐标系下的赛道中线点（蓝图未提供时为空列表）。
    const std::vector<Vec3>& GetMidPoints(Frame frame) const
    {
        return mid_points_by_frame_[static_cast<size_t>(frame)];
    }

    // 坐标系变换：返回把 from 系坐标变换到 to 系的变换。
    Transform GetTransform(Frame from, Frame to) const
    {
        return Compose(Inverse(WorldTransformOf(to)), WorldTransformOf(from));
    }

    // 中线等弧长采样（数学契约见 schemas/track_path_spec.md，spacing 由各消费者
    // 按自身需求传入并放各自的系统配置）。
    // path 为占位 stub（总弧长 < 10 m）且存在遗留 mid_points 时，降级采样
    // mid_points 折线（闭环启发式：首末点距 < 3 倍平均点距）。
    // 无可用中线时返回空点列（消费者应优雅降级，见 common/README.md）。
    CenterLine SampleCenterLine(double spacing, Frame frame) const
    {
        constexpr double kStubPathLengthM = 10.0;

        CenterLine sampled;
        const std::vector<Vec3> flattened = FlattenPath(path_spec_);
        double path_length = 0.0;
        for (size_t i = 0; i + 1 < flattened.size(); ++i)
        {
            const Vec3& p = flattened[i];
            const Vec3& q = flattened[i + 1];
            path_length += std::sqrt((q.x - p.x) * (q.x - p.x) +
                                     (q.y - p.y) * (q.y - p.y) +
                                     (q.z - p.z) * (q.z - p.z));
        }

        const auto& legacy_points = mid_points_by_frame_[static_cast<size_t>(Frame::Track)];
        if (path_length >= kStubPathLengthM || legacy_points.size() < 2)
        {
            sampled = SamplePolyline(flattened, path_spec_.closed, spacing);
        }
        else
        {
            // 遗留降级：mid_points 直接作为折线采样。
            double avg_gap = 0.0;
            for (size_t i = 0; i + 1 < legacy_points.size(); ++i)
            {
                const Vec3& p = legacy_points[i];
                const Vec3& q = legacy_points[i + 1];
                avg_gap += std::sqrt((q.x - p.x) * (q.x - p.x) +
                                     (q.y - p.y) * (q.y - p.y) +
                                     (q.z - p.z) * (q.z - p.z));
            }
            avg_gap /= static_cast<double>(legacy_points.size() - 1);
            const Vec3& first = legacy_points.front();
            const Vec3& last = legacy_points.back();
            const double closure_gap = std::sqrt((last.x - first.x) * (last.x - first.x) +
                                                 (last.y - first.y) * (last.y - first.y) +
                                                 (last.z - first.z) * (last.z - first.z));
            const bool legacy_closed = closure_gap < 3.0 * avg_gap;
            sampled = SamplePolyline(legacy_points, legacy_closed, spacing);
        }

        // 蓝图系 -> 目标坐标系
        const Transform t = GetTransform(Frame::Track, frame);
        for (auto& point : sampled.points)
        {
            const Vec3 position = Apply(t, Vec3{point.x, point.y, point.z});
            const Vec3 direction = QuatRotate(t.rotation, Vec3{std::cos(point.yaw), std::sin(point.yaw), 0.0});
            point.x = position.x;
            point.y = position.y;
            point.z = position.z;
            point.yaw = std::atan2(direction.y, direction.x);
        }
        return sampled;
    }

    // 全部锥桶名（蓝图主键，与 world 实体名一致；供碰撞检测做启动时实体绑定）。
    std::vector<std::string> GetConeNames() const
    {
        std::vector<std::string> names;
        const auto& cones = cones_by_frame_[static_cast<size_t>(Frame::Track)];
        names.reserve(cones.size());
        for (const auto& cone : cones)
        {
            names.push_back(cone.name);
        }
        return names;
    }

    void Clear()
    {
        for (auto& cones : cones_by_frame_)
        {
            cones.clear();
        }
        for (auto& points : mid_points_by_frame_)
        {
            points.clear();
        }
        has_json_start_pose_ = false;
        loaded_ = false;
    }

private:
    // T_world<-frame：把 frame 系坐标变换到 world 系。
    Transform WorldTransformOf(Frame frame) const
    {
        switch (frame)
        {
            case Frame::Track:
                return t_world_track_;
            case Frame::Map:
                return t_world_map_;
            case Frame::World:
            default:
                return Transform{};
        }
    }

    // 以蓝图系数据为基准，生成各坐标系的缓存副本。
    void BuildFrameCaches()
    {
        const auto& cones_track = cones_by_frame_[static_cast<size_t>(Frame::Track)];
        const auto& points_track = mid_points_by_frame_[static_cast<size_t>(Frame::Track)];

        for (const Frame frame : {Frame::World, Frame::Map})
        {
            const Transform t_frame_track = GetTransform(Frame::Track, frame);

            auto& cones_out = cones_by_frame_[static_cast<size_t>(frame)];
            cones_out = cones_track;
            for (auto& cone : cones_out)
            {
                cone.pose = Apply(t_frame_track, cone.pose);
            }

            auto& points_out = mid_points_by_frame_[static_cast<size_t>(frame)];
            points_out = points_track;
            for (auto& point : points_out)
            {
                point = Apply(t_frame_track, point);
            }
        }
    }

    // 解析蓝图 JSON：cones（必需）、start_pose（可选）、mid_points（可选），均为蓝图系。
    std::pair<bool, std::string> ParseTrackJson(const std::string& json_path)
    {
        std::ifstream ifs(json_path);
        if (!ifs.is_open())
        {
            return {false, "failed to open file: " + json_path};
        }

        nlohmann::json root;
        try
        {
            ifs >> root;
        }
        catch (const std::exception& e)
        {
            return {false, "failed to parse json: " + std::string(e.what())};
        }

        if (!root.is_object() || !root.contains("cones") || !root["cones"].is_array())
        {
            return {false, "invalid json: missing cones array"};
        }

        std::vector<ConeRecord> loaded;
        loaded.reserve(root["cones"].size());

        for (size_t i = 0; i < root["cones"].size(); ++i)
        {
            const auto& item = root["cones"][i];
            if (!item.is_object())
            {
                return {false, "invalid cone item at index " + std::to_string(i)};
            }

            ConeRecord cone;
            // 现有 track json 未提供显式 id，这里用 cone 序号生成稳定 id（从 1 开始）。
            cone.id = static_cast<uint32_t>(i + 1);

            // name 是蓝图主键，与 world 中的实体名一致（供碰撞检测等做关联）。
            // 非空且唯一是名单绑定的前提，违反即 fail-fast。
            cone.name = item.value("name", "");
            if (cone.name.empty())
            {
                return {false, "cone name missing or empty at index " + std::to_string(i)};
            }

            cone.color = ResolveColorFromString(item.value("color", ""));

            if (!TryReadDouble(item, "x", cone.pose.position.x) ||
                !TryReadDouble(item, "y", cone.pose.position.y) ||
                !TryReadDouble(item, "z", cone.pose.position.z))
            {
                return {false, "invalid position value at index " + std::to_string(i)};
            }

            double roll = 0.0;
            double pitch = 0.0;
            double yaw = 0.0;
            if (item.contains("roll") && !TryReadDouble(item, "roll", roll))
            {
                return {false, "invalid roll value at index " + std::to_string(i)};
            }
            if (item.contains("pitch") && !TryReadDouble(item, "pitch", pitch))
            {
                return {false, "invalid pitch value at index " + std::to_string(i)};
            }
            if (item.contains("yaw") && !TryReadDouble(item, "yaw", yaw))
            {
                return {false, "invalid yaw value at index " + std::to_string(i)};
            }
            cone.pose.orientation = QuatFromRPY(roll, pitch, yaw);

            ResolveDimensionsFromSize(item.value("size", "small"), cone.size.x, cone.size.y, cone.size.z);

            loaded.push_back(cone);
        }

        // 名单唯一性校验（重名会让实体绑定与去重统计静默吞事件）。
        {
            std::unordered_set<std::string> seen_names;
            for (const auto& cone : loaded)
            {
                if (!seen_names.insert(cone.name).second)
                {
                    return {false, "duplicated cone name: " + cone.name};
                }
            }
        }

        cones_by_frame_[static_cast<size_t>(Frame::Track)] = std::move(loaded);

        // start_pose（可选：缺失时由 launch.yaml 覆盖兜底，二者皆无才报错）。
        has_json_start_pose_ = false;
        if (root.contains("start_pose") && root["start_pose"].is_object())
        {
            const auto& sp = root["start_pose"];
            Pose pose;
            double roll = 0.0;
            double pitch = 0.0;
            double yaw = 0.0;
            if (TryReadDouble(sp, "x", pose.position.x) &&
                TryReadDouble(sp, "y", pose.position.y) &&
                TryReadDouble(sp, "z", pose.position.z))
            {
                TryReadDouble(sp, "roll", roll);
                TryReadDouble(sp, "pitch", pitch);
                TryReadDouble(sp, "yaw", yaw);
                pose.orientation = QuatFromRPY(roll, pitch, yaw);
                start_pose_track_ = pose;
                has_json_start_pose_ = true;
            }
        }

        // mid_points（遗留可选字段，仅作 path 为 stub 时的降级数据源）。
        auto& mid_points = mid_points_by_frame_[static_cast<size_t>(Frame::Track)];
        if (root.contains("mid_points") && root["mid_points"].is_array())
        {
            mid_points.reserve(root["mid_points"].size());
            for (size_t i = 0; i < root["mid_points"].size(); ++i)
            {
                const auto& item = root["mid_points"][i];
                Vec3 point;
                if (!item.is_object() ||
                    !TryReadDouble(item, "x", point.x) ||
                    !TryReadDouble(item, "y", point.y) ||
                    !TryReadDouble(item, "z", point.z))
                {
                    return {false, "invalid mid_point at index " + std::to_string(i)};
                }
                mid_points.push_back(point);
            }
        }

        // path（必需，中线唯一权威源；契约见 schemas/track_path_spec.md）。
        {
            const auto [ok, error] = ParsePathSpec(root);
            if (!ok)
            {
                return {false, error};
            }
        }

        return {true, ""};
    }

    // 解析 path 为 TrackPathSpec（点 id -> 下标、order 展开、闭环结构性推导）。
    std::pair<bool, std::string> ParsePathSpec(const nlohmann::json& root)
    {
        if (!root.contains("path") || !root["path"].is_object())
        {
            return {false, "missing required key: path (authored centerline)"};
        }
        const auto& path = root["path"];
        if (path.contains("closed"))
        {
            return {false, "path.closed must not be stored; closure is derived from endpoint ids"};
        }
        if (!path.contains("points") || !path["points"].is_object() ||
            !path.contains("segments") || !path["segments"].is_object() ||
            !path.contains("order") || !path["order"].is_array() || path["order"].empty())
        {
            return {false, "path must contain points, segments and non-empty order"};
        }

        TrackPathSpec spec;
        std::unordered_map<std::string, size_t> point_index;
        for (const auto& [point_id, item] : path["points"].items())
        {
            Vec3 point;
            if (!item.is_object() ||
                !TryReadDouble(item, "x", point.x) ||
                !TryReadDouble(item, "y", point.y))
            {
                return {false, "invalid path point: " + point_id};
            }
            if (item.contains("z") && !TryReadDouble(item, "z", point.z))
            {
                return {false, "invalid path point z: " + point_id};
            }
            point_index[point_id] = spec.points.size();
            spec.points.push_back(point);
        }

        std::string first_start_id;
        std::string last_end_id;
        for (size_t i = 0; i < path["order"].size(); ++i)
        {
            const auto& seg_id_json = path["order"][i];
            if (!seg_id_json.is_string())
            {
                return {false, "path.order entries must be segment id strings"};
            }
            const std::string seg_id = seg_id_json.get<std::string>();
            if (!path["segments"].contains(seg_id) || !path["segments"][seg_id].is_object())
            {
                return {false, "path.order references missing segment: " + seg_id};
            }
            const auto& seg = path["segments"][seg_id];
            const std::string seg_type = seg.value("type", "");
            if (!seg.contains("point_ids") || !seg["point_ids"].is_array())
            {
                return {false, "path segment missing point_ids: " + seg_id};
            }

            PathSegmentSpec segment;
            if (seg_type == "line")
            {
                segment.type = PathSegmentType::Line;
            }
            else if (seg_type == "arc")
            {
                segment.type = PathSegmentType::Arc;
            }
            else if (seg_type == "bezier")
            {
                segment.type = PathSegmentType::Bezier;
            }
            else
            {
                return {false, "unsupported path segment type: " + seg_type + " (" + seg_id + ")"};
            }

            const size_t count = seg["point_ids"].size();
            const bool count_ok =
                (segment.type == PathSegmentType::Line && count == 2) ||
                (segment.type == PathSegmentType::Arc && count == 3) ||
                (segment.type == PathSegmentType::Bezier && count >= 2);
            if (!count_ok)
            {
                return {false, "invalid point count for path segment: " + seg_id};
            }

            std::string start_id;
            std::string end_id;
            for (const auto& pid_json : seg["point_ids"])
            {
                if (!pid_json.is_string())
                {
                    return {false, "path segment point_ids must be strings: " + seg_id};
                }
                const std::string pid = pid_json.get<std::string>();
                const auto it = point_index.find(pid);
                if (it == point_index.end())
                {
                    return {false, "path segment references missing point: " + pid + " (" + seg_id + ")"};
                }
                if (start_id.empty())
                {
                    start_id = pid;
                }
                end_id = pid;
                segment.point_indices.push_back(it->second);
            }

            // 链式连续：前段终点 id == 后段起点 id
            if (!last_end_id.empty() && last_end_id != start_id)
            {
                return {false, "path.order adjacent segments not connected at: " + seg_id};
            }
            if (first_start_id.empty())
            {
                first_start_id = start_id;
            }
            last_end_id = end_id;
            spec.segments.push_back(std::move(segment));
        }

        spec.closed = (last_end_id == first_start_id);
        path_spec_ = std::move(spec);
        return {true, ""};
    }

    static ConeColor ResolveColorFromString(const std::string& color_raw)
    {
        std::string color = color_raw;
        for (char& ch : color)
        {
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }

        if (color == "red")
        {
            return ConeColor::Red;
        }
        if (color == "blue")
        {
            return ConeColor::Blue;
        }
        if (color == "yellow")
        {
            return ConeColor::Yellow;
        }
        return ConeColor::Unknown;
    }

    static void ResolveDimensionsFromSize(const std::string& size_raw, double& x, double& y, double& z)
    {
        std::string size = size_raw;
        for (char& ch : size)
        {
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }

        if (size == "big")
        {
            x = 0.35;
            y = 0.35;
            z = 0.7;
            return;
        }

        // 默认 small 尺寸。
        x = 0.2;
        y = 0.2;
        z = 0.5;
    }

    static bool TryReadDouble(const nlohmann::json& obj, const char* key, double& out)
    {
        if (!obj.contains(key) || !obj[key].is_number())
        {
            return false;
        }
        out = obj[key].get<double>();
        return true;
    }

    static bool TryParseTrackLocator(const std::string& locator, std::string& scope, std::string& track_id)
    {
        std::string normalized = locator;
        if (normalized.empty())
        {
            return false;
        }

        if (normalized.front() != '/')
        {
            scope = "default";
            track_id = normalized;
            return !track_id.empty();
        }

        const std::size_t second_slash = normalized.find('/', 1);
        if (second_slash == std::string::npos || second_slash == normalized.size() - 1)
        {
            return false;
        }

        if (normalized.find('/', second_slash + 1) != std::string::npos)
        {
            return false;
        }

        scope = normalized.substr(1, second_slash - 1);
        track_id = normalized.substr(second_slash + 1);
        return !scope.empty() && !track_id.empty();
    }

    // 各坐标系的数据缓存，下标为 static_cast<size_t>(Frame)。
    std::array<std::vector<ConeRecord>, 3> cones_by_frame_;
    std::array<std::vector<Vec3>, 3> mid_points_by_frame_;

    // 解析后的中线曲线（蓝图系；采样经 SampleCenterLine 按需进行）。
    TrackPathSpec path_spec_;

    // 坐标系变换（T_world<-track 当前恒等，见 Load 注释）。
    Transform t_world_track_;
    Transform t_world_map_;

    // 发车位姿（world 系，已按优先级裁决）与蓝图 start_pose。
    Pose start_pose_world_;
    Pose start_pose_track_;
    bool has_json_start_pose_ = false;

    // 建图/定位模式（launch.yaml track.track_mode）。
    TrackMode track_mode_ = TrackMode::TrackA;

    bool loaded_ = false;
};

} // namespace common
} // namespace hps
