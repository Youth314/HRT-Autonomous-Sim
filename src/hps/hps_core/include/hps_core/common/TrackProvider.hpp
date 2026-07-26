#pragma once

#include <array>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

#include "hps_core/common/LaunchConfig.hpp"
#include "hps_core/common/MapTypes.hpp"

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

        // 兜底告警：构建产物 YAML 比 JSON 旧说明改了蓝图没有重新 hps build，
        // Gazebo 世界（吃 YAML）与本类提供的数据（吃 JSON）可能已经错位。
        WarnIfYamlStale(package_share, track_scope, track_id);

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

        t_world_map_ = TransformFromPose(start_pose_world_);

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

        // mid_points（可选）。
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

        return {true, ""};
    }

    // 比较蓝图 JSON 与构建产物 YAML 的修改时间，YAML 过期时打印醒目告警。
    static void WarnIfYamlStale(const std::string& package_share,
                                const std::string& track_scope,
                                const std::string& track_id)
    {
        namespace fs = std::filesystem;
        const fs::path json_path = fs::path(package_share) / "tracks" / track_scope / (track_id + ".track.json");
        const fs::path yaml_path = fs::path(package_share) / "tracks" / track_scope / (track_id + ".yaml");

        std::error_code ec;
        const auto json_time = fs::last_write_time(json_path, ec);
        if (ec)
        {
            return;
        }
        const auto yaml_time = fs::last_write_time(yaml_path, ec);
        if (ec || yaml_time < json_time)
        {
            std::cerr << "[TrackProvider][WARN] track YAML artifact is missing or older than "
                      << json_path.filename().string()
                      << "; Gazebo world may be out of sync with track data. Run `hps build`."
                      << std::endl;
        }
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

    // 坐标系变换（T_world<-track 当前恒等，见 Load 注释）。
    Transform t_world_track_;
    Transform t_world_map_;

    // 发车位姿（world 系，已按优先级裁决）与蓝图 start_pose。
    Pose start_pose_world_;
    Pose start_pose_track_;
    bool has_json_start_pose_ = false;

    bool loaded_ = false;
};

} // namespace common
} // namespace hps
