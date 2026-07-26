#pragma once

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <cmath>
#include <cctype>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include "hps_core/common/MapTypes.hpp"

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

namespace hps
{
namespace common
{

// 读取整图 JSON 并将桩桶数据缓存到内存。
// 该类只负责数据装载与存储，不负责发布或业务流程控制。
class MapLoader
{
public:
    using ConeRecord = hps::common::ConeRecord;

    // 按项目约定读取整图：
    // 1) 从 HPS_CONFIG_DIR/launch.yaml 读取 track.name
    // 2) 从 hps_description/tracks/<scope>/<trackId>.track.json 读取整图
    std::pair<bool, std::string> LoadFromTrackConfig()
    {
        const char* config_dir_env = std::getenv("HPS_CONFIG_DIR");
        if (config_dir_env == nullptr)
        {
            return {false, "HPS_CONFIG_DIR is not set"};
        }

        const std::string launch_yaml_path = std::string(config_dir_env) + "/launch.yaml";
        YAML::Node launch_config;
        try
        {
            launch_config = YAML::LoadFile(launch_yaml_path);
        }
        catch (const std::exception& e)
        {
            return {false, "failed to load launch.yaml: " + std::string(e.what())};
        }

        if (!launch_config["track"] || !launch_config["track"]["name"])
        {
            return {false, "launch.yaml missing key: track.name"};
        }

        const std::string track_name = launch_config["track"]["name"].as<std::string>();

        std::string track_scope = "default";
        std::string track_id = track_name;
        if (!TryParseTrackLocator(track_name, track_scope, track_id))
        {
            return {false, "invalid track.name format, expected /{scope}/{trackId} or plain trackId: " + track_name};
        }

        const std::string package_share = ament_index_cpp::get_package_share_directory("hps_description");
        const std::string track_json_path = package_share + "/tracks/" + track_scope + "/" + track_id + ".track.json";
        return LoadFromFile(track_json_path);
    }

    // 加载 JSON 文件。成功返回 {true, ""}，失败返回 {false, 错误信息}。
    // 当前按 hps_description/tracks/<scope>/*.track.json 的现有格式解析：
    // {
    //   "cones": [
    //     {
    //       "name": "cone_001",
    //       "color": "blue",
    //       "size": "small",
    //       "x": -1.637,
    //       "y": 0.0,
    //       "z": 0.0,
    //       "roll": 0.0,
    //       "pitch": 0.0,
    //       "yaw": 0.0
    //     }
    //   ]
    // }
    std::pair<bool, std::string> LoadFromFile(const std::string& json_path)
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
            cone.name = item.value("name", "");

            const std::string color = item.value("color", "");
            cone.color = ResolveColorFromString(color);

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

            // RPY -> 四元数（ZYX 顺序），手动计算以保持本文件零 ROS/tf2 依赖。
            const double cr = std::cos(roll * 0.5);
            const double sr = std::sin(roll * 0.5);
            const double cp = std::cos(pitch * 0.5);
            const double sp = std::sin(pitch * 0.5);
            const double cy = std::cos(yaw * 0.5);
            const double sy = std::sin(yaw * 0.5);
            cone.pose.orientation.w = cr * cp * cy + sr * sp * sy;
            cone.pose.orientation.x = sr * cp * cy - cr * sp * sy;
            cone.pose.orientation.y = cr * sp * cy + sr * cp * sy;
            cone.pose.orientation.z = cr * cp * sy - sr * sp * cy;

            const std::string size = item.value("size", "small");
            ResolveDimensionsFromSize(size, cone.size.x, cone.size.y, cone.size.z);

            loaded.push_back(cone);
        }

        cones_ = std::move(loaded);
        return {true, ""};
    }

    void Clear()
    {
        cones_.clear();
    }

    const std::vector<ConeRecord>& GetCones() const
    {
        return cones_;
    }

private:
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

    std::vector<ConeRecord> cones_;
};

} // namespace common
} // namespace hps
