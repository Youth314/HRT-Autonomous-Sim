#include "has_core/topics/RandomizeStartPoseNode.h"

#include <yaml-cpp/yaml.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <sstream>
#include <utility>

#include "has_core/common/LaunchConfig.hpp"
#include "has_core/common/NoiseModel.hpp"
#include "has_core/common/TrackProvider.hpp"

namespace has
{
namespace
{

// 采样范围（系统配置 has_core/config/start_pose_random.yaml），缺省值兜底。
struct Ranges
{
    double lateral_min = -1.5;
    double lateral_max = 1.5;
    double longitudinal_min = -1.0;
    double longitudinal_max = 1.0;
    double yaw_min = -0.2;
    double yaw_max = 0.2;
};

// 读取采样范围系统配置；文件缺失/字段缺失时使用默认值，不视为错误。
Ranges LoadRanges()
{
    Ranges ranges;
    try
    {
        const std::string path =
            ament_index_cpp::get_package_share_directory("has_core") +
            "/config/start_pose_random.yaml";
        const YAML::Node root = YAML::LoadFile(path);
        const auto read_pair = [&root](const char* key, double& lo, double& hi) {
            const YAML::Node node = root[key];
            if (node && node.IsSequence() && node.size() == 2)
            {
                lo = node[0].as<double>();
                hi = node[1].as<double>();
            }
        };
        read_pair("lateral_range", ranges.lateral_min, ranges.lateral_max);
        read_pair("longitudinal_range", ranges.longitudinal_min, ranges.longitudinal_max);
        read_pair("yaw_range", ranges.yaw_min, ranges.yaw_max);
    }
    catch (const std::exception& e)
    {
        RCLCPP_WARN(rclcpp::get_logger("randomize_start_pose_node"),
                    "Failed to load start_pose_random.yaml, using defaults: %s", e.what());
    }
    return ranges;
}

// 覆写 launch.yaml 的 track.start_pose 为给定欧拉位姿；失败返回 false 并给出原因。
bool WriteStartPose(const std::string& path, double x, double y, double z,
                    double roll, double pitch, double yaw, std::string& error)
{
    try
    {
        YAML::Node root = YAML::LoadFile(path);
        if (!root["track"])
        {
            root["track"] = YAML::Node(YAML::NodeType::Map);
        }
        YAML::Node track = root["track"];
        if (!track["start_pose"])
        {
            track["start_pose"] = YAML::Node(YAML::NodeType::Map);
        }
        YAML::Node start_pose = track["start_pose"];
        start_pose["x"] = x;
        start_pose["y"] = y;
        start_pose["z"] = z;
        start_pose["roll"] = roll;
        start_pose["pitch"] = pitch;
        start_pose["yaw"] = yaw;

        // 原子写：先写临时文件再 rename，避免并发读（RESET 触发的各节点
        // TrackProvider 重读）读到半写文件，也避免进程中断损坏 launch.yaml。
        const std::string tmp_path = path + ".tmp";
        std::ofstream out(tmp_path);
        if (!out.is_open())
        {
            error = "failed to open " + tmp_path + " for writing";
            return false;
        }
        out << root;
        out.close();
        if (out.fail())
        {
            error = "failed to write " + tmp_path;
            return false;
        }
        if (std::rename(tmp_path.c_str(), path.c_str()) != 0)
        {
            error = "failed to rename " + tmp_path + " to " + path;
            return false;
        }
        return true;
    }
    catch (const std::exception& e)
    {
        error = "failed to write " + path + ": " + std::string(e.what());
        return false;
    }
}

} // namespace

RandomizeStartPoseNode::RandomizeStartPoseNode() : common::ManagedNode("randomize_start_pose_node")
{
    this->declare_parameter<bool>("randomize_on_start", false);
    service_ = this->create_service<std_srvs::srv::Trigger>(
        "/randomize_start_pose",
        std::bind(&RandomizeStartPoseNode::OnRandomize, this,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    RCLCPP_INFO(this->get_logger(), "Service available at /randomize_start_pose");
    reset_service_ = this->create_service<std_srvs::srv::Trigger>(
        "/reset_start_pose",
        std::bind(&RandomizeStartPoseNode::OnReset, this,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    RCLCPP_INFO(this->get_logger(), "Service available at /reset_start_pose");
}

void RandomizeStartPoseNode::OnStart()
{
    if (!this->get_parameter("randomize_on_start").as_bool())
    {
        return;
    }
    // 一次性模式：启动即随机化并覆写 launch.yaml，随后延迟优雅退出
    // （headless agent 单命令用）。延迟 shutdown 让 spin 正常进入后再退出，
    // 避免 spin 前直接 rclcpp::shutdown() 导致 guard condition 失效崩溃。
    const auto [ok, message] = this->RandomizeStartPose();
    RCLCPP_INFO(this->get_logger(), "[once] %s", message.c_str());
    if (!ok)
    {
        RCLCPP_ERROR(this->get_logger(), "[once] 随机化失败，保留原始 start_pose。");
    }
    once_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        []() { rclcpp::shutdown(); });
}

void RandomizeStartPoseNode::OnRandomize(
    const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    const auto [ok, message] = this->RandomizeStartPose();
    response->success = ok;
    response->message = message;
}

void RandomizeStartPoseNode::OnReset(
    const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    const auto [ok, message] = this->ResetStartPose();
    response->success = ok;
    response->message = message;
}

std::pair<bool, std::string> RandomizeStartPoseNode::RandomizeStartPose()
{
    // 1. 基准位姿：track.json 蓝图 start_pose（稳定基准，不随上次随机结果漂移）。
    common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok)
    {
        return {false, "TrackProvider load failed: " + error};
    }
    if (!track_provider.HasBlueprintStartPose())
    {
        return {false, "track.json missing start_pose (blueprint)"};
    }

    const common::Pose base = track_provider.GetBlueprintStartPose(common::Frame::World);
    double base_roll = 0.0;
    double base_pitch = 0.0;
    double base_yaw = 0.0;
    common::RPYFromQuat(base.orientation, base_roll, base_pitch, base_yaw);

    // 2. 采样范围与随机种子。
    const Ranges ranges = LoadRanges();
    int seed = -1;
    {
        common::LaunchConfig launch;
        if (launch.Load().first)
        {
            seed = launch.ValueOr<int>({"track", "start_pose_random", "seed"}, -1);
        }
    }

    common::SeedableUniform rng(seed >= 0 ? std::optional<uint32_t>(static_cast<uint32_t>(seed))
                                          : std::nullopt);
    const double lateral = rng.SampleRange(ranges.lateral_min, ranges.lateral_max);
    const double longitudinal = rng.SampleRange(ranges.longitudinal_min, ranges.longitudinal_max);
    const double dyaw = rng.SampleRange(ranges.yaw_min, ranges.yaw_max);

    // 3. 车体系偏移 → world 系（车头为 +x：longitudinal 沿车头、lateral 垂直车头，正左）。
    const double new_x = base.position.x + longitudinal * std::cos(base_yaw) - lateral * std::sin(base_yaw);
    const double new_y = base.position.y + longitudinal * std::sin(base_yaw) + lateral * std::cos(base_yaw);
    const double new_yaw = base_yaw + dyaw;

    // 4. 覆写 launch.yaml 的 track.start_pose。
    const char* config_dir = std::getenv("HAS_CONFIG_DIR");
    if (config_dir == nullptr)
    {
        return {false, "HAS_CONFIG_DIR is not set"};
    }
    std::string write_error;
    if (!WriteStartPose(std::string(config_dir) + "/launch.yaml",
                        new_x, new_y, base.position.z, base_roll, base_pitch, new_yaw, write_error))
    {
        return {false, write_error};
    }

    std::ostringstream ss;
    ss << "x=" << new_x << " y=" << new_y << " z=" << base.position.z
       << " roll=" << base_roll << " pitch=" << base_pitch << " yaw=" << new_yaw
       << " seed=" << seed;
    RCLCPP_INFO(this->get_logger(), "Randomized start_pose written to launch.yaml: %s",
                ss.str().c_str());
    return {true, ss.str()};
}

std::pair<bool, std::string> RandomizeStartPoseNode::ResetStartPose()
{
    // 复位：以 track.json 蓝图 start_pose 为真实值覆写 launch.yaml 的 track.start_pose。
    common::TrackProvider track_provider;
    const auto [ok, error] = track_provider.Load();
    if (!ok)
    {
        return {false, "TrackProvider load failed: " + error};
    }
    if (!track_provider.HasBlueprintStartPose())
    {
        return {false, "track.json missing start_pose (blueprint)"};
    }

    const common::Pose base = track_provider.GetBlueprintStartPose(common::Frame::World);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    common::RPYFromQuat(base.orientation, roll, pitch, yaw);

    const char* config_dir = std::getenv("HAS_CONFIG_DIR");
    if (config_dir == nullptr)
    {
        return {false, "HAS_CONFIG_DIR is not set"};
    }
    std::string write_error;
    if (!WriteStartPose(std::string(config_dir) + "/launch.yaml",
                        base.position.x, base.position.y, base.position.z,
                        roll, pitch, yaw, write_error))
    {
        return {false, write_error};
    }

    std::ostringstream ss;
    ss << "x=" << base.position.x << " y=" << base.position.y << " z=" << base.position.z
       << " roll=" << roll << " pitch=" << pitch << " yaw=" << yaw;
    RCLCPP_INFO(this->get_logger(), "start_pose reset to blueprint and written to launch.yaml: %s",
                ss.str().c_str());
    return {true, ss.str()};
}

} // namespace has
