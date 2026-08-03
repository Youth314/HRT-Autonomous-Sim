#pragma once

#include <cctype>
#include <optional>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

namespace hps
{
namespace common
{

// 发布模式：Timer（定时发布）/ Trigger（订阅回调触发发布）。
enum class PublishMode
{
    kTimer,
    kTrigger,
    kInvalid,
};

inline std::string ToString(PublishMode mode)
{
    switch (mode)
    {
        case PublishMode::kTimer:
            return "Timer";
        case PublishMode::kTrigger:
            return "Trigger";
        default:
            return "Invalid";
    }
}

// 大小写不敏感解析发布模式；无法识别返回 kInvalid（调用方负责回退）。
inline PublishMode ParsePublishMode(const std::string& publish_mode_raw)
{
    std::string mode = publish_mode_raw;
    for (char& ch : mode)
    {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (mode == "timer")
    {
        return PublishMode::kTimer;
    }
    if (mode == "trigger")
    {
        return PublishMode::kTrigger;
    }
    return PublishMode::kInvalid;
}

// 从指定包的 install/share 目录加载 YAML 配置文件（系统配置，见 CLAUDE.md 分类）。
// 失败时打日志并返回 std::nullopt，调用方决定回退策略。
inline std::optional<YAML::Node> LoadPackageYaml(
    rclcpp::Node* node, const std::string& package_name, const std::string& filename)
{
    std::string path;
    try
    {
        path = ament_index_cpp::get_package_share_directory(package_name) + "/config/" + filename;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(node->get_logger(), "package share not found for %s: %s",
            package_name.c_str(), e.what());
        return std::nullopt;
    }

    try
    {
        return YAML::LoadFile(path);
    }
    catch (const std::exception& e)
    {
        RCLCPP_WARN(node->get_logger(), "Failed to load %s (%s), using defaults.",
            path.c_str(), e.what());
        return std::nullopt;
    }
}

// publish_rate / publish_mode 参数的声明 + 校验 + 回退（与 launch 传入的 parameters 兼容）。
struct PublishParams
{
    int rate_hz = 10;                       // 发布频率（Hz）
    PublishMode mode = PublishMode::kTimer; // 发布模式
};

inline PublishParams DeclarePublishParams(rclcpp::Node* node)
{
    node->declare_parameter<int>("publish_rate", 10);
    node->declare_parameter<std::string>("publish_mode", "Timer");

    PublishParams params;
    params.rate_hz = node->get_parameter("publish_rate").as_int();
    params.mode = ParsePublishMode(node->get_parameter("publish_mode").as_string());

    if (params.rate_hz <= 0)
    {
        RCLCPP_WARN(node->get_logger(), "Invalid publish_rate=%d, fallback to 10 Hz.", params.rate_hz);
        params.rate_hz = 10;
    }
    if (params.mode == PublishMode::kInvalid)
    {
        RCLCPP_WARN(node->get_logger(), "Invalid publish_mode, fallback to Timer.");
        params.mode = PublishMode::kTimer;
    }

    RCLCPP_INFO(node->get_logger(), "Using publish_mode=%s, publish_rate=%d Hz.",
        ToString(params.mode).c_str(), params.rate_hz);
    return params;
}

} // namespace common
} // namespace hps
