#pragma once

#include <algorithm>
#include <cctype>
#include <string>

#include <yaml-cpp/yaml.h>

namespace hps
{
namespace common
{

// 输出延迟配置（各节点 config/<node>.yaml 的 delay 段；纯解析，不涉及文件 IO）。
// 语义：延迟 = 送达时参考 sim 时间 − 消息 header.stamp（只延送达、不改写时间戳）。
struct DelayConfig
{
    std::string mode = "none"; // none=关闭；fixed=固定延迟
    double fixed_ms = 0.0;     // 固定延迟时长（毫秒）

    // 生效延迟（秒）；0 表示直通（同 tick 即发，行为透明）。
    double delay_s() const
    {
        return mode == "fixed" ? std::max(0.0, fixed_ms) / 1000.0 : 0.0;
    }
};

// 从已加载的 YAML 根节点解析 delay 段；缺失/非法模式回退 none。
inline DelayConfig ParseDelayConfig(const YAML::Node& root)
{
    DelayConfig cfg;
    const YAML::Node delay = root["delay"];
    if (!delay.IsDefined() || !delay.IsMap())
    {
        return cfg;
    }
    if (delay["mode"])
    {
        std::string mode = delay["mode"].as<std::string>();
        for (char& ch : mode)
        {
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }
        cfg.mode = (mode == "fixed") ? "fixed" : "none";
    }
    if (delay["fixed_ms"])
    {
        cfg.fixed_ms = std::max(0.0, delay["fixed_ms"].as<double>());
    }
    return cfg;
}

} // namespace common
} // namespace hps
