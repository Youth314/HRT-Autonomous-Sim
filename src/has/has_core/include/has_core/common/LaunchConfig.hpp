#pragma once

#include <cstdlib>
#include <initializer_list>
#include <string>
#include <utility>

#include <yaml-cpp/yaml.h>

namespace has
{
namespace common
{

// 启动配置（${HAS_CONFIG_DIR}/launch.yaml）的统一解析入口。
// 职责：路径定位 + 解析 + 类型安全取值；不理解任何字段的业务语义。
// 需要读取启动配置的 C++ 代码应经由本类，不要各自拼路径/裸解析 YAML。
class LaunchConfig
{
public:
    // 定位并解析 launch.yaml。成功返回 {true, ""}，失败返回 {false, 错误信息}。
    std::pair<bool, std::string> Load()
    {
        const char* config_dir_env = std::getenv("HAS_CONFIG_DIR");
        if (config_dir_env == nullptr)
        {
            return {false, "HAS_CONFIG_DIR is not set"};
        }

        const std::string launch_yaml_path = std::string(config_dir_env) + "/launch.yaml";
        try
        {
            root_ = YAML::LoadFile(launch_yaml_path);
        }
        catch (const std::exception& e)
        {
            return {false, "failed to load " + launch_yaml_path + ": " + std::string(e.what())};
        }

        loaded_ = true;
        return {true, ""};
    }

    bool IsLoaded() const
    {
        return loaded_;
    }

    // 按路径判断嵌套键是否存在，例如 Has({"track", "start_pose"})。
    bool Has(std::initializer_list<const char*> path) const
    {
        return Resolve(path).IsDefined();
    }

    // 按路径取值，键不存在或类型不符时返回 fallback，例如
    // ValueOr<std::string>({"track", "name"}, "")。
    template <typename T>
    T ValueOr(std::initializer_list<const char*> path, const T& fallback) const
    {
        const YAML::Node node = Resolve(path);
        if (!node.IsDefined())
        {
            return fallback;
        }
        try
        {
            return node.as<T>();
        }
        catch (const std::exception&)
        {
            return fallback;
        }
    }

    // 按路径取子节点（供需要遍历结构的调用方使用）；不存在时返回未定义节点。
    YAML::Node Resolve(std::initializer_list<const char*> path) const
    {
        YAML::Node node = YAML::Clone(root_);
        for (const char* key : path)
        {
            if (!node.IsDefined() || !node.IsMap() || !node[key])
            {
                return YAML::Node(YAML::NodeType::Undefined);
            }
            node = node[key];
        }
        return node;
    }

private:
    YAML::Node root_;
    bool loaded_ = false;
};

} // namespace common
} // namespace has
