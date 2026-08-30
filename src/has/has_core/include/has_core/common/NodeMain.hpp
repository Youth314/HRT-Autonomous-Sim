#pragma once

#include <memory>
#include <utility>

#include "has_core/common/ManagedNode.hpp"

namespace has
{
namespace common
{

// 统一的节点入口模板，替代逐字重复的 *Main.cpp：
//   rclcpp::init -> 构造节点 -> Start() -> spin -> Stop() -> rclcpp::shutdown。
// 迁移后的用法（app/CurrentPosePubNodeMain.cpp）：
//   int main(int argc, char *argv[]) {
//       return has::common::RunNode<has::CurrentPosePubNode>(argc, argv);
//   }
// NodeT 需继承 ManagedNode（否则没有 Start()/Stop()，编译期即报错）。
template <typename NodeT, typename... Args>
int RunNode(int argc, char* argv[], Args&&... args)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NodeT>(std::forward<Args>(args)...);
    node->Start();
    rclcpp::spin(node);
    node->Stop();
    rclcpp::shutdown();
    return 0;
}

} // namespace common
} // namespace has
