# 新增话题节点指南

本文档记录在 has_core 中新增一个**可配置话题发布节点**的完整流程。该流程高度同质化，按本文逐步执行即可，以 `final_waypoints_pub_node`（话题 `/final_waypoints`）为已落地范例。

前置阅读：节点生命周期设计见 [节点生命周期与受控关闭设计](../design/managed-node-lifecycle.md)；launch 整体结构与关闭方式见 [启动链路指南](launch-chain.md)。

## 概念：可配置话题节点 vs 常开节点

- **可配置话题节点**（绝大多数）：发布 ROS 话题，由 `launch.yaml` 的 `ros_topics.<topic>.enabled` 开关控制，rqt 配置页显示为「启用 | 话题名 | 频率 | 配置」列表行。例：`current_pose_pub_node`、`final_waypoints_pub_node`。
- **常开节点**：无话题开关，直接在 `generate_launch_description()` 中启动。例：`racecar_state_node`、`command_sub_node`。
- **订阅类节点**（非发布话题）：用顶层复选框而非 `ros_topics` 列表。例：`planning_simulator_node`（`WIDGET_SPECS`）。

## 步骤

### 1. 节点实现

- 继承 `has::common::ManagedNode`（`src/has/has_core/include/has_core/common/ManagedNode.hpp`），构造函数里创建发布/订阅/定时器；需要清理逻辑时覆写 `OnStop()`。
- 发布频率与话题名统一按 ROS 参数声明（launch 传入，供 GUI/launch.yaml 覆盖），经基类辅助方法声明 + 校验：

  ```cpp
  publish_rate_hz_ = DeclarePublishRate();          // publish_rate 参数，<=0 回退 10 Hz
  topic_name_ = DeclareTopicName("/your_topic");    // topic_name 参数
  ```

- 深度配置放包内系统配置（见步骤 2），经基类 `LoadPackageYaml()` 只读加载：

  ```cpp
  auto config_opt = LoadPackageYaml("has_core", "your_node.yaml");
  if (!config_opt) { /* 失败回退或 fail-fast */ }
  const YAML::Node config = *config_opt;
  ```
- Main 文件缩成一行（见 `src/has/has_core/app/FinalWaypointsPubNodeMain.cpp`）：

  ```cpp
  return has::common::RunNode<has::FinalWaypointsPubNode>(argc, argv);
  ```

### 2. 系统配置

- 在 `src/has/has_core/config/` 新增 `<node>.yaml`（如 `final_waypoints_pub.yaml`），节点经基类
  `LoadPackageYaml("has_core", "<node>.yaml")` 从 package-share 只读加载。`config/` 目录整体 install，
  无需改 CMake install 段。跨包读取（如 `has_description`）只需改第一个参数。

### 3. CMake 注册

`src/has/has_core/CMakeLists.txt` 新增 executable：

```cmake
add_executable(your_node
  app/YourNodeMain.cpp
  src/topics/YourNode.cpp
)
target_include_directories(your_node PUBLIC include)
target_link_libraries(your_node yaml-cpp)   # ManagedNode::LoadPackageYaml 返回 YAML::Node
ament_target_dependencies(your_node
  ament_index_cpp rclcpp std_srvs           # ManagedNode（~/shutdown + LoadPackageYaml）用
  autoware_msgs geometry_msgs nav_msgs      # 按实际话题类型增减
  nlohmann_json yaml-cpp
)
install(TARGETS your_node DESTINATION lib/${PROJECT_NAME})
```

`std_srvs` 与 `ament_index_cpp` 是 ManagedNode（`~/shutdown` 服务 + `LoadPackageYaml` 定位 package-share）的硬性依赖，由基类内部使用，节点代码无需自行调用。

### 4. launch 注册

`src/has/has_core/launch/has_core.launch.py` 的 `build_config_dependent_actions` 中，按 `ros_topics.<topic>.enabled` 门控启动并传入参数：

```python
# your_node
if bool(get_config_value('ros_topics./your_topic.enabled', False)):
    actions.append(
        Node(
            package='has_core',
            executable='your_node',
            name='your_node',
            parameters=[{
                'publish_rate': get_config_value('ros_topics./your_topic.pub_rate', 10),
                'topic_name': get_config_value('ros_topics./your_topic.topic_name', '/your_topic'),
            }],
            output='screen'
        )
    )
```

常开节点则直接加在 `generate_launch_description()` 的 `ld.add_action(...)`。

### 5. rqt 注册

`src/has/has_rqt/has_rqt_launch/has_rqt_launch/config_specs.py` 的 `TOPIC_SPECS` 加一行：

```python
TopicSpec('/your_topic', default_rate=10, config_file='your_node.yaml'),
```

- 列表行（`list_row=True`，默认）：rqt 配置页的 `TopicListWidget` 由 `config_controller.py` 按 `TOPIC_SPECS` **动态构建**，无需改 `.ui`，也无需跑 `ui2py.py`。「配置」按钮直接打开 `has_core/config/<config_file>`。
- 独立复选框（`list_row=False, prefix=...`）：需在 `resource/has_launch.ui` 拖入 `QCheckBox` 后跑 `tools/ui2py.py` 重新生成 `ui/has_launch_ui.py`。

### 6. 配置默认值

- `src/has/has_rqt/has_rqt_launch/config/start.yaml`：GUI 默认值。新话题按需设 `enabled`（如 `final_waypoints` 设 `true` 保持仿真开箱即用），并写 `topic_name`/`pub_rate`。
- `${HAS_CONFIG_DIR}/launch.yaml`：实际运行配置（gitignore 的用户配置）。`has run --gui false` 直接读它，需手工补同结构条目，否则该话题节点不会启动。

### 7. 文档

- 新节点在本文档「已落地范例」可留一行示例；若流程本身有变化，同步更新本文。
- 在 `.agents/docs/README.md` 的指南索引补充/修正链接。

## 已落地范例

- `final_waypoints_pub_node` → 话题 `/final_waypoints`，`config/final_waypoints_pub.yaml`，`TopicSpec('/final_waypoints', default_rate=10, config_file='final_waypoints_pub.yaml')`。
