# 碰撞调试指南

调试碰撞体（collision）与接触（contact）相关问题的方法汇总。适用于 Gazebo Fortress（ign-gazebo6）。

## 1. 查看碰撞体形状

### GUI 手动方式

Gazebo GUI 中，在实体树或场景里**右键模型 → View → Collisions**，以橙色半透明渲染该模型的碰撞几何。显示的是**物理引擎实际使用的碰撞体**（ground truth），不依赖任何配置，最适合排查"配置与实际不一致"类问题。

### 底层机制与自动化入口

右键菜单实际调用的是 GUI 进程内 `VisualizationCapabilities` 插件注册的 transport 服务族（已从二进制符号确认，签名均为 `StringMsg → Boolean`，请求内容为实体名）：

```
/gui/view/collisions   /gui/view/transparent   /gui/view/wireframes
/gui/view/com          /gui/view/inertia       /gui/view/joints
/gui/view/frames
```

命令行触发示例（GUI 启动后执行）：

```bash
ign service -s /gui/view/collisions \
  --reqtype ignition.msgs.StringMsg --reptype ignition.msgs.Boolean \
  --timeout 2000 --req 'data: "racecar"'
```

待实测的不确定点：调用语义是 toggle 还是幂等"设为显示"；是否支持传 world 名批量开启；`VisualizationCapabilities` 是否有"启动即显示"的配置项。

### 无 GUI 方式

```bash
ign model --list                 # 列出所有模型
ign model -m <模型名>            # 打印模型的 link/collision/惯性参数
ign model -m <模型名> -p         # 仅打印位姿
```

## 2. 查看接触点

GUI 插件目录（`/usr/lib/x86_64-linux-gnu/ign-gazebo-6/plugins/gui/`）中有官方插件 **`libVisualizeContacts.so`**，可在接触发生位置实时绘制标记。前提是 world 已加载 `contact-system`（本项目 `base.sdf.xacro` 已加载）。可通过 world SDF 的 `<gui>` 段加载该插件；也可把 gui.config 纳入项目管理，用 `gz sim --gui-config <文件>` 显式指定（默认路径 `~/.ignition/gazebo/6/gui.config`）。

原始接触数据也可直接订阅（contact sensor 的 scoped 话题，注意 Fortress 会忽略 `<sensor><topic>` 覆盖，实际话题始终为默认路径）：

```bash
ign topic -l | grep contact      # 找到实际话题名
ign topic -e -t /world/default_world/model/racecar/link/chassis/sensor/cone_contact_sensor/contact
```

## 3. headless 复现测试套路

排查物理/传感器问题时，headless（无 GUI）复现比整套 `has run` 快得多且结论确定。完整流程：

```bash
# 1. 环境（模型解析路径由 has_description/package.xml 的 <gazebo_ros gazebo_model_path>
#    导出，ros_gz_sim 的 launch 会注入；headless 手动跑时需要自己设置）
source /opt/ros/humble/setup.bash && source install/setup.bash
export IGN_GAZEBO_RESOURCE_PATH="$PWD/install/has_description/share/has_description/models"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$PWD/install/has_gazebo/lib:$LD_LIBRARY_PATH"
export HAS_WS_PATH="$PWD" HAS_CONFIG_DIR="$PWD/.config"   # RacecarCorePlugin 读 launch.yaml 需要

# 2. 起 server（-s 无 GUI，-r 自动开始仿真；world 用上次 has run 生成的产物）
ign gazebo -s -r .sim_log/generated_world.sdf &

# 3. 生成并 spawn 车辆（与 load_racecar.launch.py 等价）
xacro install/has_description/share/has_description/xacro/racecar/racecar.sdf.xacro \
  config_file:=$PWD/install/has_description/share/has_description/config/racecar.yaml > /tmp/racecar.sdf
ros2 run ros_gz_sim create -world default_world -file /tmp/racecar.sdf -name racecar -z 0.24

# 4. 制造受控碰撞：直接把锥桶挪到车底（比驱动车辆简单得多）
ign service -s /world/default_world/set_pose \
  --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean --timeout 3000 \
  --req 'name: "cone_L_001", position: {x: 7.196, y: -0.36, z: 0.0}'

# 5. 观察
ign topic -e -t /sim/cone_collision          # 碰撞事件
ign topic -e -t /world/default_world/stats -n 1   # real_time_factor（RTF，实时率）
```

注意事项：

- `/gui/view/*` 服务只存在于 GUI 进程，headless 下没有。
- 性能问题先看 RTF：`stats` 话题里 `real_time_factor` 低于 1 说明物理算不过来（曾出现 196 个动态锥桶将 RTF 拖至 0.095 的案例，见[设计记录](../design/cone-collision-detection.md)）。
- 车辆重置链路的事件可手动注入以测试订阅方：`ign topic -t /sim/racecar_event -m ignition.msgs.StringMsg -p 'data: "INITIALIZED"'`。
