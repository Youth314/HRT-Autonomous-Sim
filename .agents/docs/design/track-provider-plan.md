# 设计与实施计划：TrackProvider（赛道信息统一门面）

- 状态：实施中（2026-07 起）
- 前置讨论：[锥桶碰撞检测设计](cone-collision-detection.md)、[新老仿真功能对比](legacy-sim-comparison.md)
- 目标：track.json 作为赛道唯一信源；所有 C++ 运行时代码**不得自行读取**赛道/坐标系信息，统一经 TrackProvider（现 `MapLoader` 升级而来）按需获取。

## 1. 核心模型：三坐标系、两变换

```
track 系（蓝图系）：track.json 内的坐标，永远纯净，与摆放无关
   │  T_world←track   摆放变换（placement，来自 launch.yaml，默认单位阵；
   │                   未来"赛道整体偏移/旋转"功能即修改它）
world 系（Gazebo 系）：物理世界坐标
   │  T_world←map     由发车位姿导出（map 系锚定在车辆起点，SLAM 惯例）
map 系（算法系）：算法看到的坐标
```

## 2. 目标 API 形态

```cpp
TrackProvider
  输入:  track.json（蓝图） + launch.yaml（track.name / placement / start_pose 覆盖）
  内部:  T_world←track、start_pose_world、T_world←map（加载时算一次并缓存）
  API :  GetCones(Frame)            // Frame::Track | World | Map
         GetStartPose(Frame)
         GetMidPoints(Frame)
         GetTransform(Frame from, Frame to)
         GetConeNames()             // 供碰撞检测做启动时实体绑定
```

## 3. 已定设计决策

| 决策 | 结论 | 理由 |
|---|---|---|
| 锥桶识别 | 数据驱动：启动时按 `GetConeNames()` 在 ECM 解析实体 ID 并缓存，运行时按 **ID 集合成员判定**；名字仅用于启动绑定 | 类型权威来自蓝图；免疫命名约定破坏；绑定失败即暴露 JSON/world 错位。`cone_` 前缀匹配与 SDF `<type>` 标签退役（后者 ECM 不可读，属死路） |
| start_pose 优先级 | 默认 = JSON start_pose 经摆放变换；launch.yaml 中存在该字段视为**用户显式覆盖** | 消除"缓存还是覆盖"歧义 |
| 错误策略 | 赛道加载失败 = 节点启动失败（fail-fast） | 感知真值节点带空地图静默运行是最危险状态 |
| 类型层去 ROS 化 | `ConeRecord` 等核心类型用纯 POD，ROS 消息转换放独立头文件 | 避免 has_gazebo 依赖 has_core 时拖入 rclcpp 全家桶 |
| 跨包方案 | has_gazebo 直接依赖 has_core（不另抽公共包） | 依赖方向"Gazebo 层→核心层"架构上顺；仅一个跨包需求，抽包过度设计 |
| Python 侧 | 不纳入（xacro/rqt/launch 继续自行读 YAML） | Python 解析本身简洁；placement"单一参数源"靠共读 launch.yaml 保证 |
| launch.yaml 解析 | 独立 `LaunchConfig` 工具类（路径定位 + 类型安全取值），TrackProvider 是其调用方之一 | 客户不只 track（如 RacecarCorePlugin 的 control_snapshot） |
| mask 噪声层 | 远期；作用于**蓝图系、变换之前**，消费端显式申请，seed 可复现 | 各坐标系拿到自洽的同一份扰动；真值消费者不受污染 |

## 4. 分期实施

- [x] **第 1 期：ConeRecord 去 ROS 化强化（纯重构，无行为变化）** ✅ 2026-07-26
  - `ConeRecord` 改纯 POD：补 `name`；`label` 裸 int → `enum class ConeColor`；位姿/尺寸用 POD 结构
  - ROS 消息转换函数收敛到独立头（保留 red=0/blue=1/yellow=2/unknown=100 的对外 label 值约定）
  - 迁移现有 3 个消费者（SenseConeBBox、LidarOutput、GlobalMapMarker）
  - 实现记录：POD 几何类型（`Vec3`/`Quaternion`/`Pose`）字段布局刻意镜像 geometry_msgs，
    使按分量访问的代码（噪声管线、tf2 运算）零改动，仅整体赋值给消息的边界处经
    `MapTypesRos.hpp` 的 `ToRosPose`/`ToRosVector3` 转换；`ConeColor` 枚举值直接取
    对外 label 数值（`LabelOf()` 即 cast）；`MapLoader` 顺带去除 tf2 依赖（RPY→四元数手算）
- [x] **第 2 期：LaunchConfig 工具类 + TrackProvider 坐标系 API** ✅ 2026-07-26
  - `MapLoader` 更名 `TrackProvider`；实现 Frame 化接口与变换缓存（placement 先恒等，接口预留）
  - fail-fast 错误策略落地；包内 `README.md` 写 API 契约（坐标系定义、优先级、错误策略）
  - 实现记录：四元数/刚体变换运算以零依赖形式放入 MapTypes（QuatMultiply/Compose/Inverse/Apply 等）；
    各坐标系锥桶/中线在 Load 时一次性缓存（GetCones 返回引用零拷贝）；
    JSON start_pose 与 mid_points 解析落地；三个既有消费者已切到 `Load()` + `GetCones(Frame::World)`
- [x] **第 3 期：消费者迁移** ✅ 2026-07-26
  - 4 处 start_pose 手写解析收编（GlobalMapMarkerNode、PlanningSimulatorNode、TFPubNode、RacecarCorePlugin）
  - has_gazebo → has_core 依赖落地；ConeContactPlugin 改"启动绑定 + ID 成员判定"；删除两处死 `<type>` 标签
  - 实现记录：实际收编 5 处（审计时发现 CurrentPosePubNode 也在直读 start_pose）；
    GlobalMapMarkerNode 直接改用 `GetCones(Frame::Map)`，整个手写变换层删除；
    RacecarCorePlugin 的 control_snapshot 一并迁移到 LaunchConfig（yamlConfig 成员移除）；
    ConeContactPlugin 绑定数不足时启动告警（暴露 JSON/world 错位）；headless 冒烟通过
- [x] **第 4 期：schema 硬性落地** ✅ 2026-07-26
  - 构建期：`has build` 跑 jsonschema 校验 + 语义校验（锥桶 name 全局唯一、track_name == 文件名、坐标合理性）
  - 运行期：TrackProvider 结构校验（手写字段检查）；JSON/YAML mtime 过期告警兜底
  - 实现记录：`src/tools/track/validate_tracks.py`（jsonschema 未安装时退化为内置结构检查并提示，
    语义校验始终执行；现有 14 条赛道全部通过）；TrackProvider 增加 name 非空/唯一 fail-fast
    与 YAML 过期 stderr 告警（已实测触发与消退）
- [x] **追加：移除赛道 YAML 中间层（原赛道体系路线 P2）** ✅ 2026-07-26
  - 实验确认 xacro（PyYAML）可直接加载 `*.track.json`（JSON 是 YAML 合法子集），
    全部 14 条赛道生成的 world 与走 YAML 逐字节一致
  - 切换：launch_gazebo 直接解析 JSON；rqt TrackSelector 改列 `.track.json`
    （含旧 rqt 缓存 `.yaml` 条目的兼容转换）；删除 `json_to_yaml.py`、YAML 产物
    与 tracks/.gitignore 的 `*.yaml` 规则；第 4 期的 `WarnIfYamlStale` 随之删除
    （兜底的问题已从根上消失）；世界与 TrackProvider 从此消费同一文件
- [ ] **后续（另行讨论后启动）**
  - placement 摆放变换（world 侧用 SDF `<frame name="track_origin">` + `pose relative_to` 实现，与 TrackProvider 共读 launch.yaml）
  - mask 噪声层；TrackProvider 单元测试（gtest，坐标变换/优先级裁决用例）

每期独立可交付、独立 commit。完成后勾选对应项并记录偏差。

## 5. 验收标准

- 全仓库 grep 不到节点自行解析 track.json / launch.yaml 赛道字段的代码（LaunchConfig/TrackProvider 内部除外）
- 坐标系换算实现仅存一份；碰撞检测不再包含任何字符串前缀判断
- 赛道文件损坏时所有相关节点启动即失败并报出可读错误
