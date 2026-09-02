# has_core/common — 赛道信息与启动配置的统一入口

本目录是赛道数据（唯一信源 `*.track.json`）与启动配置（`launch.yaml`）在 C++ 侧的**唯一访问入口**。
设计背景与分期计划见 [docs/design/track-provider-plan.md](../../../../../../../.agents/docs/design/track-provider-plan.md)。

## 硬性规则

1. 所有 C++ 运行时代码获取赛道信息（锥桶、发车位姿、中线、坐标系变换）**必须**经由 `TrackProvider`，不得自行解析 track.json 或 launch.yaml 的赛道字段。
2. 读取 launch.yaml 其他字段的 C++ 代码经由 `LaunchConfig`，不要各自拼路径 / 裸解析 YAML。
3. `MapTypes.hpp` 保持**零 ROS 依赖**（供 Gazebo 插件等非 ROS 代码复用）；与 ROS 消息互转一律经 `MapTypesRos.hpp`，只有 ROS 节点侧允许 include 它。
4. 系统配置（包内 `config/*.yaml`）由节点经 `ManagedNode::LoadPackageYaml()` 加载，不要各自拼路径 / 裸解析 YAML。

## 坐标系定义

| Frame | 含义 | 说明 |
|---|---|---|
| `Track` | 蓝图系 | track.json 内的坐标，永远纯净、与摆放无关 |
| `World` | Gazebo 物理世界系 | 蓝图经摆放变换 T_world←track 落位（**当前恒等**，为"赛道整体偏移/旋转"预留） |
| `Map` | 算法系 | x 右、y 前、z 上；map 原点恒锚定 track.json 蓝图 start_pose（T_world←map 不随 track_mode / 随机化变化，见下） |

`GetTransform(from, to)` 返回把 `from` 系坐标变换到 `to` 系的刚体变换。

## start_pose 优先级（已定决策）

1. launch.yaml 存在 `track.start_pose` → 视为**用户显式覆盖**（world 系），直接采用；
2. 否则取 track.json 的 `start_pose`（蓝图系）经摆放变换；
3. 两者皆无 → `Load()` 失败。

### 蓝图 vs 有效 start_pose

- **有效位姿**（`GetStartPose`）：按上面优先级裁决的最终值，**仿真消费端统一用它**。
  随机发车位姿（`randomize_start_pose_node`，见 [docs/design/random-start-pose.md](../../../../../../../.agents/docs/design/random-start-pose.md)）
  覆写的正是 launch.yaml 的 `track.start_pose`，因此随机化后有效位姿 = 随机值，车真实落在那里（world 系）。
- **蓝图位姿**（`HasBlueprintStartPose` / `GetBlueprintStartPose(Frame)`）：track.json 原始值，
  只作为**随机化的圆心**（稳定基准）。不要用它替代 `GetStartPose` 作仿真真值。

### track_mode（建图/定位模式）

launch.yaml `track.track_mode`（`track_a`/`track_b`，缺省 `track_a`）当前**只影响
`/lidar_output` 的输出形态**（车摆位 `GetStartPose` 与 map 锚点均不受影响）：

| 模式 | /lidar_output | 语义 |
|---|---|---|
| `track_a`（建图） | 增量建图 | 可见才入图，模拟 SLAM 建图过程 |
| `track_b`（定位） | 静态全局图 | 启动时一次性输出全量锥桶（map 系）+ 一次性位置噪声，之后恒定 |

**map 锚点恒为 track.json 蓝图 `start_pose`**（真实起点）：world->map 不随模式 /
随机化变化，随机化偏移量恒显现在 map 系，/tf_static 启动时发布一次、RESET 不重发。
track.json 缺失蓝图 `start_pose` 时 `Load()` fail-fast（map 锚点必需）。
详见 [docs/design/track-mode.md](../../../../../../../.agents/docs/design/track-mode.md)。

## 错误策略（fail-fast）

`TrackProvider::Load()` / `LaunchConfig::Load()` 失败即返回 `{false, 错误信息}`，
调用方应**终止节点启动**（记录错误后退出），绝不允许带着空地图静默运行——
感知真值节点空转是最难排查的故障形态。

## API 速览

```cpp
common::TrackProvider track;
auto [ok, err] = track.Load();          // launch.yaml + track.json，一次加载全部缓存
track.GetCones(common::Frame::World);   // 指定坐标系的锥桶（返回缓存引用）
track.GetStartPose(common::Frame::Map);
track.HasBlueprintStartPose();          // track.json 是否带蓝图 start_pose
track.GetBlueprintStartPose(common::Frame::World);  // 蓝图位姿（随机化圆心，非仿真真值）
track.GetTrackMode();                   // 建图/定位模式（track_a/track_b；影响 /lidar_output）
track.GetTransform(common::Frame::World, common::Frame::Map);
track.GetConeNames();                   // 蓝图主键名单（碰撞检测启动绑定用）
track.SampleCenterLine(2.0, common::Frame::Map);  // 中线等弧长采样：{x,y,z,yaw,s}+closed，
                                                  // spacing 由消费者自定（放各自系统配置）
track.GetMidPoints(common::Frame::Track);         // 遗留字段访问（新代码用 SampleCenterLine）

common::LaunchConfig launch;
launch.Load();
launch.ValueOr<bool>({"gazebo_log"}, false);
launch.Has({"track", "start_pose"});
```

## 文件一览

- `MapTypes.hpp` — 零依赖核心类型：`ConeRecord`（含 `name` 蓝图主键、`ConeColor` 枚举）、
  POD 几何类型（布局镜像 geometry_msgs）、四元数/刚体变换运算
- `MapTypesRos.hpp` — POD ↔ ROS 消息转换（`ToRosPose` / `ToRosVector3`），仅 ROS 节点 include
- `NoiseModel.hpp` — 可播种高斯噪声采样器（`SeedableGaussian`），零依赖；seed 固定时
  噪声序列可复现，缺省随机播种；供各发布节点的噪声注入复用
- `LaunchConfig.hpp` — launch.yaml 定位 + 解析 + 类型安全取值
- `PathSampler.hpp` — 中线曲线求值与等弧长采样（权威实现；契约见
  `schemas/track_path_spec.md`，gtest 以黄金向量锁定）
- `TrackProvider.hpp` — 赛道信息门面（本目录的主角）
- `ManagedNode.hpp` — 基础节点工具类：轻量生命周期 + 系统配置加载（`LoadPackageYaml`）与
  发布参数声明（`DeclarePublishRate` / `DeclareTopicName`，可选能力）

## 约定备注

- 对外消息的 `label` 数值约定 red=0 / blue=1 / yellow=2 / unknown=100 由
  `ConeColor` 枚举值直接承载，经 `LabelOf()` 输出，勿在别处另行映射。
- 锥桶识别的正确方式是 `GetConeNames()` 名单/实体绑定（数据驱动），
  不要依赖 `cone_` 命名前缀或 SDF 标签。
