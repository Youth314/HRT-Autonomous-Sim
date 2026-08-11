# 设计决策：/INSOutput 数据接口（模拟 Asensing INS570D）

- 状态：已实施（2026-08）
- 相关代码：`src/hps/hps_core/src/topics/INSOutputPubNode.cpp`、`src/hps/hps_core/config/ins_output_pub.yaml`、`src/ins_msgs/msg/INSOutput.msg`、`src/ins_msgs/msg/RPYAngle.msg`
- 硬件依据：仓库根目录 `Asensing_CANMsg_标准DBC协议V1.2.1_500-50C_50F-515_520.pdf`（Asensing INS570D 组合导航 CAN 协议）

## 背景

`ins_msgs/INSOutput` 来自车队算法仓库（`hrt26d/autonomous/ins_msgs`），即**真车上 INS 驱动解析
Asensing CAN 帧后填充的消息**。HPS 无物理 INS 传感器（物理 IMU 已删，见
[coordinate-system.md](coordinate-system.md)），`INSOutputPubNode` 从 `/sim/odom` 合成该消息。

关键原则：**仿真模拟的是"真车驱动输出"（= 硬件），而非某个消费者的中间量**。因此各字段的坐标系、
单位与符号严格按硬件 PDF 约定；消费者需要什么转换，由消费者自己按真车同样的方式完成。曾按旧
"Subscriber 期望（前y右x上z）"反向映射的做法（`INSOutputPubNode.cpp` 旧注释）是错的，会让控制侧
`v_y`/`r` 的符号与轴向错乱。

## 消息字段契约

| 字段 | PDF 报文 | 坐标系 / 单位 | 填充逻辑 |
|---|---|---|---|
| `latitude/longitude/altitude` | 0x504/0x503 | WGS84，m | 球体模型反算（`geodetic` 参考点），**后轮轴中心**（HPS 中 INS==base_link==CG） |
| `gnss_latitude/longitude/altitude` | 0x509/0x50A | WGS84，m | 镜像主字段（HPS 无天线模型，主天线相位中心≈CG） |
| `rpy_angle.yaw` | 0x502 HeadingAngle | **度**，罗盘航向：正北 0°、顺时针为正 | odom 四元数解出，`yaw = −heading_deg` |
| `rpy_angle.roll/pitch` | 0x502 | 度 | **恒 0**（消费者均忽略，平坦赛道≈0） |
| `angular_velocity` | 0x501 INS_GYRO | **IMU壳体系 x前 y右 z下**，**deg/s** | `(ωx, −ωy, −ωz)×kRadToDeg`，数值 `(0,0,−yawRate×57.3)`；z 下系右转为正 |
| `liner_velocity` | 0x505 INS_Speed | **北东地（NED）**，m/s | `(v_N=v_wx, v_E=−v_wy, v_D=−v_wz)`（世界x=北，与经纬度映射同向） |
| `liner_acceleration` | 0x500 INS_Acc | IMU壳系，m/s² | 静止比力 `(0,0,+9.81)`（z 上系表达，物理上同硬件 0x500 的 −1g） |
| `liner_velocity_accuracy` | 0x510 INS_SpdStd | 北/东/地速度标准差，m/s | `hardware` 配置段 |
| `latitude/longitude/altitude_accuracy` | 0x507 INS_Std | m | `hardware` 配置段 |
| `roll_std/pitch_std/yaw_std` | 0x513 + 0x507 | **度**（与 rpy_angle 一致） | `hardware` 配置段 |
| `temperature` | 0x511 INS_Temperature | ℃ | `hardware` 配置段 |
| `satellite_count` | 0x506 INS_NumSV | 个 | `hardware` 配置段 |
| `satellite_position_status` | 0x506 GnssFlag_Pos | 枚举 | **50（NARROW_INT 窄巷固定解）**，lidar_slam 零点标定硬要求 |
| `satellite_orientation_status` | 0x506 GnssFlag_Heading | 枚举 | **50（双天线固定解）**，lidar_slam 零点标定硬要求 |
| `ins_gnss_age` | 0x506 INS_Gnss_Age | s | `hardware` 配置段 |
| `ins_car_status` | 0x506 INS_Car_Status | 0=无车辆信息 | 保持 0（HPS 无轮速/车辆 CAN 模拟） |
| `ins_status` | 0x506 INS_Status | 0/1/2 | **2（组合导航）**，lidar_slam 零点标定硬要求 |
| `header` | — | — | `frame_id="base_link"`、`stamp` 沿用 odom sim 戳（见 [timestamp-system.md](timestamp-system.md)） |

### 坐标约定要点

- **odom 角速度**：世界系 z 上、逆时针为正（`OdomPubPlugin` 只给 yawRate，x/y 恒 0）。
  硬件 IMU壳系 GYRO_Z 是 z 下、右转为正，故 `GYRO_Z = −yawRate`；rad/s → deg/s 乘 `kRadToDeg`。
- **odom 线速度**：世界系（`OdomPubPlugin` 差分世界位姿）。NED 取世界 x=北、世界 y=西（取反为东）、
  世界 z=上（取反为地向），与经纬度反算完全同向，保证位置/速度自洽。
- **航向角**：`rpy_angle.yaw` 是罗盘航向（正北 0°、顺时针为正，度），不是 ROS 的 CCW yaw。
  仿真内 `heading_deg = yaw_out`（CCW 解出角），`rpy_angle.yaw = −heading_deg` 得到罗盘航向。

## 消费者换算（三方证据，勿再单方面改动）

| 消费者 | 位置 | 对 /INSOutput 的换算 |
|---|---|---|
| lidar_slam `InsSubscriber` | `others/lidar_slam/src/slam/Subscriber.cc` | `GNSS2Car` 经纬度→平面（`q=Rz(yaw)·Ry(roll)·Rx(pitch)`，车体系前y右x上z）；`angular_vel_z = −orientation.z`（存 z 上 CCW yaw 率）；`speed = sqrt(vN²+vE²)` |
| control `InsStateEstimator` | `others/control/src/Algorithm/Vehicle/InsStateEstimator.cpp` | 车体系前x左y上z：`vx=vN·cos(h)+vE·sin(h)`、`vy=vN·sin(h)−vE·cos(h)`、`r=−angular_velocity.z·π/180`（LBMPC 状态 `[e_y,v_y,e_psi,r]` 要求 r 左正） |
| 新 PDF 消费者 | — | 按 Asensing PDF 直接读 |

三方在 `rpy_angle.yaw`（罗盘、度）、`angular_velocity.z`（z 下、右转正、deg/s）、`liner_velocity`（NED）
上的要求**完全一致**——这正是本契约被锁定的原因：任何单点改动都会破坏至少一个消费者。

## 配置

`ins_output_pub.yaml`（系统配置，运行时只读）分五段：

- `geodetic`：参考经纬度/海拔、地球半径（球体模型）。
- `noise`：normal 模式下对 odom 源量注入高斯噪声（位置/线速度/航向）。
- `fault_injection`：卡顿（内容冻结）与异常跳变（单帧尖峰）注入，作用于合成后字段。
- `hardware`：模拟参数——速度/位置/姿态标准差、温度、收星数、差分延时（对应各 CAN 报文）。
- `delay`：输出链路固定延迟（`DelayedPublisher`，sim 时间基准）。

## 已知边界

- `rpy_angle.roll/pitch` 恒 0：消费者全部忽略，未从 odom 填充。
- `angular_velocity.x/y` 恒 0：`/sim/odom` 无横滚/俯仰角速度源，平坦赛道下与硬件一致；赛道有坡度时失真。
- `liner_acceleration` 为静止比力，不含加减速/向心分量（odom 无线加速度，需数值微分，未做）。
- `gnss_*` 镜像主字段：HPS 无主天线模型，主天线相位中心≈CG。
- `ins_car_status` 恒 0（无车辆信息）：HPS 无轮速/车辆 CAN。
