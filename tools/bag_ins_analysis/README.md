# bag_ins_analysis：实车 /INSOutput 数据分析与验证工具

针对 **lidar_slam_bag**（`/home/youth/HRT/bags/lidar_slam_bag`，60 个 bag / 714104 条
`/INSOutput` 消息 / 5 个采集日）的数据特征分析与 HPS 仿真输出验证工具。

## 背景

`INSOutputPubNode` 的噪声/量化/时序参数（`ins_output_pub.yaml` 的 `noise`、`quantization`、
`timing` 三段）由本工具链从实车数据测量得出，参数依据与结论见
[`docs/design/ins-output-data-interface.md`](../../docs/design/ins-output-data-interface.md)
以及仓库外报告 `/home/youth/HRT/bags/lidar_slam_analysis/report.md`（数据与报告默认
输出在仓库外，避免大文件入库）。

## 工具清单

| 脚本 | 用途 |
|---|---|
| `extract_ins.py` | 遍历 bag 目录，把全部 `/INSOutput` 消息反序列化为 CSV（每 bag 一文件 + manifest） |
| `analyze_ins.py` | 统计特征：量化步长、静止段噪声（AR1 σ_w / τ / ac1）、速度分档噪声、时序间隔分布、状态分布、跨日期一致性；报告末尾自动推导建议参数 |
| `mock_odom_pub.py` | 无 Gazebo 的 `/sim/odom` 模拟源（脚本化轨迹：静止→加速→匀速→转弯→停车），供单节点验证 |
| `verify_ins_node.sh` | 单节点端到端验证：mock odom + `ins_output_pub_node` + 录制 `/INSOutput`，不依赖 Gazebo |
| `verify_sim_ins.sh` | 完整 Gazebo headless 验证：启动仿真→就绪探测→录制→优雅停止（需正常的 Gazebo 运行环境） |

## 用法

```bash
# 1) 提取（需 ROS 环境，source scripts/setup.sh 后）
python3 tools/bag_ins_analysis/extract_ins.py /home/youth/HRT/bags/lidar_slam_bag \
    /home/youth/HRT/bags/lidar_slam_analysis
# 2) 分析（numpy/pandas/scipy/matplotlib）
python3 tools/bag_ins_analysis/analyze_ins.py /home/youth/HRT/bags/lidar_slam_analysis
#    → report.md + figs/

# 3) 仿真输出验证（两种方式任选）
bash tools/bag_ins_analysis/verify_ins_node.sh 60   # 单节点（无需 Gazebo）
HPS_CONFIG_DIR=<配置目录> bash tools/bag_ins_analysis/verify_sim_ins.sh 75  # 完整 Gazebo
#    录制产物在 ${HPS_WS_PATH}/.sim_log/verify/records/sim_run/bag/，
#    同样用 extract_ins.py + analyze_ins.py 分析后与实车报告对比
```

## 注意事项

- **沙箱/多进程隔离**：`verify_*.sh` 的"仿真+探测+录制"必须运行在同一个命令实例内
  （沙箱按实例隔离 `/dev/shm` 与 `/tmp`，跨实例的 DDS 消息传输不可靠）。
- `analyze_ins.py` 依赖 matplotlib，需可写 `MPLCONFIGDIR`/`TMPDIR`（脚本内自动指向本目录）。
- bag 名跨日期重复，分析内部用 `uid = 日期__bag` 分组，勿按列名 `bag` 单独分组。