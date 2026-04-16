# /sense_cone_bbox 字段填充详解

## 1. 适用范围

本文只描述感知节点发布话题 `/sense_cone_bbox` 时，消息 `vision_msgs/msg/Detection3DArray` 的字段填充逻辑。

核心实现函数：

- `publishFusedConeDetections(...)`：融合发布主路径
- `performFusion(...)`：生成融合结果 `FusedDetection`
- `findMatchingFrames(...)`：决定走正常融合还是“过期雷达帧兜底发布”

对应代码位置：

- `src/sense_node.cpp` 中 `publishFusedConeDetections`
- `src/sense_node.cpp` 中 `performFusion`
- `src/sense_node.cpp` 中 `fusionTimerCallback` / `findMatchingFrames`

---

## 2. 发布触发路径

### 2.1 正常融合路径

1. 定时器回调 `fusionTimerCallback()` 触发。
2. `findMatchingFrames(...)` 找到时间匹配的雷达帧与相机3D帧。
3. `performFusion(...)` 对雷达点与相机3D点做匹配，生成 `fused_detections`。
4. `publishFusedConeDetections(fused_detections, radar_frame.timestamp)` 发布 `/sense_cone_bbox`。

### 2.2 过期雷达帧兜底路径

1. 当雷达队列中至少有2帧且最老帧迟迟无法匹配相机帧时。
2. 直接将最老雷达帧中满足置信度阈值的检测打包成 `fused_detections`。
3. 每个检测颜色标签固定为 `100`（unknown）。
4. 调用 `publishFusedConeDetections(expired_fused_detections, oldest_radar_it->timestamp)` 发布。

---

## 3. 消息结构与字段填充总览

`/sense_cone_bbox` 的消息类型：`vision_msgs/msg/Detection3DArray`

结构层级：

- `Detection3DArray`
- `Detection3DArray.header`
- `Detection3DArray.detections[]`（元素类型 `Detection3D`）
- `Detection3D.header`
- `Detection3D.id`
- `Detection3D.bbox`（`BoundingBox3D`）
- `Detection3D.results[]`（元素类型 `ObjectHypothesisWithPose`）

下文按字段路径逐项展开。

---

## 4. 顶层字段（Detection3DArray）

| 字段路径 | 填充值 | 来源 | 说明 |
|---|---|---|---|
| `header.stamp.sec` | `timestamp.sec` | `publishFusedConeDetections` 入参 | 入参 `timestamp` 来自雷达帧时间戳 |
| `header.stamp.nanosec` | `timestamp.nanosec` | 同上 | 同上 |
| `header.frame_id` | `"map"` | 代码常量 | 固定写死，不走参数 |
| `detections.size()` | `fused_detections.size()` | `fused_detections` | 每个融合检测对应1个 `Detection3D` |

---

## 5. 每个 Detection3D 字段

循环变量：`for (const auto& detection : fused_detections)`

| 字段路径 | 填充值 | 来源 | 说明 |
|---|---|---|---|
| `detections[i].header.stamp` | 与数组 `header.stamp` 相同 | `cone_detection.header = cone_detection_arr->header` | 单体检测时间戳与数组保持一致 |
| `detections[i].header.frame_id` | 与数组 `header.frame_id` 相同（`map`） | 同上 | 同上 |
| `detections[i].id` | `"0"`, `"1"`, ... | 本次发布内自增计数 `detection_id++` | 每次发布都会从0重新开始 |
| `detections[i].bbox.center.position.x` | `detection.position_3d.x()` | `FusedDetection.position_3d` | 3D位置 |
| `detections[i].bbox.center.position.y` | `detection.position_3d.y()` | 同上 | 3D位置 |
| `detections[i].bbox.center.position.z` | `detection.position_3d.z()` | 同上 | 3D位置 |
| `detections[i].bbox.size.x` | `0.2` | 代码常量 | 固定尺寸 |
| `detections[i].bbox.size.y` | `0.2` | 代码常量 | 固定尺寸 |
| `detections[i].bbox.size.z` | `0.5` | 代码常量 | 固定尺寸 |
| `detections[i].bbox.center.orientation.x` | 由 `setRPY(0,0,rt)` 计算 | `detection.lidar_detection.rt` | 四元数，roll/pitch固定0，仅yaw来自雷达朝向 |
| `detections[i].bbox.center.orientation.y` | 同上 | 同上 | 同上 |
| `detections[i].bbox.center.orientation.z` | 同上 | 同上 | 同上 |
| `detections[i].bbox.center.orientation.w` | 同上 | 同上 | 同上 |
| `detections[i].results.size()` | 固定 `1` | 每个检测只 `push_back` 一次 hypothesis | 目前每个目标只发布一个类别假设 |

---

## 6. results[0] 字段（ObjectHypothesisWithPose）

代码中每个检测都创建一个 `hypothesis` 并写入 `results[0]`。

| 字段路径 | 填充值 | 来源 | 说明 |
|---|---|---|---|
| `detections[i].results[0].hypothesis.class_id` | `style.class_id` | `resolveConeDisplayStyle(yolo_class_names, detection.color_label)` | 颜色类别编号的字符串形式 |
| `detections[i].results[0].hypothesis.score` | `double(detection.lidar_detection.score)` | 雷达检测置信度 | 分数来自雷达，不来自相机 |
| `detections[i].results[0].pose.pose.position.{x,y,z}` | 与 `bbox.center.position` 完全相同 | `hypothesis.pose.pose = cone_detection.bbox.center` | 复用bbox中心位姿 |
| `detections[i].results[0].pose.pose.orientation.{x,y,z,w}` | 与 `bbox.center.orientation` 完全相同 | 同上 | 复用bbox中心姿态 |
| `detections[i].results[0].pose.covariance[0..35]` | 默认值（未显式赋值） | 消息默认初始化 | 当前实现未填协方差 |

### 6.1 class_id 的具体映射

`resolveConeDisplayStyle(yolo_class_names, class_id)` 逻辑：

1. 若 `class_id` 越界（<0 或 >= `yolo_class_names.size()`），回退到默认样式：
   - `class_id = "100"`
   - `label = "unknown"`
2. 若在范围内：
   - `class_id = std::to_string(class_id)`
   - `label = yolo_class_names[class_id]`
3. 对 0/1/2 还会设置对应可视化颜色（仅用于marker显示，不进 `/sense_cone_bbox` 字段）。

因此：

- 常见匹配成功时：`class_id` 通常为 `"0"`/`"1"`/`"2"`（取决于相机颜色标签）。
- 无匹配或越界时：`class_id = "100"`。

---

## 7. FusedDetection 各源字段如何产生

`publishFusedConeDetections` 的输入是 `std::vector<FusedDetection>`，其成员：

- `lidar_detection`（`Bndbox`）
- `color_label`（默认100）
- `position_3d`（默认零向量，实际赋值为雷达位置）

### 7.1 共同规则（正常融合与兜底都适用）

- 只保留 `lidar_detection.score > confidence_thresh` 的雷达检测。
- `position_3d` 直接取雷达检测中心 `(x, y, z)`。
- `lidar_detection.rt` 用于输出姿态四元数。

### 7.2 正常融合路径下的 color_label

在 `performFusion(...)` 中：

1. 先将所有可用相机3D点与雷达3D点送入 `matcher_->match3DPoints(...)`。
2. 对每个有效雷达检测，默认 `color_label = 100`。
3. 若匹配结果中找到对应雷达索引，且相机索引合法：
   - `color_label = camera_frame.points_3d[camera_idx].color_label`
4. 若没匹配上，保持 `100`。

### 7.3 过期兜底路径下的 color_label

在 `findMatchingFrames(...)` 的过期分支中直接构造：

- `color_label = 100`
- 不做相机匹配

所以该路径发布的 `class_id` 会走 unknown 逻辑（通常 `"100"`）。

---

## 8. 未显式填充字段的行为

以下字段在当前 `/sense_cone_bbox` 填充代码中未被单独赋值：

- `results` 中除第0个元素外的其它元素（不存在）
- `pose.covariance`（36维）
- 任何额外追踪ID字段（若上层业务需要需自行扩展）

这些字段保持消息默认值或为空。

---

## 9. 一帧消息的最小示意（伪结构）

```yaml
header:
  stamp: <radar_timestamp>
  frame_id: map
detections:
  - header: {stamp: <same>, frame_id: map}
    id: "0"
    bbox:
      center:
        position: {x: <radar_x>, y: <radar_y>, z: <radar_z>}
        orientation: {x: <q_x>, y: <q_y>, z: <q_z>, w: <q_w>}  # from yaw=rt
      size: {x: 0.2, y: 0.2, z: 0.5}
    results:
      - hypothesis: {class_id: "0|1|2|100", score: <radar_score>}
        pose:
          pose: <same as bbox.center>
          covariance: [0, 0, ..., 0]  # 默认值，未显式填充
```

---

## 10. 代码锚点（便于快速核对）

- 参数默认话题名：`pointpillars.topics.output_cone = /sense_cone_bbox`
- 发布器创建：`cone_publisher_ = create_publisher<Detection3DArray>(output_cone_topic, ...)`
- 字段填充主函数：`publishFusedConeDetections(...)`
- 融合生成：`performFusion(...)`
- 兜底发布路径：`findMatchingFrames(...)` 里的 expired radar 分支
- 备注：`publishLidarConeDetections(...)` 也会发布同类型消息，但当前代码中没有调用点
