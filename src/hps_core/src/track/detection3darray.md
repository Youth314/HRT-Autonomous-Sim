# vision_msgs/msg/Detection3DArray 字段说明

本文基于当前环境中的 ROS 2 接口定义（`ros2 interface show vision_msgs/msg/Detection3DArray`）整理。

## 1. 顶层字段

消息类型：`vision_msgs/msg/Detection3DArray`

- `std_msgs/Header header`
- `vision_msgs/msg/Detection3D[] detections`

## 2. 完整递归展开字段

### 2.1 `header`

- `header.stamp.sec` (`int32`)
- `header.stamp.nanosec` (`uint32`)
- `header.frame_id` (`string`)

### 2.2 `detections[]`（每个元素是 `vision_msgs/msg/Detection3D`）

- `detections[i].header`
  - `detections[i].header.stamp.sec` (`int32`)
  - `detections[i].header.stamp.nanosec` (`uint32`)
  - `detections[i].header.frame_id` (`string`)

- `detections[i].results[]`（每个元素是 `vision_msgs/msg/ObjectHypothesisWithPose`）
  - `detections[i].results[j].hypothesis.class_id` (`string`)
  - `detections[i].results[j].hypothesis.score` (`float64`)
  - `detections[i].results[j].pose.pose.position.x` (`float64`)
  - `detections[i].results[j].pose.pose.position.y` (`float64`)
  - `detections[i].results[j].pose.pose.position.z` (`float64`)
  - `detections[i].results[j].pose.pose.orientation.x` (`float64`, 默认 `0`)
  - `detections[i].results[j].pose.pose.orientation.y` (`float64`, 默认 `0`)
  - `detections[i].results[j].pose.pose.orientation.z` (`float64`, 默认 `0`)
  - `detections[i].results[j].pose.pose.orientation.w` (`float64`, 默认 `1`)
  - `detections[i].results[j].pose.covariance` (`float64[36]`)

- `detections[i].bbox`（`vision_msgs/msg/BoundingBox3D`）
  - `detections[i].bbox.center.position.x` (`float64`)
  - `detections[i].bbox.center.position.y` (`float64`)
  - `detections[i].bbox.center.position.z` (`float64`)
  - `detections[i].bbox.center.orientation.x` (`float64`, 默认 `0`)
  - `detections[i].bbox.center.orientation.y` (`float64`, 默认 `0`)
  - `detections[i].bbox.center.orientation.z` (`float64`, 默认 `0`)
  - `detections[i].bbox.center.orientation.w` (`float64`, 默认 `1`)
  - `detections[i].bbox.size.x` (`float64`)
  - `detections[i].bbox.size.y` (`float64`)
  - `detections[i].bbox.size.z` (`float64`)

- `detections[i].id` (`string`，可为空，用于跨消息追踪同一目标)

## 3. 原始接口文本（便于对照）

```text
std_msgs/Header header
  builtin_interfaces/Time stamp
    int32 sec
    uint32 nanosec
  string frame_id

Detection3D[] detections
  std_msgs/Header header
    builtin_interfaces/Time stamp
      int32 sec
      uint32 nanosec
    string frame_id
  ObjectHypothesisWithPose[] results
    ObjectHypothesis hypothesis
      string class_id
      float64 score
    geometry_msgs/PoseWithCovariance pose
      Pose pose
        Point position
          float64 x
          float64 y
          float64 z
        Quaternion orientation
          float64 x 0
          float64 y 0
          float64 z 0
          float64 w 1
      float64[36] covariance
  BoundingBox3D bbox
    geometry_msgs/Pose center
      Point position
        float64 x
        float64 y
        float64 z
      Quaternion orientation
        float64 x 0
        float64 y 0
        float64 z 0
        float64 w 1
    geometry_msgs/Vector3 size
      float64 x
      float64 y
      float64 z
  string id
```
