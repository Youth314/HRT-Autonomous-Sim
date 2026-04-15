# INSOutput 字段填充逻辑对照（基于当前 `ins_plugin.cpp`）

本文对应实现文件：
- `src/eufs_plugins/ins_plugin/src/ins_plugin.cpp`
- 消息定义：`src/ins_msgs/msg/INSOutput.msg`

说明：
- 下文描述的是“当前代码真实行为”，不是理想语义。
- `ins_msgs::msg::INSOutput msg;` 默认构造后，未显式赋值字段保持 ROS2 消息默认值（数值类型通常为 `0`）。

## 1. 输入与坐标来源（不含噪声细节）

每次发布周期读取 Gazebo 世界状态：
- 位姿：`WorldPose`
- 线速度：`WorldLinearVelocity`
- 角速度：`WorldAngularVelocity`

时间戳：
- `header.stamp = sim_time`（转 `rclcpp::Time`，`RCL_ROS_TIME`）
- `header.frame_id = "base_link"`

地理坐标基准：
- `reference_latitude_ = 35.0`
- `reference_longitude_ = 122.0`
- `reference_altitude_ = 0.0`

经纬度换算：
- `meters_per_deg = 111319.5`
- `meters_per_deg_lon = meters_per_deg * cos(reference_latitude_rad)`
- `lat = ref_lat + pose_y / meters_per_deg`
- `lon = ref_lon + pose_x / meters_per_deg_lon`
- `alt = ref_alt + pose_z`

角度换算：
- `heading_deg = yaw_rad * 180 / pi`
- `pitch_deg = pitch_rad * 180 / pi`
- 然后约束到 `[-180, 180]`

## 2. 字段逐项映射（按 `INSOutput.msg` 顺序）

1. `std_msgs/Header header`
- `stamp`: 来自仿真时间 `simTime`
- `frame_id`: 固定 `"base_link"`

2. `geometry_msgs/Vector3 angular_velocity`
- `x/y/z`: 来自世界角速度 `ang_vel.X/Y/Z`（再叠加噪声）

3. `geometry_msgs/Vector3 liner_velocity`
- `x/y/z`: 来自世界线速度 `lin_vel.X/Y/Z`（再叠加噪声）

4. `geometry_msgs/Vector3 liner_acceleration`
- `x = 0.0`
- `y = 0.0`
- `z = 9.81`（当 `gravity=true`）否则 `0.0`

5. `geometry_msgs/Vector3 liner_velocity_accuracy`
- `x/y/z`: 当前实现填的是“线速度 + GPS速度噪声”
- 注意：字段名是 accuracy，但代码里写入的是一个速度值（非标准差/方差）

6. `RPYAngle rpy_angle`
- `yaw = heading_deg`
- `roll`、`pitch` 未赋值，保持默认 `0.0`

7. `float64 roll_std`
- 未赋值，默认 `0.0`

8. `float64 pitch_std`
- 未赋值，默认 `0.0`

9. `float64 yaw_std`
- 未赋值，默认 `0.0`

10. `float64 latitude`
- 使用 `pose_y -> 纬度` 换算得到（再叠加水平位置噪声）

11. `float64 longitude`
- 使用 `pose_x -> 经度` 换算得到（再叠加水平位置噪声）

12. `float64 altitude`
- 使用 `pose_z -> 高程` 换算得到（再叠加垂直位置噪声）

13. `float64 latitude_accuracy`
- 未赋值，默认 `0.0`

14. `float64 longitude_accuracy`
- 未赋值，默认 `0.0`

15. `float64 altitude_accuracy`
- 未赋值，默认 `0.0`

16. `float64 temperature`
- 未赋值，默认 `0.0`

17. `uint8 satellite_count`
- 未赋值，默认 `0`

18. `uint8 satellite_position_status`
- 固定赋值 `49`（对应 msg 常量 `STATUS_WIDE_INT`）

19. `uint8 satellite_orientation_status`
- 固定赋值 `50`（对应 msg 常量 `STATUS_NARROW_INT`）

20. `uint8 ins_gnss_age`
- 未赋值，默认 `0`

21. `uint8 ins_car_status`
- 未赋值，默认 `0`

22. `uint8 ins_status`
- 未赋值，默认 `0`

23. `float64 gnss_latitude`
- 直接拷贝 `latitude`

24. `float64 gnss_longitude`
- 直接拷贝 `longitude`

25. `float64 gnss_altitude`
- 直接拷贝 `altitude`

26. `float64 gnss_heading`
- 赋值 `heading_deg`

27. `float64 gnss_pitch`
- 赋值 `pitch_deg`

## 3. 可直接复现的最小流程（伪代码）

```text
读取 pose, lin_vel, ang_vel, sim_time
msg.header.stamp = sim_time
msg.header.frame_id = "base_link"

msg.liner_velocity = lin_vel (+噪声)
msg.angular_velocity = ang_vel (+噪声)
msg.liner_acceleration = [0, 0, gravity ? 9.81 : 0]

lat/lon/alt = ENU近似映射(ref_lat=35, ref_lon=122, ref_alt=0) (+噪声)
msg.latitude/longitude/altitude = lat/lon/alt
msg.gnss_latitude/longitude/altitude = lat/lon/alt

msg.satellite_position_status = 49
msg.satellite_orientation_status = 50

msg.liner_velocity_accuracy = lin_vel (+GPS速度噪声)

heading_deg = wrap_to_180(yaw_rad * 180/pi)
pitch_deg   = wrap_to_180(pitch_rad * 180/pi)
msg.gnss_heading = heading_deg
msg.gnss_pitch = pitch_deg
msg.rpy_angle.yaw = heading_deg

publish(msg)
```

## 4. 复现注意点

1. 话题名当前是代码硬编码：`/INSOutput`（不是 `/INS_output`）。
2. SDF 里虽然有 `<topic>` 参数，但当前实现没有读取该参数。
3. 多个字段未填充，默认值就是 `0`，复现时要保持一致。
4. 字段名里是 `liner_*`（拼写如此），复现时按消息定义原名使用。
