# 车辆状态机富消息（has_msgs 层内通信，不跨 ros_gz_bridge）。
# 跨桥的状态名契约仍为 /core/racecar_state: std_msgs/String
# （ros_gz_bridge 只支持标准类型映射，自定义消息无法桥接）。
# 本消息由 RacecarStateNode 在状态切换时发布，供 rqt 面板 / 未来统计节点消费。
builtin_interfaces/Time stamp          # 本条消息时刻（sim 时间，use_sim_time）
string state                           # 当前状态（与 /core/racecar_state 文本一致）
string previous_state                  # 上一状态
string trigger_event                   # 触发本次切换的事件名（START/COMPLETE/...，诊断用）