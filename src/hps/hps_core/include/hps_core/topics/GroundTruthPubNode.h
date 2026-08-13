#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <jsk_recognition_msgs/msg/bounding_box_array.hpp>

#include "hps_core/common/ManagedNode.hpp"
#include "hps_core/common/TrackProvider.hpp"

namespace hps
{

// 发布整个赛道锥桶地图的真值（map 坐标系）：读取 track.json，把全部锥桶以
// jsk_recognition_msgs/BoundingBoxArray 形式发到 /core/ground_truth，格式与
// /sense_cone_bbox 完全一致，作为感知检测结果的基准（ground truth）参照。
//
// 赛道为静态场景（低频重发即可兜底后连接的订阅者），发布频率默认 1 Hz。
// use_sim_time 下定时器/时钟随 /clock 冻结，暂停时停发。
class GroundTruthPubNode : public common::ManagedNode
{
public:
    GroundTruthPubNode();
    ~GroundTruthPubNode() override = default;

private:
    bool LoadTrackData();
    void PublishConeMap();

    // 全局 RESET：重读 track.json / launch.yaml，刷新 map 系锥桶。
    void OnReset() override;

    rclcpp::Publisher<jsk_recognition_msgs::msg::BoundingBoxArray>::SharedPtr bbox_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    std::string topic_name_ = "/core/ground_truth"; // 发布话题名参数
    int publish_rate_hz_ = 1;

    common::TrackProvider track_provider_;
};

} // namespace hps
