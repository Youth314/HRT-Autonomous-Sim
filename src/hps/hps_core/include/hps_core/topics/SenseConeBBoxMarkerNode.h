#pragma once

#include <unordered_set>

#include "hps_core/common/ManagedNode.hpp"

#include "std_msgs/msg/color_rgba.hpp"
#include <jsk_recognition_msgs/msg/bounding_box_array.hpp>
#include "visualization_msgs/msg/marker_array.hpp"

namespace hps
{

class SenseConeBBoxMarkerNode : public common::ManagedNode
{
public:
    SenseConeBBoxMarkerNode();

private:
    // 订阅 /sense_cone_bbox 后，将其转换为 MarkerArray 进行可视化
    void OnSenseConeBBox(const jsk_recognition_msgs::msg::BoundingBoxArray::SharedPtr msg);

    // 根据 class_id 生成 marker 颜色
    std_msgs::msg::ColorRGBA ResolveColor(uint32_t label) const;
    int ResolveMarkerBaseId(const jsk_recognition_msgs::msg::BoundingBox& box, size_t fallback_index) const;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Subscription<jsk_recognition_msgs::msg::BoundingBoxArray>::SharedPtr cone_bbox_sub_;
    std::unordered_set<int> active_marker_base_ids_;
    std::string input_topic_ = "/sense_cone_bbox"; // 订阅话题名参数（发布 <input_topic>/markers）
};

} // namespace hps
