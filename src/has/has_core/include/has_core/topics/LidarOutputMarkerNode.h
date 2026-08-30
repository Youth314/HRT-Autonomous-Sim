#pragma once

#include <unordered_set>

#include "has_core/common/ManagedNode.hpp"

#include "std_msgs/msg/color_rgba.hpp"
#include "lidar_msgs/msg/lidar_output.hpp"
#include "jsk_recognition_msgs/msg/bounding_box.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace has
{

class LidarOutputMarkerNode : public common::ManagedNode
{
public:
    LidarOutputMarkerNode();

private:
    // 订阅 /lidar_output 后，将 global_bounding_box_array 转为 MarkerArray 可视化
    void OnLidarOutput(const lidar_msgs::msg::LidarOutput::SharedPtr msg);

    // 根据 bbox.label 生成 marker 颜色
    std_msgs::msg::ColorRGBA ResolveColor(int label) const;
    int ResolveMarkerBaseId(const jsk_recognition_msgs::msg::BoundingBox& bbox, size_t fallback_index) const;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Subscription<lidar_msgs::msg::LidarOutput>::SharedPtr lidar_output_sub_;
    std::unordered_set<int> active_marker_base_ids_;
    std::string input_topic_ = "/lidar_output"; // 订阅话题名参数（发布 <input_topic>/markers）
};

} // namespace has

