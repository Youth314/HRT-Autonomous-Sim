#pragma once

#include <unordered_set>

#include "rclcpp/rclcpp.hpp"

#include "std_msgs/msg/color_rgba.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace hps
{

class SenseConeBBoxMarkerNode : public rclcpp::Node
{
public:
    SenseConeBBoxMarkerNode();

private:
    // 订阅 /sense_cone_bbox 后，将其转换为 MarkerArray 进行可视化
    void OnSenseConeBBox(const vision_msgs::msg::Detection3DArray::SharedPtr msg);

    // 根据 class_id 生成 marker 颜色
    std_msgs::msg::ColorRGBA ResolveColor(const std::string& class_id) const;
    int ResolveMarkerBaseId(const vision_msgs::msg::Detection3D& detection, size_t fallback_index) const;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr cone_bbox_sub_;
    std::unordered_set<int> active_marker_base_ids_;
};

} // namespace hps
