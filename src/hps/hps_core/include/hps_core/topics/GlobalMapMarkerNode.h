#pragma once

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2/LinearMath/Transform.h>

#include "hps_core/common/MapTypes.hpp"

namespace hps
{

// 这个节点负责读取 track.json，并将全局桩桶以 map 坐标系 MarkerArray 形式发布到 /core/global_map。
class GlobalMapMarkerNode : public rclcpp::Node
{
public:
    GlobalMapMarkerNode();
    ~GlobalMapMarkerNode() override = default;

private:
    bool LoadMapData();
    bool LoadWorldToMapTransform();
    void RebuildCachedMarkerArray();
    void PublishCachedMarkerArray();

    std_msgs::msg::ColorRGBA ResolveColor(common::ConeColor color) const;
    std::string ResolveLabelText(common::ConeColor color) const;
    int ResolveMarkerBaseId(const common::ConeRecord& cone, size_t fallback_index) const;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    static constexpr int kPublishRateHz = 1;
    tf2::Transform t_world_map_;
    std::vector<common::ConeRecord> map_data_world_;
    visualization_msgs::msg::MarkerArray cached_marker_array_;
};

} // namespace hps
