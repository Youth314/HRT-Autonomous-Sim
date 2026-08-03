#pragma once

#include <string>
#include <vector>

#include "hps_core/common/ManagedNode.hpp"

#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "hps_core/common/MapTypes.hpp"

namespace hps
{

// 这个节点负责读取 track.json，并将全局桩桶以 map 坐标系 MarkerArray 形式发布到 /core/global_map。
class GlobalMapMarkerNode : public common::ManagedNode
{
public:
    GlobalMapMarkerNode();
    ~GlobalMapMarkerNode() override = default;

private:
    bool LoadMapData();
    void RebuildCachedMarkerArray();
    void PublishCachedMarkerArray();

    std_msgs::msg::ColorRGBA ResolveColor(common::ConeColor color) const;
    std::string ResolveLabelText(common::ConeColor color) const;
    int ResolveMarkerBaseId(const common::ConeRecord& cone, size_t fallback_index) const;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    static constexpr int kPublishRateHz = 1;
    std::string topic_name_ = "/core/global_map"; // 发布话题名参数
    std::vector<common::ConeRecord> map_data_map_;
    visualization_msgs::msg::MarkerArray cached_marker_array_;
};

} // namespace hps
