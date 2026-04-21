#include "hps_core/topics/FinalWaypointsSubNode.h"

namespace hps
{

FinalWaypointsSubNode::FinalWaypointsSubNode() : Node("final_waypoints_sub_node")
{
    RCLCPP_INFO(this->get_logger(), "FinalWaypointsSubNode has been started.");
}

} // namespace hps
