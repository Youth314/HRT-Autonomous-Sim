#include "hps_core/topics/WayPointsPubNode.h"

#include <yaml-cpp/yaml.h>

namespace hps
{

WayPointsPubNode::WayPointsPubNode() : Node("waypoints_pub_node")
{
    RCLCPP_INFO(this->get_logger(), "WayPointsPubNode has been started.");

}


}
