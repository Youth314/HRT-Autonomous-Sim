#include "hps_core/topics/FinalWaypointsPubNode.h"

#include <yaml-cpp/yaml.h>

namespace hps
{

FinalWaypointsPubNode::FinalWaypointsPubNode() : Node("final_waypoints_pub_node")
{
    RCLCPP_INFO(this->get_logger(), "FinalWaypointsPubNode has been started.");

}


}
