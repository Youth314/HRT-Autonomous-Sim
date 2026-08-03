#include "hps_core/topics/FinalWaypointsPubNode.h"

#include <yaml-cpp/yaml.h>

namespace hps
{

FinalWaypointsPubNode::FinalWaypointsPubNode() : common::ManagedNode("final_waypoints_pub_node")
{
    RCLCPP_DEBUG(this->get_logger(), "FinalWaypointsPubNode has been started.");

}


}
