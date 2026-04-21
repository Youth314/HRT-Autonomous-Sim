#pragma once

#include <rclcpp/rclcpp.hpp>

namespace hps
{

class FinalWaypointsSubNode : public rclcpp::Node
{
public:
    FinalWaypointsSubNode();
    ~FinalWaypointsSubNode() override = default;
};

} // namespace hps
