#include "hps_core/topics/FinalWaypointsSubNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::FinalWaypointsSubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
