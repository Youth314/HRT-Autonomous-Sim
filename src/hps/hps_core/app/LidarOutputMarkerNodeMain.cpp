#include "hps_core/topics/LidarOutputMarkerNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::LidarOutputMarkerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

