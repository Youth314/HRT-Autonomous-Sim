#include "hps_core/topics/GlobalMapMarkerNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::GlobalMapMarkerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
