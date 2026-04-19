#include "hps_core/topics/WayPointsPubNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::WayPointsPubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
