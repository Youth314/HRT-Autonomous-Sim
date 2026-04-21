#include "hps_core/topics/SenseConeBBoxMarkerNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::SenseConeBBoxMarkerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
