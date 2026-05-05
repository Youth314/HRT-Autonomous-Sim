#include "hps_core/topics/INSOutputMapPubNode.h"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::INSOutputMapPubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}