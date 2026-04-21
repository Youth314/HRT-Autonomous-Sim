#include "hps_core/topics/LidarOutputPubNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::LidarOutputPubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
