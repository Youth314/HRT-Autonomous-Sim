#include "hps_core/topics/lidar_output_pub/LidarOutputPubNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::LidarOutputPubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
