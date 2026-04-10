#include "hps_core/racecar/RacecarStateNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::RacecarStateNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}