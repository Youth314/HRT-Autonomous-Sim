#include "hps_core/racecar/CurrentPosePubNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::CurrentPosePubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
