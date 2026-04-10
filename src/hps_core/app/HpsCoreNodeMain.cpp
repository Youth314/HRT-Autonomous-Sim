#include "hps_core/HpsCoreNode.h"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::HpsCoreNode>();
    node->spin();
    rclcpp::shutdown();
    return 0;
}