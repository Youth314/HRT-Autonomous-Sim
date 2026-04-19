#include "hps_core/topics/CommandSubNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::CommandSubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
