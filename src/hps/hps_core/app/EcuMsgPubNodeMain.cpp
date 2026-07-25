#include "hps_core/racecar/EcuMsgPubNode.h"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::EcuMsgPubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}