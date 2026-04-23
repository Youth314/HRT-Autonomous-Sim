#include "hps_core/topics/sense_cone_bbox_pub/SenseConeBBoxPubNode.h"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hps::SenseConeBBoxPubNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
