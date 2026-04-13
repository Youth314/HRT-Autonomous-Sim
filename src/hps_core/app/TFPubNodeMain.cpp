#include "hps_core/algo_sim_bridge/TFPubNode.h"

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<hps::TFPubNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}