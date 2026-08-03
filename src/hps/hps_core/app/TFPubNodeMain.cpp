#include "hps_core/topics/TFPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[]) {
  return hps::common::RunNode<hps::TFPubNode>(argc, argv);
}
