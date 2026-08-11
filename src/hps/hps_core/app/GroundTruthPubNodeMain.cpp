#include "hps_core/topics/GroundTruthPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[]) {
  return hps::common::RunNode<hps::GroundTruthPubNode>(argc, argv);
}
