#include "has_core/topics/GroundTruthPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char *argv[]) {
  return has::common::RunNode<has::GroundTruthPubNode>(argc, argv);
}
