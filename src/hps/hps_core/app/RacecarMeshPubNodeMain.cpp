#include "hps_core/topics/RacecarMeshPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[]) {
  return hps::common::RunNode<hps::RacecarMeshPubNode>(argc, argv);
}
