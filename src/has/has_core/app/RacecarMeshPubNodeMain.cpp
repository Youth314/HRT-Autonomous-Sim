#include "has_core/topics/RacecarMeshPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char *argv[]) {
  return has::common::RunNode<has::RacecarMeshPubNode>(argc, argv);
}
