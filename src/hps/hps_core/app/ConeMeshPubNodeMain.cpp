#include "hps_core/topics/ConeMeshPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[]) {
  return hps::common::RunNode<hps::ConeMeshPubNode>(argc, argv);
}
