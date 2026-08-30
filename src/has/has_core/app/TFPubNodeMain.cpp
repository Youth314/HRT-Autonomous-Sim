#include "has_core/topics/TFPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char *argv[]) {
  return has::common::RunNode<has::TFPubNode>(argc, argv);
}
