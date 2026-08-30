#include "has_core/racecar/EcuMsgPubNode.h"
#include "has_core/common/NodeMain.hpp"

int main(int argc, char* argv[]) {
    return has::common::RunNode<has::EcuMsgPubNode>(argc, argv);
}
