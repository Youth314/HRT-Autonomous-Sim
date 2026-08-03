#include "hps_core/racecar/EcuMsgPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char* argv[]) {
    return hps::common::RunNode<hps::EcuMsgPubNode>(argc, argv);
}
