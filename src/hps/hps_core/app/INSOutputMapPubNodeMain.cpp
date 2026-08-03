#include "hps_core/topics/INSOutputMapPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char* argv[])
{
    return hps::common::RunNode<hps::INSOutputMapPubNode>(argc, argv);
}
