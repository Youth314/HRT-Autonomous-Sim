#include "hps_core/topics/INSOutputPubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::INSOutputPubNode>(argc, argv);
}
