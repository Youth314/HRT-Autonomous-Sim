#include "hps_core/topics/CurrentPosePubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::CurrentPosePubNode>(argc, argv);
}
