#include "hps_core/topics/CommandSubNode.h"
#include "hps_core/common/NodeMain.hpp"

int main(int argc, char *argv[])
{
    return hps::common::RunNode<hps::CommandSubNode>(argc, argv);
}
